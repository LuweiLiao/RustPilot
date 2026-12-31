#![cfg_attr(
    feature = "renode-sim",
    allow(dead_code, unused_imports, unused_variables)
)]

//! CUAV X7+ 双速率硬抢占实时控制与估计引擎（v0.5 High-Rate Dual-Loop）：
//!
//! ## ARM Cortex-M7 NVIC 硬件分级抢占表（STM32H743 4-bit: `P0` 最高 .. `P15` 最低）
//! - **`P0`**:
//!   * `TIM2`：Embassy 1 MHz 单调时钟与 `Ticker` 唤醒源
//!   * `DMA1_STREAM0..4` / `BDMA_CHANNEL0..1`：硬件 DMA 完成短中断（`TIM5` DShot600 + `SPI4`/`SPI1`/`SPI6` 三总线并行 IMU）
//! - **`P1` (`TIM7` `P1_FAST_EXECUTOR`) — 4 kHz (`250 μs`) 硬实时姿态与角速率内环**：
//!   * 三路硬件 SPI DMA 并行采集（`SPI4` ICM-42688-P @ 15 MHz + `SPI1` ICM-20689#1 @ 6 MHz + `SPI6` ICM-20689#2 @ 7.5 MHz BDMA/`SRAM4`）
//!   * 全部热路径状态驻留 **480 MHz 零等待 `DTCM (0x2000_0000)`**（投票、前向标定、4 kHz 谐波陷波、4 kHz LPF、捷联外推、4 kHz 级联 PID、11 机型分配、`DO_MOTOR_TEST`）
//!   * 硬件输出：`TIM5 + DMA1_CH0` 4 路同步 **DShot600 (`30 μs`)** / DShot300 / DShot150 或 400 Hz PWM
//!   * 每 8 拍累积惯导增量（`4000 / 8 = 500 Hz`）无锁推给 `P2`
//! - **`P2` (`TIM6_DAC` `P2_ESKF_EXECUTOR`) — 500 Hz (`2000 μs`) EKF3 24 态 Joseph ESKF + 导航环**：
//!   * 驻留 **`DTCM (0x2000_0000)`**，可被 `P1` 在 12 周期（25 ns）内硬抢占，绝不向 4 kHz 内环传导任何抖动
//!   * 运行 `Eskf3Core` 的 24 状态扩展（风速、地磁地球场、机体磁场、地形高度）+ 50 Hz MS5611 气压 + 50 Hz 磁罗盘 + 10 Hz GNSS + 500 Hz 64 点 FFT 陷波追踪 + `FlightModeManager` / `FailsafeArbiter`
//! - **`P6` (`OTG_FS`)** / **`P8` (`SDMMC1` / `FDCAN1` / `USART1` / `UART8`)** / **Thread Mode (最低)**：地面站与外设任务

use core::cell::Cell;
use core::fmt::Write as FmtWrite;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_executor::{InterruptExecutor, SendSpawner};
use embassy_futures::join::join3;
use embassy_futures::yield_now;
use embassy_stm32::gpio::Output;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::spi::mode::Master;
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::Uart;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use heapless::String;

use rp_bus::{
    ActuatorCommand, BatteryStatus, ImuFiltered, ImuSample, RcInput, TimestampUs, VehicleState,
};
use rp_control::{
    ActuatorFeedback, AllocationStatus, AttitudeControlMode, AttitudeRateSetpoint,
    BiquadLpf, CascadedPidController, ControlAllocator, DynamicAllocator, FftPeakTracker, HarmonicNotchBank,
    InnerLoopController,
};
use rp_drivers::ext_sensors::dshot::{encode_frame, throttle_from_normalized, DShotRate};
use rp_drivers::ms5611::{
    self, Ms5611Prom, CMD_ADC_READ, CMD_CONVERT_D1_4096, CMD_CONVERT_D2_4096, STANDARD_SEA_LEVEL_PA,
};
use rp_drivers::{icm20689, icm42688p, rm3100, SensorRotation};
use rp_estimator::{
    AccelCalResult, AccelCalibrator, AccelFace, Eskf3Core, EskfConfig, GyroCalStatus,
    GyroCalibrator, ImuFrontend, MultiImuVoter, SensorCalibrationData, StateEstimator, VoterConfig,
    BootGyroCalibrator, BootGyroCalState, PerImuCalibration,
    STANDARD_GRAVITY_MPS2,
};
use rp_flight_core::{
    AdvancedFailsafeArbiter, Armed, Disarmed, FailsafeAction, FailsafeInputs, FlightModeManager, LandingTargetObservation,
    MissionItem, MotorTestController, MotorTestRejectReason, MotorTestRequest, PreArmChecks,
    SafetyOutputStage,
    TrafficTarget,
};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_protocols::ubx::GnssFix;
use rp_vehicles::{FlightMode, VehicleClass};

use crate::dshot_dma::{
    X7DShotOutputs, AM32_CMD_SAVE_SETTINGS, AM32_CMD_SET_NORMAL_DIRECTION,
    AM32_CMD_SET_REVERSED_DIRECTION, DSHOT_CMD_MOTOR_STOP,
};
use crate::power_adc;
use crate::pwm::{X7AuxPwm, X7PwmOutputs};
use crate::safety_buzzer::{self, TonePattern as BuzzerTonePattern};

// ============================================================================
// 双速率实时调度常量与 NVIC 中断优先级表
// ============================================================================

/// P1 硬实时内环频率：真机 4 kHz（250 μs），Renode STM32H743 联合仿真 200 Hz（5000 μs）
#[cfg(not(feature = "renode-sim"))]
pub const P1_PERIOD_US: u64 = 250;
#[cfg(not(feature = "renode-sim"))]
pub const P1_FREQ_HZ: f32 = 4_000.0;
#[cfg(not(feature = "renode-sim"))]
pub const P1_DT_S: f32 = 0.000_25;

/// P1 → P2 抽取比：真机 `4000 Hz / 8 = 500 Hz`（2000 μs）
#[cfg(not(feature = "renode-sim"))]
pub const P2_DECIM_DIV: u8 = 8;
#[cfg(not(feature = "renode-sim"))]
pub const P2_FREQ_HZ: f32 = 500.0;
#[cfg(not(feature = "renode-sim"))]
pub const P2_DT_S: f32 = 0.002;

#[cfg(feature = "renode-sim")]
pub const P1_PERIOD_US: u64 = 5_000;
#[cfg(feature = "renode-sim")]
pub const P1_FREQ_HZ: f32 = 200.0;
#[cfg(feature = "renode-sim")]
pub const P1_DT_S: f32 = 0.005;

#[cfg(feature = "renode-sim")]
pub const P2_DECIM_DIV: u8 = 2;
#[cfg(feature = "renode-sim")]
pub const P2_FREQ_HZ: f32 = 100.0;
#[cfg(feature = "renode-sim")]
pub const P2_DT_S: f32 = 0.010;

pub const PRIO_TIME_AND_DMA: Priority = Priority::P0;
pub const PRIO_P1_FAST_LOOP: Priority = Priority::P1;
pub const PRIO_P2_ESKF_LOOP: Priority = Priority::P2;
pub const PRIO_USB_OTG: Priority = Priority::P6;
pub const PRIO_PERIPH_ASYNC: Priority = Priority::P8;

// ============================================================================
// 双级硬抢占 InterruptExecutor：P1 (`TIM7`) 抢占 P2 (`TIM6_DAC`)
// ============================================================================

pub static P1_FAST_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
pub static P2_ESKF_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
#[allow(non_snake_case)]
fn TIM7() {
    // Safety: 仅在 TIM7 中断向量中调用，且 `start_rt_executors()` 已配置好 NVIC 优先级。
    unsafe {
        P1_FAST_EXECUTOR.on_interrupt();
    }
}

#[interrupt]
#[allow(non_snake_case)]
fn TIM6_DAC() {
    // Safety: 仅在 TIM6_DAC 中断向量中调用，且 `start_rt_executors()` 已配置好 NVIC 优先级。
    unsafe {
        P2_ESKF_EXECUTOR.on_interrupt();
    }
}

pub fn configure_irq_priorities() {
    // P0: 时间基准 + 全部硬实时 SPI/DShot DMA 完成短中断
    interrupt::TIM2.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM0.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM1.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM2.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM3.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM4.set_priority(PRIO_TIME_AND_DMA);
    interrupt::BDMA_CHANNEL0.set_priority(PRIO_TIME_AND_DMA);
    interrupt::BDMA_CHANNEL1.set_priority(PRIO_TIME_AND_DMA);

    // P1 > P2: 4 kHz 内环随时硬件抢占 500 Hz ESKF 环
    interrupt::TIM7.set_priority(PRIO_P1_FAST_LOOP);
    interrupt::TIM6_DAC.set_priority(PRIO_P2_ESKF_LOOP);

    // P6 / P8: USB 与低速异步外设
    interrupt::OTG_FS.set_priority(PRIO_USB_OTG);
    interrupt::SDMMC1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::FDCAN1_IT0.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::FDCAN1_IT1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::USART1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::USART2.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::UART8.set_priority(PRIO_PERIPH_ASYNC);
}

pub fn start_rt_executors() -> (SendSpawner, SendSpawner) {
    configure_irq_priorities();
    let p1 = P1_FAST_EXECUTOR.start(interrupt::TIM7);
    let p2 = P2_ESKF_EXECUTOR.start(interrupt::TIM6_DAC);
    (p1, p2)
}

// ============================================================================
// DTCM (0x2000_0000, 480 MHz 零等待) & SRAM4 (0x3800_0000, BDMA) 专用段
// ============================================================================

struct P1DtcmState {
    voter: MultiImuVoter,
    imu_front: ImuFrontend,
    notch: HarmonicNotchBank<3>,
    pid: CascadedPidController,
    allocator: DynamicAllocator,
    motor_test: MotorTestController,
    gyro_cal: GyroCalibrator,
    accel_cal: AccelCalibrator,
    boot_gyro_cal: BootGyroCalibrator,
    per_imu_cal: PerImuCalibration,
    boot_gyro_cal_done: bool,
}

struct P2DtcmState {
    eskf: Eskf3Core,
    fft_tracker: FftPeakTracker,
    mode_mgr: FlightModeManager,
    failsafe: AdvancedFailsafeArbiter,
}

#[repr(C, align(4))]
struct AxiSpiDmaBuf {
    spi4_tx: [u8; 16],
    spi4_rx: [u8; 16],
    spi4_baro_tx: [u8; 4],
    spi4_baro_rx: [u8; 4],
    spi1_tx: [u8; 16],
    spi1_rx: [u8; 16],
    spi1_mag_tx: [u8; 12],
    spi1_mag_rx: [u8; 12],
}

#[repr(C, align(4))]
struct Sram4Spi6BdmaBuf {
    tx: [u8; 16],
    rx: [u8; 16],
}

#[link_section = ".dtcm"]
static mut P1_DTCM_SLOT: MaybeUninit<P1DtcmState> = MaybeUninit::uninit();

#[link_section = ".dtcm"]
static mut P2_DTCM_SLOT: MaybeUninit<P2DtcmState> = MaybeUninit::uninit();

#[link_section = ".sram4"]
static mut SPI6_SRAM4_SLOT: MaybeUninit<Sram4Spi6BdmaBuf> = MaybeUninit::uninit();

static mut AXI_SPI_DMA_SLOT: MaybeUninit<AxiSpiDmaBuf> = MaybeUninit::uninit();

static P1_DTCM_TAKEN: AtomicBool = AtomicBool::new(false);
static P2_DTCM_TAKEN: AtomicBool = AtomicBool::new(false);

/// CUAV Bootloader 跳转应用时不会清空 DTCM。每次应用入口都显式重置单例门禁，
/// 防止上一次看门狗或调试复位留下的标志触发硬件启动断言。
pub fn reset_runtime_slots() {
    P1_DTCM_TAKEN.store(false, Ordering::Release);
    P2_DTCM_TAKEN.store(false, Ordering::Release);
}

fn init_p1_dtcm(initial: P1DtcmState) -> &'static mut P1DtcmState {
    assert!(!P1_DTCM_TAKEN.swap(true, Ordering::AcqRel));
    // Safety: 仅由单例 P1 任务执行一次，且此前无任何引用指向 P1_DTCM_SLOT。
    unsafe {
        let ptr = core::ptr::addr_of_mut!(P1_DTCM_SLOT);
        (*ptr).write(initial)
    }
}

fn init_p2_dtcm(initial: P2DtcmState) -> &'static mut P2DtcmState {
    assert!(!P2_DTCM_TAKEN.swap(true, Ordering::AcqRel));
    // Safety: 仅由单例 P2 任务执行一次，且此前无任何引用指向 P2_DTCM_SLOT。
    unsafe {
        let ptr = core::ptr::addr_of_mut!(P2_DTCM_SLOT);
        (*ptr).write(initial)
    }
}

fn init_spi_dma_buffers() -> (&'static mut AxiSpiDmaBuf, &'static mut Sram4Spi6BdmaBuf) {
    // Safety: 仅由单例 P1 任务在启动时调用一次，严格隔离 DMA1(AXI) 与 BDMA(SRAM4) 内存域。
    unsafe {
        let axi = (*core::ptr::addr_of_mut!(AXI_SPI_DMA_SLOT)).write(AxiSpiDmaBuf {
            spi4_tx: [0; 16],
            spi4_rx: [0; 16],
            spi4_baro_tx: [0; 4],
            spi4_baro_rx: [0; 4],
            spi1_tx: [0; 16],
            spi1_rx: [0; 16],
            spi1_mag_tx: [0; 12],
            spi1_mag_rx: [0; 12],
        });
        let sram4 = (*core::ptr::addr_of_mut!(SPI6_SRAM4_SLOT)).write(Sram4Spi6BdmaBuf {
            tx: [0; 16],
            rx: [0; 16],
        });
        (axi, sram4)
    }
}

// ============================================================================
// 统一执行器硬件输出级（普通 400Hz PWM 或 4 路 TIM5 DMA DShot150/300/600）
// ============================================================================

#[allow(clippy::large_enum_variant)]
pub enum X7OutputStage<'d> {
    Pwm(X7PwmOutputs<'d>),
    DShot {
        dshot: X7DShotOutputs<'d>,
        aux: X7AuxPwm<'d>,
        last_us: [u16; 8],
    },
}

impl<'d> X7OutputStage<'d> {
    pub fn dshot_rate_khz(&self) -> u16 {
        match self {
            Self::Pwm(_) => 0,
            Self::DShot { dshot, .. } => match dshot.rate() {
                DShotRate::DShot150 => 150,
                DShotRate::DShot300 => 300,
                DShotRate::DShot600 => 600,
            },
        }
    }

    pub const fn last_applied_us(&self) -> [u16; 8] {
        match self {
            Self::Pwm(p) => p.last_applied_us(),
            Self::DShot { last_us, .. } => *last_us,
        }
    }

    pub async fn apply_normal(&mut self, cmd: &ActuatorCommand, aux_override: [u16; 4]) {
        match self {
            Self::Pwm(p) => {
                if !cmd.armed && aux_override.iter().any(|&v| v > 0) {
                    let mut pwm8 = [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500];
                    for i in 0..4 {
                        if aux_override[i] > 0 {
                            pwm8[4 + i] = aux_override[i].clamp(800, 2200);
                        }
                    }
                    p.apply_motor_test_us(&pwm8);
                } else {
                    p.apply_command(cmd);
                }
            }
            Self::DShot {
                dshot,
                aux,
                last_us,
            } => {
                if !cmd.armed {
                    dshot.send_disarmed_stop(crate::Irqs).await;
                    let mut aux_us = [1500u16; 4];
                    for i in 0..4 {
                        if aux_override[i] > 0 {
                            aux_us[i] = aux_override[i].clamp(800, 2200);
                        }
                    }
                    aux.apply_us(aux_us);
                    *last_us = [
                        1000, 1000, 1000, 1000, aux_us[0], aux_us[1], aux_us[2], aux_us[3],
                    ];
                } else {
                    let mut norm4 = [0.0f32; 4];
                    for i in 0..4 {
                        let us = cmd.pwm_us[i].clamp(1000, 2000);
                        last_us[i] = us;
                        norm4[i] = ((us - 1000) as f32 * 0.001).clamp(0.0, 1.0);
                    }
                    dshot.send_motors(crate::Irqs, norm4, true, false).await;
                    let aux_us = [
                        cmd.pwm_us[4].clamp(1000, 2000),
                        cmd.pwm_us[5].clamp(1000, 2000),
                        cmd.pwm_us[6].clamp(1000, 2000),
                        cmd.pwm_us[7].clamp(1000, 2000),
                    ];
                    aux.apply_us(aux_us);
                    last_us[4..8].copy_from_slice(&aux_us);
                }
            }
        }
    }

    pub async fn apply_motor_test(&mut self, pwm16: &[u16; 16]) {
        let pwm8 = [
            pwm16[0].clamp(1000, 2000),
            pwm16[1].clamp(1000, 2000),
            pwm16[2].clamp(1000, 2000),
            pwm16[3].clamp(1000, 2000),
            pwm16[4].clamp(1000, 2000),
            pwm16[5].clamp(1000, 2000),
            pwm16[6].clamp(1000, 2000),
            pwm16[7].clamp(1000, 2000),
        ];
        match self {
            Self::Pwm(p) => p.apply_motor_test_us(&pwm8),
            Self::DShot {
                dshot,
                aux,
                last_us,
            } => {
                let mut frames = [0u16; 4];
                for i in 0..4 {
                    let cmd = if pwm8[i] > 1000 {
                        let norm = ((pwm8[i] - 1000) as f32 * 0.001).clamp(0.0, 1.0);
                        throttle_from_normalized(norm, true)
                    } else {
                        DSHOT_CMD_MOTOR_STOP
                    };
                    frames[i] = encode_frame(cmd, false, false);
                }
                dshot.send_raw_frames(crate::Irqs, frames).await;
                aux.apply_us([pwm8[4], pwm8[5], pwm8[6], pwm8[7]]);
                *last_us = pwm8;
            }
        }
    }

    pub async fn apply_am32_command(
        &mut self,
        motor_mask: u8,
        command: u16,
    ) -> bool {
        match self {
            Self::DShot { dshot, .. } => {
                dshot.send_am32_command(crate::Irqs, motor_mask, command).await;
                true
            }
            Self::Pwm(_) => false,
        }
    }
}

// ============================================================================
// P1 ↔ P2 无锁共享数据结构与快照通道
// ============================================================================

#[cfg(not(feature = "renode-sim"))]
pub struct RtSensors {
    pub spi4: Spi<'static, Async, Master>,
    pub cs_icm42688: Output<'static>,
    pub cs_ms5611_imu: Output<'static>,
    pub icm42688_ok: bool,
    pub baro_ok: bool,

    pub spi1: Spi<'static, Async, Master>,
    pub cs_icm20689_1: Output<'static>,
    pub cs_rm3100: Option<Output<'static>>,
    pub icm20689_1_ok: bool,
    pub rm3100_ok: bool,

    pub spi6: Spi<'static, Async, Master>,
    pub cs_icm20689_2: Output<'static>,
    pub icm20689_2_ok: bool,
}

#[cfg(feature = "renode-sim")]
pub struct RtSensors {
    pub spi4: Spi<'static, Blocking, Master>,
    pub cs_icm42688: Output<'static>,
    pub cs_ms5611_imu: Output<'static>,
    pub icm42688_ok: bool,
    pub baro_ok: bool,
}

/// P1 (4 kHz) → P2 (500 Hz) 每 8 拍累积惯导数据包
#[derive(Copy, Clone, Debug)]
struct ImuDecimPacket {
    timestamp_us: u64,
    avg_gyro: [f32; 3],
    avg_accel: [f32; 3],
    imu2_gyro: [f32; 3],
    imu2_accel: [f32; 3],
    imu3_gyro: [f32; 3],
    imu3_accel: [f32; 3],
    fft_sample_x: f32,
    dt_s: f32,
    imu_healthy: bool,
    active_imu: u8,
    healthy_mask: u8,
    temp_c: f32,
    vibe_rms: [f32; 3],
    clip_count: u32,
    baro_raw: Option<(u32, u32)>,
    spi1_mag_raw: Option<([f32; 3], [f32; 3])>,
    armed: bool,
    safety_engaged: bool,
    motor_test_active: bool,
    cal_active: bool,
    dshot_rate_khz: u16,
    pwm_us: [u16; 8],
    p1_loop_count: u32,
    p1_max_jitter_us: u32,
    p1_max_cpu_us: u32,
    p1_max_wall_us: u32,
    boot_gyro_cal_done: bool,
    on_ground: bool,
}

/// P2 (500 Hz Sparse ESKF + 导航) → P1 (4 kHz 内环) 无锁锚点与目标指令
#[derive(Copy, Clone, Debug)]
struct EskfToP1Anchor {
    seq: u32,
    att_b2n: Quat<BodyFrd, WorldNed>,
    gyro_bias: Vec3<BodyFrd, RadPerSec>,
    pos_ned: Vec3<WorldNed, Meters>,
    vel_ned: Vec3<WorldNed, Mps>,
    attitude_healthy: bool,
    position_healthy: bool,
    setpoint: AttitudeRateSetpoint,
    failsafe_action: FailsafeAction,
    notch_target_hz: f32,
    baro_ok: bool,
    mag_ok: bool,
    mode: FlightMode,
}

impl EskfToP1Anchor {
    const fn initial() -> Self {
        Self {
            seq: 0,
            att_b2n: Quat::identity(),
            gyro_bias: Vec3::zero(),
            pos_ned: Vec3::zero(),
            vel_ned: Vec3::zero(),
            attitude_healthy: false,
            position_healthy: false,
            setpoint: AttitudeRateSetpoint::zero(),
            failsafe_action: FailsafeAction::None,
            notch_target_hz: 80.0,
            baro_ok: false,
            mag_ok: false,
            mode: FlightMode::Stabilize,
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct RtSnapshot {
    pub timestamp_us: u64,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub alt_m: f32,
    pub pos_ned: [f32; 3],
    pub vel_ned: [f32; 3],
    pub pressure_pa: f32,
    pub baro_temp_c: f32,
    pub gyro_rad_s: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub imu2_gyro_rad_s: [f32; 3],
    pub imu2_accel_mps2: [f32; 3],
    pub imu3_gyro_rad_s: [f32; 3],
    pub imu3_accel_mps2: [f32; 3],
    pub gyro_bias_rad_s: [f32; 3],
    pub ekf3_wind_ne_mps: [f32; 2],
    pub ekf3_terrain_height_m: f32,
    pub ekf3_active_lane: u8,
    pub mag_mgauss: [i16; 3],
    pub temp_c: f32,
    pub prearm_mask: u8,
    pub cal_active: bool,
    pub attitude_wxyz: [f32; 4],
    pub target_att_wxyz: [f32; 4],
    pub target_thrust: f32,
    #[allow(dead_code)]
    pub home_valid: bool,
    pub home_lat_e7: i32,
    pub home_lon_e7: i32,
    pub home_alt_mm: i32,
    pub loop_count: u32,
    pub p2_loop_count: u32,
    #[allow(dead_code)]
    pub active_imu: u8,
    #[allow(dead_code)]
    pub imu_healthy_mask: u8,
    pub baro_ok: bool,
    pub mag_ok: bool,
    pub imu_healthy: bool,
    pub armed: bool,
    #[allow(dead_code)]
    pub safety_engaged: bool,
    #[allow(dead_code)]
    pub motor_test_active: bool,
    #[allow(dead_code)]
    pub dshot_rate_khz: u16,
    pub mode: FlightMode,
    pub vehicle_class: VehicleClass,
    #[allow(dead_code)]
    pub fft_peak_hz: f32,
    #[allow(dead_code)]
    pub notch_center_hz: f32,
    #[allow(dead_code)]
    pub vibe_mps2: [f32; 3],
    #[allow(dead_code)]
    pub clip_count: u32,
    pub mission_seq: u16,
    #[allow(dead_code)]
    pub mission_count: u16,
    pub gps_fix_type: u8,
    pub gps_sats: u8,
    pub gps_lat_e7: i32,
    pub gps_lon_e7: i32,
    pub gps_alt_mm: i32,
    pub gps_pdop: f32,
    pub gps_groundspeed_mps: f32,
    pub rc_channels_us: [u16; 16],
    pub rc_rssi: u8,
    pub rc_failsafe: bool,
    pub max_jitter_us: u32,
    pub p1_max_cpu_us: u32,
    pub max_exec_us: u32,
    pub p2_max_exec_us: u32,
    pub pwm_us: [u16; 8],
    #[allow(dead_code)] pub boot_gyro_cal_done: bool,
    #[allow(dead_code)] pub on_ground: bool,
    #[allow(dead_code)] pub ekf_variances: [f32; 5],
    #[allow(dead_code)] pub ekf_baro_ok: bool,
    #[allow(dead_code)] pub ekf_gnss_ok: bool,
    #[allow(dead_code)] pub ekf_mag_ok: bool,
}

impl Default for RtSnapshot {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rad: 0.0,
            alt_m: 0.0,
            pos_ned: [0.0; 3],
            vel_ned: [0.0; 3],
            pressure_pa: 101_325.0,
            baro_temp_c: 25.0,
            gyro_rad_s: [0.0; 3],
            accel_mps2: [0.0, 0.0, -9.80665],
            imu2_gyro_rad_s: [0.0; 3],
            imu2_accel_mps2: [0.0, 0.0, -9.80665],
            imu3_gyro_rad_s: [0.0; 3],
            imu3_accel_mps2: [0.0, 0.0, -9.80665],
            gyro_bias_rad_s: [0.0; 3],
            ekf3_wind_ne_mps: [0.0; 2],
            ekf3_terrain_height_m: 0.0,
            ekf3_active_lane: 0,
            mag_mgauss: [0; 3],
            temp_c: 25.0,
            prearm_mask: 0x05,
            cal_active: false,
            attitude_wxyz: [1.0, 0.0, 0.0, 0.0],
            target_att_wxyz: [1.0, 0.0, 0.0, 0.0],
            target_thrust: 0.0,
            home_valid: false,
            home_lat_e7: 0,
            home_lon_e7: 0,
            home_alt_mm: 0,
            loop_count: 0,
            p2_loop_count: 0,
            active_imu: 0,
            imu_healthy_mask: 0,
            baro_ok: false,
            mag_ok: false,
            imu_healthy: false,
            armed: false,
            safety_engaged: false,
            motor_test_active: false,
            dshot_rate_khz: 0,
            mode: FlightMode::Stabilize,
            vehicle_class: VehicleClass::QuadCopter,
            fft_peak_hz: 0.0,
            notch_center_hz: 80.0,
            vibe_mps2: [0.0; 3],
            clip_count: 0,
            mission_seq: 0,
            mission_count: 0,
            gps_fix_type: 0,
            gps_sats: 0,
            gps_lat_e7: 0,
            gps_lon_e7: 0,
            gps_alt_mm: 0,
            gps_pdop: 99.99,
            gps_groundspeed_mps: 0.0,
            rc_channels_us: [1500; 16],
            rc_rssi: 0,
            rc_failsafe: true,
            max_jitter_us: 0,
            p1_max_cpu_us: 0,
            max_exec_us: 0,
            p2_max_exec_us: 0,
            pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
            boot_gyro_cal_done: false,
            on_ground: true,
            ekf_variances: [1.0; 5],
            ekf_baro_ok: false,
            ekf_gnss_ok: false,
            ekf_mag_ok: false,
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct RtControlInput {
    pub rc: RcInput,
    pub rc_channels_us: [u16; 16],
    pub battery: BatteryStatus,
    pub arm_request: bool,
    pub emergency_stop: bool,
}

impl Default for RtControlInput {
    fn default() -> Self {
        Self {
            rc: RcInput {
                timestamp: TimestampUs(0),
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
                aux: [0.0; 12],
                failsafe: true,
                link_quality: 0,
            },
            rc_channels_us: [
                1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500,
                1500, 1500,
            ],
            battery: BatteryStatus {
                timestamp: TimestampUs(0),
                voltage_v: 24.0,
                current_a: 0.0,
                remaining_pct: 100,
                healthy: false,
            },
            arm_request: false,
            emergency_stop: false,
        }
    }
}

#[derive(Copy, Clone, Debug, Default)]
pub struct ExtMagSample {
    pub mag_ut: [f32; 3],
    pub mag_mgauss: [i16; 3],
    pub timestamp_us: u64,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct GnssSnapshot {
    pub fix: GnssFix,
    pub local_ned: Option<[f32; 3]>,
}

#[derive(Copy, Clone, Debug)]
pub enum MissionSyncCmd {
    Clear,
    SetItem(MissionItem),
}

#[derive(Copy, Clone, Debug)]
pub enum CalCommand {
    Gyro,
    AccelStart,
    AccelFace(AccelFace),
    AccelSimple,
    BaroZero,
    Cancel,
}

#[derive(Copy, Clone, Debug)]
pub enum CalEvent {
    GyroDone([f32; 3]),
    AccelFacePrompt(AccelFace),
    AccelSolveFaces([[f32; 3]; 6]),
    AccelSimpleDone(AccelCalResult),
    StatusMsg(&'static str),
    Failed(&'static str),
}

#[derive(Copy, Clone, Debug)]
pub enum MotorTestCmd {
    Start(MotorTestRequest),
    #[allow(dead_code)]
    Stop,
}

#[derive(Copy, Clone, Debug)]
pub struct Am32DirectionRequest {
    pub motor_mask: u8,
    pub reversed: bool,
}

#[derive(Copy, Clone, Debug)]
struct Am32DirectionJob {
    motor_mask: u8,
    command: u16,
    frames_left: u8,
    wait_ticks: u8,
}

#[derive(Copy, Clone, Debug)]
pub struct BlackboxSample {
    pub time_us: u64,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub vel_ned: [f32; 3],
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub vibe_mps2: [f32; 3],
    pub clip_count: u32,
    pub alt_m: f32,
    pub pressure_pa: f32,
    pub baro_temp_cdeg: i16,
    pub mag_mgauss: [i16; 3],
    pub active_imu: u8,
    pub pwm_us: [u16; 16],
}

#[derive(Copy, Clone, Debug)]
#[allow(dead_code)]
pub struct DiagRecord {
    pub uptime_s: u32,
    pub p1_loops: u32,
    pub p2_loops: u32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub alt_m: f32,
    pub pressure_hpa: f32,
    pub temp_c: f32,
    pub active_imu: u8,
    pub imu_mask: u8,
    pub p1_jit_us: u32,
    pub p1_cpu_us: u32,
    pub p1_wall_us: u32,
    pub p2_exec_us: u32,
    pub armed: bool,
    pub usb_connected: bool,
}

static RT_SNAPSHOT: CriticalSectionMutex<Cell<RtSnapshot>> =
    CriticalSectionMutex::new(Cell::new(RtSnapshot {
        timestamp_us: 0,
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rad: 0.0,
        alt_m: 0.0,
        pos_ned: [0.0; 3],
        vel_ned: [0.0; 3],
        pressure_pa: 101_325.0,
        baro_temp_c: 25.0,
        gyro_rad_s: [0.0; 3],
        accel_mps2: [0.0, 0.0, -9.80665],
        imu2_gyro_rad_s: [0.0; 3],
        imu2_accel_mps2: [0.0, 0.0, -9.80665],
        imu3_gyro_rad_s: [0.0; 3],
        imu3_accel_mps2: [0.0, 0.0, -9.80665],
        gyro_bias_rad_s: [0.0; 3],
        ekf3_wind_ne_mps: [0.0; 2],
        ekf3_terrain_height_m: 0.0,
        ekf3_active_lane: 0,
        mag_mgauss: [0; 3],
        temp_c: 25.0,
        prearm_mask: 0x05,
        cal_active: false,
        attitude_wxyz: [1.0, 0.0, 0.0, 0.0],
        target_att_wxyz: [1.0, 0.0, 0.0, 0.0],
        target_thrust: 0.0,
        home_valid: false,
        home_lat_e7: 0,
        home_lon_e7: 0,
        home_alt_mm: 0,
        loop_count: 0,
        p2_loop_count: 0,
        active_imu: 0,
        imu_healthy_mask: 0,
        baro_ok: false,
        mag_ok: false,
        imu_healthy: false,
        armed: false,
        safety_engaged: false,
        motor_test_active: false,
        dshot_rate_khz: 0,
        mode: FlightMode::Stabilize,
        vehicle_class: VehicleClass::QuadCopter,
        fft_peak_hz: 0.0,
        notch_center_hz: 80.0,
        vibe_mps2: [0.0; 3],
        clip_count: 0,
        mission_seq: 0,
        mission_count: 0,
        gps_fix_type: 0,
        gps_sats: 0,
        gps_lat_e7: 0,
        gps_lon_e7: 0,
        gps_alt_mm: 0,
        gps_pdop: 99.99,
        gps_groundspeed_mps: 0.0,
        rc_channels_us: [1500; 16],
        rc_rssi: 0,
        rc_failsafe: true,
        max_jitter_us: 0,
        p1_max_cpu_us: 0,
        max_exec_us: 0,
        p2_max_exec_us: 0,
        pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
        boot_gyro_cal_done: false,
        on_ground: true,
        ekf_variances: [1.0; 5],
        ekf_baro_ok: false,
        ekf_gnss_ok: false,
        ekf_mag_ok: false,
    }));

static RT_CTRL_IN: CriticalSectionMutex<Cell<RtControlInput>> =
    CriticalSectionMutex::new(Cell::new(RtControlInput {
        rc: RcInput {
            timestamp: TimestampUs(0),
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            throttle: 0.0,
            aux: [0.0; 12],
            failsafe: true,
            link_quality: 0,
        },
        rc_channels_us: [
            1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500,
            1500, 1500,
        ],
        battery: BatteryStatus {
            timestamp: TimestampUs(0),
            voltage_v: 24.0,
            current_a: 0.0,
            remaining_pct: 100,
            healthy: false,
        },
        arm_request: false,
        emergency_stop: false,
    }));

static ESKF_TO_P1: CriticalSectionMutex<Cell<EskfToP1Anchor>> =
    CriticalSectionMutex::new(Cell::new(EskfToP1Anchor::initial()));
static ESKF_IMU_SIGNAL: Signal<CriticalSectionRawMutex, ImuDecimPacket> = Signal::new();

static RT_PARAMS_CACHE: CriticalSectionMutex<Cell<CoreParams>> =
    CriticalSectionMutex::new(Cell::new(CoreParams::const_default()));
static EXT_MAG_STATE: CriticalSectionMutex<Cell<ExtMagSample>> =
    CriticalSectionMutex::new(Cell::new(ExtMagSample {
        mag_ut: [0.0; 3],
        mag_mgauss: [0; 3],
        timestamp_us: 0,
    }));
static RAW_MAG_CAL_SAMPLE: CriticalSectionMutex<Cell<([f32; 3], u64)>> =
    CriticalSectionMutex::new(Cell::new(([0.0; 3], 0)));
static GNSS_STATE: CriticalSectionMutex<Cell<GnssSnapshot>> =
    CriticalSectionMutex::new(Cell::new(GnssSnapshot {
        fix: GnssFix {
            timestamp: TimestampUs(0),
            i_tow_ms: 0,
            fix_type: 0,
            num_sv: 0,
            lat_deg_1e7: 0,
            lon_deg_1e7: 0,
            alt_msl_mm: 0,
            alt_ellipsoid_mm: 0,
            vel_ned_mps: [0.0; 3],
            ground_speed_mps: 0.0,
            heading_deg: 0.0,
            h_acc_m: 99.0,
            v_acc_m: 99.0,
            s_acc_mps: 99.0,
            pdop: 99.99,
            valid_fix: false,
        },
        local_ned: None,
    }));

static P1_PARAM_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static P2_PARAM_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static BARO_ZERO_REQ: AtomicBool = AtomicBool::new(false);
static MODE_CMD_SIGNAL: Signal<CriticalSectionRawMutex, FlightMode> = Signal::new();
static HOME_CMD_SIGNAL: Signal<CriticalSectionRawMutex, (i32, i32, f32)> = Signal::new();
static GUIDED_TARGET_SIGNAL: Signal<CriticalSectionRawMutex, [f32; 3]> = Signal::new();

#[derive(Copy, Clone, Debug)]
pub struct GuidedAttitudeCommand {
    pub target_att: Quat<BodyFrd, WorldNed>,
    pub collective_thrust: f32,
    pub attitude_mode: AttitudeControlMode,
}

static GUIDED_ATTITUDE_SIGNAL: Signal<CriticalSectionRawMutex, GuidedAttitudeCommand> =
    Signal::new();
static OBSTACLE_SECTOR_SIGNAL: Signal<CriticalSectionRawMutex, (usize, f32)> = Signal::new();
static LANDING_TARGET_SIGNAL: Signal<CriticalSectionRawMutex, LandingTargetObservation> =
    Signal::new();
static ADSB_SIGNAL: Signal<CriticalSectionRawMutex, TrafficTarget> = Signal::new();
static CAL_CMD_SIGNAL: Signal<CriticalSectionRawMutex, CalCommand> = Signal::new();
static MOTOR_TEST_SIGNAL: Signal<CriticalSectionRawMutex, MotorTestCmd> = Signal::new();
static AM32_DIRECTION_SIGNAL: Signal<CriticalSectionRawMutex, Am32DirectionRequest> =
    Signal::new();
static ESC_PASSTHROUGH_REQ: AtomicBool = AtomicBool::new(false);
static ESC_PASSTHROUGH_ACK: AtomicBool = AtomicBool::new(false);
static CAL_EVENT_CH: Channel<CriticalSectionRawMutex, CalEvent, 8> = Channel::new();
static STATUS_EVENT_CH: Channel<CriticalSectionRawMutex, (u8, &'static str), 12> = Channel::new();
static MISSION_CMD_CH: Channel<CriticalSectionRawMutex, MissionSyncCmd, 16> = Channel::new();
static DIAG_CHANNEL: Channel<CriticalSectionRawMutex, DiagRecord, 4> = Channel::new();
static LOG_CHANNEL: Channel<CriticalSectionRawMutex, BlackboxSample, 8> = Channel::new();
static USB_CONNECTED_HINT: AtomicBool = AtomicBool::new(false);
static DIAG_DROPPED: AtomicU32 = AtomicU32::new(0);
static AUX_SERVO_OVERRIDE: CriticalSectionMutex<Cell<[u16; 4]>> =
    CriticalSectionMutex::new(Cell::new([0; 4]));

/// 供 Mission Planner `MAV_CMD_DO_SET_SERVO (183)` 测试辅助舵机通道 5..=8（仅未解锁且安全开关关闭时生效，绝不触碰主电机 1..=4）
pub fn set_aux_servo_override(ch_1based: u8, pwm_us: u16) -> bool {
    if !(5..=8).contains(&ch_1based) || !(800..=2200).contains(&pwm_us) {
        return false;
    }
    let snap = read_snapshot();
    if snap.armed || safety_buzzer::is_safety_engaged() {
        return false;
    }
    AUX_SERVO_OVERRIDE.lock(|c| {
        let mut cur = c.get();
        cur[(ch_1based - 5) as usize] = pwm_us;
        c.set(cur);
    });
    true
}

#[inline]
pub fn cal_data_from_params(p: &CoreParams) -> SensorCalibrationData {
    SensorCalibrationData {
        gyro_offset_rad_s: [p.ins_gyroffs_x, p.ins_gyroffs_y, p.ins_gyroffs_z],
        accel_offset_mps2: [p.ins_accoffs_x, p.ins_accoffs_y, p.ins_accoffs_z],
        accel_scale: [p.ins_accscal_x, p.ins_accscal_y, p.ins_accscal_z],
        mag_offset_mgauss: [p.compass_ofs_x, p.compass_ofs_y, p.compass_ofs_z],
        mag_diag: [p.compass_dia_x, p.compass_dia_y, p.compass_dia_z],
    }
}

#[inline]
pub fn publish_snapshot(snap: RtSnapshot) {
    RT_SNAPSHOT.lock(|c| c.set(snap));
}

#[inline]
pub fn read_snapshot() -> RtSnapshot {
    RT_SNAPSHOT.lock(|c| c.get())
}

#[allow(dead_code)]
#[inline]
pub fn publish_control_input(input: RtControlInput) {
    RT_CTRL_IN.lock(|c| c.set(input));
}

#[inline]
pub fn read_control_input() -> RtControlInput {
    RT_CTRL_IN.lock(|c| c.get())
}

/// Thread Mode and the P1 executor share control requests through one atomic
/// critical section so a stale whole-struct write cannot restore a cleared arm
/// request.
#[inline]
pub fn modify_control_input<F: FnOnce(&mut RtControlInput)>(f: F) {
    RT_CTRL_IN.lock(|c| {
        let mut input = c.get();
        f(&mut input);
        c.set(input);
    });
}

#[inline]
pub fn set_emergency_stop(active: bool) {
    modify_control_input(|input| input.emergency_stop = active);
}

#[inline]
pub fn publish_rc_input(rc: RcInput, ch_us: [u16; 16]) {
    RT_CTRL_IN.lock(|c| {
        let mut cur = c.get();
        cur.rc = rc;
        cur.rc_channels_us = ch_us;
        c.set(cur);
    });
}

#[inline]
pub fn set_arm_request(arm: bool) {
    RT_CTRL_IN.lock(|c| {
        let mut cur = c.get();
        cur.arm_request = arm;
        c.set(cur);
    });
}

#[inline]
pub fn mark_rc_failsafe() {
    RT_CTRL_IN.lock(|c| {
        let mut cur = c.get();
        cur.rc.failsafe = true;
        cur.rc.link_quality = 0;
        c.set(cur);
    });
}

#[inline]
pub fn publish_ext_mag(mag_ut: [f32; 3], mag_mgauss: [i16; 3], timestamp_us: u64) {
    EXT_MAG_STATE.lock(|c| {
        c.set(ExtMagSample {
            mag_ut,
            mag_mgauss,
            timestamp_us,
        })
    });
}

#[inline]
pub fn read_ext_mag() -> ExtMagSample {
    EXT_MAG_STATE.lock(|c| c.get())
}

#[inline]
pub fn read_raw_mag_for_cal() -> ([f32; 3], u64) {
    RAW_MAG_CAL_SAMPLE.lock(|c| c.get())
}

#[inline]
pub fn publish_gnss_fix(fix: GnssFix, local_ned: Option<[f32; 3]>) {
    GNSS_STATE.lock(|c| c.set(GnssSnapshot { fix, local_ned }));
}

#[inline]
pub fn read_gnss_fix() -> GnssSnapshot {
    GNSS_STATE.lock(|c| c.get())
}

#[inline]
pub fn notify_param_update(params: CoreParams) {
    RT_PARAMS_CACHE.lock(|c| c.set(params));
    P1_PARAM_SIGNAL.signal(params);
    P2_PARAM_SIGNAL.signal(params);
}

#[inline]
pub fn read_current_params() -> CoreParams {
    RT_PARAMS_CACHE.lock(|c| c.get())
}

#[inline]
pub fn request_mode_switch(mode: FlightMode) {
    MODE_CMD_SIGNAL.signal(mode);
}

#[inline]
pub fn request_set_home(lat_e7: i32, lon_e7: i32, alt_m: f32) {
    HOME_CMD_SIGNAL.signal((lat_e7, lon_e7, alt_m));
}

#[inline]
pub fn request_guided_target_ned(target_ned: [f32; 3]) {
    GUIDED_TARGET_SIGNAL.signal(target_ned);
}

#[inline]
pub fn request_guided_attitude(command: GuidedAttitudeCommand) {
    GUIDED_ATTITUDE_SIGNAL.signal(command);
}

#[inline]
pub fn request_obstacle_sector(sector: usize, distance_m: f32) {
    OBSTACLE_SECTOR_SIGNAL.signal((sector, distance_m));
}

#[inline]
pub fn request_landing_target(observation: LandingTargetObservation) {
    LANDING_TARGET_SIGNAL.signal(observation);
}

#[inline]
pub fn request_adsb_target(target: TrafficTarget) {
    ADSB_SIGNAL.signal(target);
}

#[inline]
pub fn push_status_event(severity: u8, text: &'static str) {
    let _ = STATUS_EVENT_CH.try_send((severity, text));
}

#[inline]
pub fn try_recv_status_event() -> Option<(u8, &'static str)> {
    STATUS_EVENT_CH.try_receive().ok()
}

pub const PREARM_BIT_ATTITUDE: u8 = 1 << 0;
pub const PREARM_BIT_BATTERY: u8 = 1 << 1;
pub const PREARM_BIT_RC_FAILSAFE: u8 = 1 << 2;
pub const PREARM_BIT_THROTTLE: u8 = 1 << 3;
pub const PREARM_BIT_SAFETY: u8 = 1 << 4;
pub const PREARM_BIT_ESTOP: u8 = 1 << 5;

pub fn prearm_reason_text(mask: u8) -> &'static str {
    if (mask & PREARM_BIT_SAFETY) != 0 {
        "PreArm: Hardware safety switch"
    } else if (mask & PREARM_BIT_ESTOP) != 0 {
        "PreArm: Emergency stop active"
    } else if (mask & PREARM_BIT_ATTITUDE) != 0 {
        "PreArm: AHRS not healthy"
    } else if (mask & PREARM_BIT_RC_FAILSAFE) != 0 {
        "PreArm: RC not found"
    } else if (mask & PREARM_BIT_THROTTLE) != 0 {
        "PreArm: Throttle not low"
    } else if (mask & PREARM_BIT_BATTERY) != 0 {
        "PreArm: Battery 1 below minimum arming voltage"
    } else {
        "PreArm: Check failed"
    }
}

#[inline]
pub fn request_calibration(cmd: CalCommand) {
    if matches!(cmd, CalCommand::BaroZero) {
        BARO_ZERO_REQ.store(true, Ordering::Release);
        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg("Baro ground zeroed"));
    } else {
        CAL_CMD_SIGNAL.signal(cmd);
    }
}

pub async fn recv_cal_event() -> CalEvent {
    CAL_EVENT_CH.receive().await
}

pub fn validate_and_start_motor_test(req: MotorTestRequest) -> Result<(), MotorTestRejectReason> {
    let snap = read_snapshot();
    let safety = safety_buzzer::is_safety_engaged();
    let mut probe = MotorTestController::new();
    probe.start(req, snap.armed, safety, snap.timestamp_us)?;
    MOTOR_TEST_SIGNAL.signal(MotorTestCmd::Start(req));
    Ok(())
}

#[allow(dead_code)]
pub fn stop_motor_test() {
    MOTOR_TEST_SIGNAL.signal(MotorTestCmd::Stop);
}

pub fn request_am32_direction(motor_mask: u8, reversed: bool) -> bool {
    let mask = motor_mask & 0x0F;
    if mask == 0 {
        return false;
    }
    AM32_DIRECTION_SIGNAL.signal(Am32DirectionRequest {
        motor_mask: mask,
        reversed,
    });
    true
}

#[cfg(not(feature = "renode-sim"))]
#[inline]
pub fn set_esc_passthrough_request(active: bool) {
    ESC_PASSTHROUGH_REQ.store(active, Ordering::Release);
    if !active {
        ESC_PASSTHROUGH_ACK.store(false, Ordering::Release);
    }
}

#[cfg(not(feature = "renode-sim"))]
#[inline]
pub fn is_esc_passthrough_active() -> bool {
    ESC_PASSTHROUGH_ACK.load(Ordering::Acquire)
}

#[inline]
pub fn push_mission_sync(cmd: MissionSyncCmd) {
    let _ = MISSION_CMD_CH.try_send(cmd);
}

#[inline]
pub fn set_usb_connected_hint(connected: bool) {
    USB_CONNECTED_HINT.store(connected, Ordering::Relaxed);
}

#[inline]
pub fn try_push_diag(rec: DiagRecord) -> bool {
    if DIAG_CHANNEL.try_send(rec).is_ok() {
        true
    } else {
        DIAG_DROPPED.fetch_add(1, Ordering::Relaxed);
        false
    }
}

#[inline]
pub fn try_push_blackbox(sample: BlackboxSample) -> bool {
    LOG_CHANNEL.try_send(sample).is_ok()
}

pub async fn recv_blackbox() -> BlackboxSample {
    LOG_CHANNEL.receive().await
}

enum ArmStage {
    Disarmed(SafetyOutputStage<Disarmed>),
    Armed(SafetyOutputStage<Armed>),
}

// ============================================================================
// P1 4 kHz 硬实时控制主环（TIM7 P1：并行 SPI DMA + DTCM + DShot600）
// ============================================================================

#[embassy_executor::task]
pub async fn p1_fast_control_task(
    mut sensors: RtSensors,
    mut output: X7OutputStage<'static>,
    initial_params: CoreParams,
) -> ! {
    RT_PARAMS_CACHE.lock(|c| c.set(initial_params));
    let mut params = initial_params;
    let mut cal_data = cal_data_from_params(&params);

    // 全部高频控制/滤波/标定核心结构驻留 480 MHz 零等待 DTCM (0x2000_0000)
    let allocator_init = DynamicAllocator::from_frame_class(params.frame_class);
    let servo_mask_init = allocator_init.bipolar_servo_mask();
    let mut notch_init: HarmonicNotchBank<3> = HarmonicNotchBank::new(
        P1_FREQ_HZ,
        params.ins_hntch_freq_hz,
        params.ins_hntch_bw_hz,
        params.ins_hntch_att_db,
    );
    notch_init.set_freq_smoothing(0.15);
    notch_init.set_harmonic_mask(params.ins_hntch_hmncs as u32);
    notch_init.set_freq_bounds(45.0, P1_FREQ_HZ * 0.45);

    let dtcm = init_p1_dtcm(P1DtcmState {
        voter: MultiImuVoter::new(VoterConfig::default()),
        imu_front: ImuFrontend::new(P1_FREQ_HZ, params.gyro_lpf_hz, 20.0),
        notch: notch_init,
        pid: CascadedPidController::new().with_d_lpf_hz(params.atc_rat_rll_fltd),
        allocator: allocator_init,
        motor_test: MotorTestController::new().with_servo_channels(servo_mask_init),
        gyro_cal: GyroCalibrator::new(),
        accel_cal: AccelCalibrator::new().with_samples_per_face(256),
        boot_gyro_cal: BootGyroCalibrator::new(),
        per_imu_cal: PerImuCalibration::new(cal_data),
        boot_gyro_cal_done: cfg!(feature = "renode-sim"),
    });
    dtcm.pid.set_rate_imax([params.atc_rat_rll_imax, params.atc_rat_pit_imax, params.atc_rat_yaw_imax]);
    dtcm.pid.set_d_lpf_hz_axes([params.atc_rat_rll_fltd, params.atc_rat_pit_fltd, params.atc_rat_yaw_flte]);
    if !dtcm.boot_gyro_cal_done {
        dtcm.boot_gyro_cal.start_boot_cal(P1_FREQ_HZ as u32);
    }
    let (axi, sram4) = init_spi_dma_buffers();

    // 预填充静态 SPI 命令首字节（后续每拍仅零拷贝直发 DMA）
    axi.spi4_tx[0] = icm42688p::REG_TEMP_DATA1 | 0x80;
    axi.spi1_tx[0] = icm20689::REG_ACCEL_XOUT_H | 0x80;
    sram4.tx[0] = icm20689::REG_ACCEL_XOUT_H | 0x80;

    let mut arm_stage = ArmStage::Disarmed(SafetyOutputStage::new_disarmed());
    let mut prev_sat = AllocationStatus::default();
    let mut fast_att = Quat::<BodyFrd, WorldNed>::identity();
    let mut fast_gyro_bias = Vec3::<BodyFrd, RadPerSec>::zero();
    let mut last_anchor_seq: u32 = 0;
    let mut last_anchor = EskfToP1Anchor::initial();

    // 标定状态（4 kHz 拍数：陀螺 2000 拍=0.5s，加计每面 256 拍=64ms，水平 512 拍=128ms）
    let mut accel_capturing_face: Option<AccelFace> = None;
    let mut accel_simple_active = false;
    let mut accel_simple_sum = [0.0f64; 3];
    let mut accel_simple_cnt: u16 = 0;

    // 8 拍累加器（4 kHz -> 500 Hz 馈入 P2 稀疏 ESKF）
    let mut sum_gyro = [0.0f32; 3];
    let mut sum_accel = [0.0f32; 3];
    let mut last_imu2_gyro = [0.0f32; 3];
    let mut last_imu2_accel = [0.0f32, 0.0, -STANDARD_GRAVITY_MPS2];
    let mut last_imu3_gyro = [0.0f32; 3];
    let mut last_imu3_accel = [0.0f32, 0.0, -STANDARD_GRAVITY_MPS2];
    let mut decim_cnt: u8 = 0;
    let mut fft_lpf = BiquadLpf::new(P1_FREQ_HZ, 160.0);
    let mut pending_baro_d1: u32 = 0;
    let mut pending_baro_pair: Option<(u32, u32)> = None;
    let mut pending_spi1_mag: Option<([f32; 3], [f32; 3])> = None;

    // 振动指标（高频低开销一阶方差近似）
    let mut accel_lp = [0.0f32, 0.0, -STANDARD_GRAVITY_MPS2];
    let mut vibe_var = [0.0f32; 3];
    let mut clip_count: u32 = 0;

    // 启动首次 MS5611 D1 转换
    if sensors.baro_ok {
        axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
        sensors.cs_ms5611_imu.set_low();
        #[cfg(not(feature = "renode-sim"))]
        let _ = sensors.spi4.write(&axi.spi4_baro_tx[..1]).await;
        #[cfg(feature = "renode-sim")]
        let _ = sensors.spi4.blocking_write(&axi.spi4_baro_tx[..1]);
        sensors.cs_ms5611_imu.set_high();
    }

    let dshot_rate_khz = output.dshot_rate_khz();
    let mut test_pwm16 = [1000u16; 16];
    let mut ticker = Ticker::every(Duration::from_micros(P1_PERIOD_US));
    let mut last_tick_us = Instant::now().as_micros();
    let mut loop_count: u32 = 0;
    let mut win_max_jitter_us: u32 = 0;
    let mut win_max_cpu_us: u32 = 0;
    let mut win_max_wall_us: u32 = 0;
    let mut am32_job: Option<Am32DirectionJob> = None;
    let mut on_ground = true;

    loop {
        ticker.next().await;

        let tick_start_us = Instant::now().as_micros();
        let dt_us = tick_start_us.saturating_sub(last_tick_us);
        last_tick_us = tick_start_us;

        let jitter_us = dt_us.abs_diff(P1_PERIOD_US) as u32;
        if loop_count > 80 && jitter_us > win_max_jitter_us {
            win_max_jitter_us = jitter_us;
        }
        loop_count = loop_count.wrapping_add(1);

        // 1. 零等待拉取参数热更新
        if let Some(new_params) = P1_PARAM_SIGNAL.try_take() {
            if (new_params.gyro_lpf_hz - params.gyro_lpf_hz).abs() > 0.1 {
                dtcm.imu_front = ImuFrontend::new(P1_FREQ_HZ, new_params.gyro_lpf_hz, 20.0);
            }
            if new_params.frame_class != params.frame_class {
                dtcm.allocator = DynamicAllocator::from_frame_class(new_params.frame_class);
                dtcm.motor_test
                    .set_servo_channels(dtcm.allocator.bipolar_servo_mask());
            }
            if (new_params.ins_hntch_freq_hz - params.ins_hntch_freq_hz).abs() > 0.5
                || (new_params.ins_hntch_bw_hz - params.ins_hntch_bw_hz).abs() > 0.5
                || (new_params.ins_hntch_att_db - params.ins_hntch_att_db).abs() > 0.5
                || new_params.ins_hntch_hmncs != params.ins_hntch_hmncs
            {
                dtcm.notch = HarmonicNotchBank::new(
                    P1_FREQ_HZ,
                    new_params.ins_hntch_freq_hz,
                    new_params.ins_hntch_bw_hz,
                    new_params.ins_hntch_att_db,
                );
                dtcm.notch.set_freq_smoothing(0.15);
                dtcm.notch.set_harmonic_mask(new_params.ins_hntch_hmncs as u32);
                dtcm.notch.set_freq_bounds(45.0, P1_FREQ_HZ * 0.45);
            }
            dtcm.pid.set_rate_imax([
                new_params.atc_rat_rll_imax,
                new_params.atc_rat_pit_imax,
                new_params.atc_rat_yaw_imax,
            ]);
            dtcm.pid.set_d_lpf_hz_axes([
                new_params.atc_rat_rll_fltd,
                new_params.atc_rat_pit_fltd,
                new_params.atc_rat_yaw_flte,
            ]);
            cal_data = cal_data_from_params(&new_params);
            dtcm.per_imu_cal = PerImuCalibration::new(cal_data);
            params = new_params;
        }

        // 零等待拉取标定指令（仅允许未解锁时执行）
        let is_currently_armed = matches!(arm_stage, ArmStage::Armed(_));
        if let Some(cal_cmd) = CAL_CMD_SIGNAL.try_take() {
            if is_currently_armed {
                let _ = CAL_EVENT_CH.try_send(CalEvent::Failed("Cal denied: vehicle armed"));
            } else {
                match cal_cmd {
                    CalCommand::Gyro => {
                        dtcm.gyro_cal.start(2000, 0.08);
                        let _ = CAL_EVENT_CH
                            .try_send(CalEvent::StatusMsg("Gyro cal started: keep vehicle still"));
                    }
                    CalCommand::AccelStart => {
                        dtcm.accel_cal.start();
                        accel_capturing_face = None;
                        accel_simple_active = false;
                        let _ = CAL_EVENT_CH.try_send(CalEvent::AccelFacePrompt(AccelFace::Level));
                    }
                    CalCommand::AccelFace(face) => {
                        if !dtcm.accel_cal.is_active() {
                            dtcm.accel_cal.start();
                        }
                        accel_capturing_face = Some(face);
                    }
                    CalCommand::AccelSimple => {
                        accel_simple_active = true;
                        accel_simple_sum = [0.0; 3];
                        accel_simple_cnt = 0;
                        let _ = CAL_EVENT_CH
                            .try_send(CalEvent::StatusMsg("Simple level accel cal started"));
                    }
                    CalCommand::BaroZero => {
                        BARO_ZERO_REQ.store(true, Ordering::Release);
                        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg("Baro ground zeroed"));
                    }
                    CalCommand::Cancel => {
                        dtcm.gyro_cal.cancel();
                        dtcm.accel_cal.cancel();
                        accel_capturing_face = None;
                        accel_simple_active = false;
                        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg("Calibration cancelled"));
                    }
                }
            }
        }

        // 2. SPI 采集（真机：三总线并行 DMA；Renode STM32H743 联合仿真：硬件 SPI4 同步传输）
        #[cfg(not(feature = "renode-sim"))]
        let (ok4, ok1, ok6) = {
            let icm42688_ok = sensors.icm42688_ok;
            let icm20689_1_ok = sensors.icm20689_1_ok;
            let icm20689_2_ok = sensors.icm20689_2_ok;

            let spi4_fut = async {
                if icm42688_ok {
                    sensors.cs_icm42688.set_low();
                    let ok = sensors
                        .spi4
                        .transfer(&mut axi.spi4_rx[..15], &axi.spi4_tx[..15])
                        .await
                        .is_ok();
                    sensors.cs_icm42688.set_high();
                    ok
                } else {
                    false
                }
            };
            let spi1_fut = async {
                if icm20689_1_ok {
                    sensors.cs_icm20689_1.set_low();
                    let ok = sensors
                        .spi1
                        .transfer(&mut axi.spi1_rx[..15], &axi.spi1_tx[..15])
                        .await
                        .is_ok();
                    sensors.cs_icm20689_1.set_high();
                    ok
                } else {
                    false
                }
            };
            let spi6_fut = async {
                if icm20689_2_ok {
                    sensors.cs_icm20689_2.set_low();
                    let ok = sensors
                        .spi6
                        .transfer(&mut sram4.rx[..15], &sram4.tx[..15])
                        .await
                        .is_ok();
                    sensors.cs_icm20689_2.set_high();
                    ok
                } else {
                    false
                }
            };

            join3(spi4_fut, spi1_fut, spi6_fut).await
        };

        #[cfg(feature = "renode-sim")]
        let (ok4, ok1, ok6) = {
            let ok4 = if sensors.icm42688_ok {
                sensors.cs_icm42688.set_low();
                let ok = sensors
                    .spi4
                    .blocking_transfer(&mut axi.spi4_rx[..15], &axi.spi4_tx[..15])
                    .is_ok();
                sensors.cs_icm42688.set_high();
                ok
            } else {
                false
            };
            (ok4, false, false)
        };

        // MS5611 气压采样（真机 100 Hz 错峰每 40 拍；Renode 200 Hz 下每 10 拍 = 10 Hz 完整 D1/D2）
        #[cfg(not(feature = "renode-sim"))]
        if sensors.baro_ok {
            let phase = loop_count % 80;
            if phase == 40 {
                axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors
                    .spi4
                    .transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4])
                    .await;
                sensors.cs_ms5611_imu.set_high();
                pending_baro_d1 = ms5611::parse_adc_24(&[
                    axi.spi4_baro_rx[1],
                    axi.spi4_baro_rx[2],
                    axi.spi4_baro_rx[3],
                ]);
                axi.spi4_baro_tx[0] = CMD_CONVERT_D2_4096;
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors.spi4.write(&axi.spi4_baro_tx[..1]).await;
                sensors.cs_ms5611_imu.set_high();
            } else if phase == 0 {
                axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors
                    .spi4
                    .transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4])
                    .await;
                sensors.cs_ms5611_imu.set_high();
                let d2 = ms5611::parse_adc_24(&[
                    axi.spi4_baro_rx[1],
                    axi.spi4_baro_rx[2],
                    axi.spi4_baro_rx[3],
                ]);
                axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors.spi4.write(&axi.spi4_baro_tx[..1]).await;
                sensors.cs_ms5611_imu.set_high();
                if pending_baro_d1 > 0 && d2 > 0 {
                    pending_baro_pair = Some((pending_baro_d1, d2));
                }
            }
        }

        #[cfg(feature = "renode-sim")]
        if sensors.baro_ok {
            let phase = loop_count % 20;
            if phase == 10 {
                axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors
                    .spi4
                    .blocking_transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4]);
                sensors.cs_ms5611_imu.set_high();
                pending_baro_d1 = ms5611::parse_adc_24(&[
                    axi.spi4_baro_rx[1],
                    axi.spi4_baro_rx[2],
                    axi.spi4_baro_rx[3],
                ]);
                axi.spi4_baro_tx[0] = CMD_CONVERT_D2_4096;
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors.spi4.blocking_write(&axi.spi4_baro_tx[..1]);
                sensors.cs_ms5611_imu.set_high();
            } else if phase == 0 {
                axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors
                    .spi4
                    .blocking_transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4]);
                sensors.cs_ms5611_imu.set_high();
                let d2 = ms5611::parse_adc_24(&[
                    axi.spi4_baro_rx[1],
                    axi.spi4_baro_rx[2],
                    axi.spi4_baro_rx[3],
                ]);
                axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
                sensors.cs_ms5611_imu.set_low();
                let _ = sensors.spi4.blocking_write(&axi.spi4_baro_tx[..1]);
                sensors.cs_ms5611_imu.set_high();
                if pending_baro_d1 > 0 && d2 > 0 {
                    pending_baro_pair = Some((pending_baro_d1, d2));
                }
            }
        }

        // 兼容早期批次 SPI1 RM3100（50 Hz = 每 80 拍）
        #[cfg(not(feature = "renode-sim"))]
        if sensors.rm3100_ok && loop_count % 80 == 20 {
            if let Some(cs_rm) = sensors.cs_rm3100.as_mut() {
                axi.spi1_mag_tx[0] = rm3100::REG_STATUS | 0x80;
                axi.spi1_mag_tx[1] = 0;
                let spi_mode3 = SpiMode {
                    polarity: Polarity::IdleHigh,
                    phase: Phase::CaptureOnSecondTransition,
                };
                let mut spi1_slow_cfg = SpiConfig::default();
                spi1_slow_cfg.mode = spi_mode3;
                spi1_slow_cfg.frequency = Hertz(1_000_000);
                let _ = sensors.spi1.set_config(&spi1_slow_cfg);
                cs_rm.set_low();
                let _ = sensors
                    .spi1
                    .transfer(&mut axi.spi1_mag_rx[..2], &axi.spi1_mag_tx[..2])
                    .await;
                cs_rm.set_high();
                let mut spi1_fast_cfg = SpiConfig::default();
                spi1_fast_cfg.mode = spi_mode3;
                spi1_fast_cfg.frequency = Hertz(8_000_000);
                let _ = sensors.spi1.set_config(&spi1_fast_cfg);
                if (axi.spi1_mag_rx[1] & rm3100::STATUS_DRDY_BIT) != 0 {
                    axi.spi1_mag_tx[0] = rm3100::REG_MX2 | 0x80;
                    axi.spi1_mag_tx[1..10].fill(0);
                    let _ = sensors.spi1.set_config(&spi1_slow_cfg);
                    cs_rm.set_low();
                    let _ = sensors
                        .spi1
                        .transfer(&mut axi.spi1_mag_rx[..10], &axi.spi1_mag_tx[..10])
                        .await;
                    cs_rm.set_high();
                    let _ = sensors.spi1.set_config(&spi1_fast_cfg);
                    let raw9: &[u8; 9] = axi.spi1_mag_rx[1..10].try_into().unwrap();
                    let raw_ut = rm3100::parse_raw_9_ut(
                        raw9,
                        rm3100::DEFAULT_CYCLE_COUNT,
                        SensorRotation::None,
                    );
                    let raw_mg = rm3100::parse_raw_9_mgauss(
                        raw9,
                        rm3100::DEFAULT_CYCLE_COUNT,
                        SensorRotation::None,
                    );
                    pending_spi1_mag = Some((raw_ut, raw_mg));
                }
            }
        }

        // --- 纯 CPU 计算段计时起点（不含 DMA 异步等待） ---
        let cpu_start_us = Instant::now().as_micros();
        let now_ts = TimestampUs(tick_start_us);

        // 3. 解析三路 IMU 帧并执行 TMR 投票（DTCM 热路径）
        let mut boot_gyros = [[0.0f32; 3]; 3];
        let mut boot_accels = [[0.0f32; 3]; 3];
        if ok4 {
            let raw14: &[u8; 14] = axi.spi4_rx[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm42688p::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            if clipped {
                clip_count = clip_count.saturating_add(1);
            }
            boot_gyros[0] = gyro;
            boot_accels[0] = accel;
            let gyro = dtcm.per_imu_cal.apply_gyro(0, gyro);
            let accel = dtcm.per_imu_cal.apply_accel(0, accel);
            dtcm.voter.push_sample(ImuSample {
                imu_id: 0,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }
        if ok1 {
            let raw14: &[u8; 14] = axi.spi1_rx[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm20689::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            boot_gyros[1] = gyro;
            boot_accels[1] = accel;
            let gyro = dtcm.per_imu_cal.apply_gyro(1, gyro);
            let accel = dtcm.per_imu_cal.apply_accel(1, accel);
            last_imu2_gyro = gyro;
            last_imu2_accel = accel;
            dtcm.voter.push_sample(ImuSample {
                imu_id: 1,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }
        if ok6 {
            let raw14: &[u8; 14] = sram4.rx[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm20689::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            boot_gyros[2] = gyro;
            boot_accels[2] = accel;
            let gyro = dtcm.per_imu_cal.apply_gyro(2, gyro);
            let accel = dtcm.per_imu_cal.apply_accel(2, accel);
            last_imu3_gyro = gyro;
            last_imu3_accel = accel;
            dtcm.voter.push_sample(ImuSample {
                imu_id: 2,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        if !dtcm.boot_gyro_cal_done {
            if cfg!(feature = "renode-sim") {
                dtcm.boot_gyro_cal_done = true;
            } else if let BootGyroCalState::Done(biases) =
                dtcm.boot_gyro_cal.push_samples(boot_gyros, boot_accels)
            {
                for (idx, bias) in biases.into_iter().enumerate() {
                    if let Some(cal) = dtcm.per_imu_cal.get_mut(idx) {
                        cal.gyro_offset_rad_s = bias;
                    }
                }
                dtcm.boot_gyro_cal_done = true;
                push_status_event(6, "Boot gyro calibration complete");
            }
        }

        let mut voted = dtcm.voter.vote(now_ts);
        let cal_g = voted.sample.gyro.raw;
        let cal_a = voted.sample.accel.raw;
        let manual_gyro = if ok4 { boot_gyros[0] } else { cal_g };
        let manual_accel = if ok4 { boot_accels[0] } else { cal_a };

        // 4. 在线标定原始样本捕获（仅未补偿原始值）
        if dtcm.gyro_cal.is_active() {
            if let GyroCalStatus::Done(bias) = dtcm.gyro_cal.push_sample(manual_gyro, manual_accel) {
                cal_data.gyro_offset_rad_s = bias;
                dtcm.per_imu_cal = PerImuCalibration::new(cal_data);
                let _ = CAL_EVENT_CH.try_send(CalEvent::GyroDone(bias));
            }
        }
        if let Some(face) = accel_capturing_face {
            if dtcm.accel_cal.capture_face_sample(face, manual_accel) {
                accel_capturing_face = None;
                if dtcm.accel_cal.all_faces_captured() {
                    let mut faces = [[0.0f32; 3]; 6];
                    for (idx, slot) in faces.iter_mut().enumerate() {
                        if let Some(f) = AccelFace::from_index(idx as u8) {
                            if let Some(avg) = dtcm.accel_cal.face_average(f) {
                                *slot = avg;
                            }
                        }
                    }
                    dtcm.accel_cal.cancel();
                    let _ = CAL_EVENT_CH.try_send(CalEvent::AccelSolveFaces(faces));
                } else if let Some(next_face) = (0u8..6)
                    .filter_map(AccelFace::from_index)
                    .find(|&f| !dtcm.accel_cal.is_face_captured(f))
                {
                    let _ = CAL_EVENT_CH.try_send(CalEvent::AccelFacePrompt(next_face));
                }
            }
        }
        if accel_simple_active {
            for i in 0..3 {
                accel_simple_sum[i] += manual_accel[i] as f64;
            }
            accel_simple_cnt += 1;
            if accel_simple_cnt >= 512 {
                let inv = 1.0 / (accel_simple_cnt as f64);
                let avg = [
                    (accel_simple_sum[0] * inv) as f32,
                    (accel_simple_sum[1] * inv) as f32,
                    (accel_simple_sum[2] * inv) as f32,
                ];
                let res = AccelCalResult {
                    offset_mps2: [avg[0], avg[1], avg[2] + STANDARD_GRAVITY_MPS2],
                    scale: [1.0, 1.0, 1.0],
                    rms_error_mps2: 0.0,
                };
                cal_data.apply_accel_result(res);
                dtcm.per_imu_cal = PerImuCalibration::new(cal_data);
                accel_simple_active = false;
                let _ = CAL_EVENT_CH.try_send(CalEvent::AccelSimpleDone(res));
            }
        }

        // 5. 前向标定补偿 + 4 kHz 动态谐波陷波 + 4 kHz 前端二阶低通滤波
        voted.sample.accel = Vec3::<BodyFrd, Mps2>::new(cal_a[0], cal_a[1], cal_a[2]);
        if params.harmonic_notch_enable {
            let notched = dtcm.notch.apply(cal_g);
            voted.sample.gyro = Vec3::<BodyFrd, RadPerSec>::new(notched[0], notched[1], notched[2]);
        } else {
            voted.sample.gyro = Vec3::<BodyFrd, RadPerSec>::new(cal_g[0], cal_g[1], cal_g[2]);
        }
        let fft_filtered_x = fft_lpf.apply(cal_g[0]);

        // 振动能量指标（4 kHz 下 alpha=0.005 对应同等时间常数）
        for i in 0..3 {
            accel_lp[i] += 0.005 * (cal_a[i] - accel_lp[i]);
            let diff = cal_a[i] - accel_lp[i];
            vibe_var[i] += 0.005 * (diff * diff - vibe_var[i]);
        }

        let filt = dtcm.imu_front.process(&voted.sample, P1_DT_S);

        // 6. 与 P2 (500 Hz Sparse ESKF) 锚点同步 + 拍间 4 kHz 零相位滞后捷联外推
        let anchor = ESKF_TO_P1.lock(|c| c.get());
        if anchor.seq != last_anchor_seq {
            last_anchor_seq = anchor.seq;
            last_anchor = anchor;
            fast_att = anchor.att_b2n;
            fast_gyro_bias = anchor.gyro_bias;
            if params.harmonic_notch_enable
                && (anchor.notch_target_hz - dtcm.notch.center_hz()).abs() > 2.0
            {
                dtcm.notch.update_center_freq(anchor.notch_target_hz);
            }
        }
        let omega = filt.gyro - fast_gyro_bias;
        fast_att = fast_att.integrate_body_rate(omega, P1_DT_S);

        let fast_state = VehicleState {
            timestamp: now_ts,
            att_b2n: fast_att,
            gyro_body: omega,
            pos_ned: last_anchor.pos_ned,
            vel_ned: last_anchor.vel_ned,
            airspeed_mps: None,
            active_ekf_lane: 0,
            attitude_healthy: last_anchor.attitude_healthy && (voted.healthy_mask != 0),
            position_healthy: last_anchor.position_healthy,
        };

        // 7. 4 kHz Type-State 安全状态机 + 级联姿态/角速率 PID + 11 机型分配 + DO_MOTOR_TEST
        let ctrl_in = read_control_input();
        let safety_engaged = safety_buzzer::is_safety_engaged();
        if matches!(arm_stage, ArmStage::Armed(_)) {
            let manual_thr_mode = matches!(
                last_anchor.mode,
                FlightMode::Stabilize | FlightMode::Acro | FlightMode::Manual | FlightMode::Sport | FlightMode::Drift | FlightMode::AutoTune
            );
            if manual_thr_mode {
                // 对齐 ArduPilot Copter 默认 Stabilize 逻辑：油门拉到底（< 5%）即回地面怠速并清积分，
                // 避免接地或打左下角 1.5s 上锁时电机飙满油门；推油门 >= 5% 立即启用完整三轴自稳。
                on_ground = ctrl_in.rc.throttle < 0.05;
            } else if last_anchor.setpoint.collective_thrust < 0.05 {
                on_ground = true;
            } else if ctrl_in.rc.throttle > 0.25 || last_anchor.setpoint.collective_thrust > 0.25 {
                on_ground = false;
            }
        }
        let bipolar_mask = dtcm.allocator.bipolar_servo_mask();
        let (next_stage, act_cmd) = match arm_stage {
            ArmStage::Disarmed(stage) => {
                if ctrl_in.arm_request {
                    if safety_engaged || ctrl_in.emergency_stop {
                        set_arm_request(false);
                        safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
                        push_status_event(
                            3,
                            if safety_engaged {
                                "PreArm: Hardware safety switch"
                            } else {
                                "PreArm: Emergency stop active"
                            },
                        );
                        let cmd = stage.safe_disarmed_frame(now_ts);
                        (ArmStage::Disarmed(stage), cmd)
                    } else {
                        let checks = PreArmChecks {
                            safety_switch_disengaged: !safety_engaged,
                            emergency_stop: ctrl_in.emergency_stop,
                            gyro_calibrated: dtcm.boot_gyro_cal_done,
                            accel_calibrated: cfg!(feature = "renode-sim") || params.ins_accoffs_x.abs() > 1e-6 || params.ins_accoffs_y.abs() > 1e-6 || params.ins_accoffs_z.abs() > 1e-6,
                            imu_healthy: voted.healthy_mask != 0,
                            imu_agreeing: voted.healthy_mask.count_ones() >= 2 || cfg!(feature = "renode-sim"),
                            baro_healthy: cfg!(feature = "renode-sim") || last_anchor.baro_ok,
                            compass_healthy: cfg!(feature = "renode-sim") || last_anchor.mag_ok,
                            board_5v: if cfg!(feature = "renode-sim") { 5.0 } else { power_adc::read_power_readings().vdd_5v_v },
                            rc_present: !ctrl_in.rc.failsafe,
                            rc_calibrated: crate::periph::rc_calibration_valid(&params),
                            position_required: matches!(last_anchor.mode,
                                FlightMode::Loiter | FlightMode::PosHold | FlightMode::Guided |
                                FlightMode::Auto | FlightMode::Rtl | FlightMode::Circle |
                                FlightMode::SmartRtl | FlightMode::Brake | FlightMode::FlowHold |
                                FlightMode::ZigZag | FlightMode::Follow | FlightMode::SystemId),
                            arming_check: params.arming_check,
                        };
                        match stage.try_arm_checked(&fast_state, &ctrl_in.battery, &ctrl_in.rc, &params, &checks) {
                            Ok(armed_stage) => {
                                dtcm.motor_test.stop();
                                dtcm.pid.reset();
                                prev_sat = AllocationStatus::default();
                                safety_buzzer::play_tone(BuzzerTonePattern::Arming);
                                safety_buzzer::set_system_armed(true);
                                on_ground = true;
                                push_status_event(6, "Arming motors");
                                let cmd = armed_stage.build_armed_frame(
                                    now_ts,
                                    &[0.0; 16],
                                    &bipolar_mask,
                                );
                                (ArmStage::Armed(armed_stage), cmd)
                            }
                            Err((still_disarmed, flags)) => {
                                set_arm_request(false);
                                safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
                                push_status_event(3, flags.reason());
                                let cmd = still_disarmed.safe_disarmed_frame(now_ts);
                                (ArmStage::Disarmed(still_disarmed), cmd)
                            }
                        }
                    }
                } else {
                    let cmd = stage.safe_disarmed_frame(now_ts);
                    (ArmStage::Disarmed(stage), cmd)
                }
            }
            ArmStage::Armed(stage) => {
                if !ctrl_in.arm_request
                    || ctrl_in.emergency_stop
                    || safety_engaged
                    || matches!(last_anchor.failsafe_action, FailsafeAction::DisarmKill)
                {
                    let disarmed = stage.disarm();
                    set_arm_request(false);
                    safety_buzzer::set_system_armed(false);
                    on_ground = true;
                    dtcm.pid.reset();
                    prev_sat = AllocationStatus::default();
                    safety_buzzer::play_tone(BuzzerTonePattern::Disarm);
                    push_status_event(6, "Disarming motors");
                    let cmd = disarmed.safe_disarmed_frame(now_ts);
                    (ArmStage::Disarmed(disarmed), cmd)
                } else {
                    let wrench = dtcm.pid.update_with_ground_state(
                        P1_DT_S,
                        &last_anchor.setpoint,
                        &fast_state,
                        &filt,
                        &params,
                        prev_sat,
                        on_ground,
                    );
                    let mut norm_out = [0.0f32; 16];
                    prev_sat = dtcm.allocator.allocate(
                        &wrench,
                        &ActuatorFeedback::default(),
                        &mut norm_out,
                    );
                    let mc_motors = dtcm.allocator.multicopter_motor_count();
                    if mc_motors > 0 {
                        rp_control::apply_multicopter_idle_scaling_with_ground_state(
                            mc_motors,
                            last_anchor.setpoint.collective_thrust,
                            &mut norm_out,
                            params.mot_spin_arm,
                            params.mot_spin_min,
                            on_ground,
                        );
                    }
                    let cmd = stage.build_armed_frame(now_ts, &norm_out, &bipolar_mask);
                    (ArmStage::Armed(stage), cmd)
                }
            }
        };
        arm_stage = next_stage;

        if let Some(mcmd) = MOTOR_TEST_SIGNAL.try_take() {
            match mcmd {
                MotorTestCmd::Start(req) => {
                    let _ =
                        dtcm.motor_test
                            .start(req, act_cmd.armed, safety_engaged, tick_start_us);
                }
                MotorTestCmd::Stop => dtcm.motor_test.stop(),
            }
        }

        if am32_job.is_none() {
            if let Some(req) = AM32_DIRECTION_SIGNAL.try_take() {
                if !act_cmd.armed && !safety_engaged && dshot_rate_khz > 0 {
                    dtcm.motor_test.stop();
                    am32_job = Some(Am32DirectionJob {
                        motor_mask: req.motor_mask,
                        command: if req.reversed {
                            AM32_CMD_SET_REVERSED_DIRECTION
                        } else {
                            AM32_CMD_SET_NORMAL_DIRECTION
                        },
                        frames_left: 6,
                        wait_ticks: 0,
                    });
                } else {
                    push_status_event(4, "AM32 direction rejected: DShot/safety gate");
                }
            }
        }
        let mtest_active = !act_cmd.armed
            && dtcm.motor_test.update(
                tick_start_us,
                act_cmd.armed,
                safety_engaged,
                &mut test_pwm16,
            );

        let cpu_us = Instant::now().as_micros().saturating_sub(cpu_start_us) as u32;
        if cpu_us > win_max_cpu_us {
            win_max_cpu_us = cpu_us;
        }

        // 8. 硬件输出：DShot600/300/150 DMA（异步不阻塞 CPU）或 400 Hz PWM
        // 若后台正在执行 AM32 单线 Bootloader 参数直读/直写，且当前处于未解锁安全态，
        // 暂停对 TIM5/PH10..PI0 的任何访问并确认交出引脚控制权。
        let passthrough_active = ESC_PASSTHROUGH_REQ.load(Ordering::Acquire)
            && !act_cmd.armed
            && !mtest_active
            && !safety_engaged;
        if passthrough_active {
            am32_job = None;
            ESC_PASSTHROUGH_ACK.store(true, Ordering::Release);
        } else {
            ESC_PASSTHROUGH_ACK.store(false, Ordering::Release);
            let aux_ov = if !act_cmd.armed && !safety_engaged {
                AUX_SERVO_OVERRIDE.lock(|c| c.get())
            } else {
                [0u16; 4]
            };
            let mut am32_config_active = false;
            if let Some(mut job) = am32_job {
                if job.wait_ticks > 0 {
                    // 等待间隔期间绝不能发 DShot 0 帧，否则 AM32 会把 command_count 清零。
                    job.wait_ticks -= 1;
                    am32_config_active = true;
                    am32_job = Some(job);
                } else if output
                    .apply_am32_command(job.motor_mask, job.command)
                    .await
                {
                    am32_config_active = true;
                    if job.frames_left > 1 {
                        job.frames_left -= 1;
                        job.wait_ticks = 3;
                        am32_job = Some(job);
                    } else if job.command == AM32_CMD_SAVE_SETTINGS {
                        am32_job = None;
                        push_status_event(6, "AM32 direction saved");
                    } else {
                        job.command = AM32_CMD_SAVE_SETTINGS;
                        job.frames_left = 6;
                        job.wait_ticks = 20;
                        am32_job = Some(job);
                    }
                } else {
                    am32_job = None;
                    push_status_event(4, "AM32 direction rejected: PWM output");
                }
            }
            if am32_config_active {
                // 配置帧已经由上面的 DShot 输出发出，本拍不再叠加普通 PWM/DShot 帧。
            } else if mtest_active {
                output.apply_motor_test(&test_pwm16).await;
            } else {
                output.apply_normal(&act_cmd, aux_ov).await;
            }
        }
        let applied_pwm = output.last_applied_us();

        let wall_us = Instant::now().as_micros().saturating_sub(tick_start_us) as u32;
        if wall_us > win_max_wall_us {
            win_max_wall_us = wall_us;
        }

        // 9. 8 拍惯导均值抽取 → 500 Hz 唤醒 P2 稀疏 ESKF（零等待、零拷贝）
        for i in 0..3 {
            sum_gyro[i] += filt.gyro.raw[i];
            sum_accel[i] += filt.accel.raw[i];
        }
        decim_cnt += 1;
        if decim_cnt >= P2_DECIM_DIV {
            let inv = 1.0 / (P2_DECIM_DIV as f32);
            let pkt = ImuDecimPacket {
                timestamp_us: tick_start_us,
                avg_gyro: [sum_gyro[0] * inv, sum_gyro[1] * inv, sum_gyro[2] * inv],
                avg_accel: [sum_accel[0] * inv, sum_accel[1] * inv, sum_accel[2] * inv],
                imu2_gyro: last_imu2_gyro,
                imu2_accel: last_imu2_accel,
                imu3_gyro: last_imu3_gyro,
                imu3_accel: last_imu3_accel,
                fft_sample_x: fft_filtered_x,
                dt_s: P2_DT_S,
                imu_healthy: filt.healthy && (voted.healthy_mask != 0),
                active_imu: voted.active_imu,
                healthy_mask: voted.healthy_mask,
                temp_c: voted.sample.temp_c,
                vibe_rms: [
                    sqrt_approx(vibe_var[0]),
                    sqrt_approx(vibe_var[1]),
                    sqrt_approx(vibe_var[2]),
                ],
                clip_count,
                baro_raw: pending_baro_pair.take(),
                spi1_mag_raw: pending_spi1_mag.take(),
                armed: act_cmd.armed,
                safety_engaged,
                motor_test_active: mtest_active,
                cal_active: dtcm.gyro_cal.is_active()
                    || dtcm.accel_cal.is_active()
                    || accel_simple_active,
                dshot_rate_khz,
                pwm_us: applied_pwm,
                p1_loop_count: loop_count,
                p1_max_jitter_us: win_max_jitter_us,
                p1_max_cpu_us: win_max_cpu_us,
                p1_max_wall_us: win_max_wall_us,
                boot_gyro_cal_done: dtcm.boot_gyro_cal_done,
                on_ground,
            };
            sum_gyro = [0.0; 3];
            sum_accel = [0.0; 3];
            decim_cnt = 0;

            if loop_count.is_multiple_of(P1_FREQ_HZ as u32) {
                win_max_jitter_us = 0;
                win_max_cpu_us = 0;
                win_max_wall_us = 0;
            }
            ESKF_IMU_SIGNAL.signal(pkt);
        }
    }
}

// ============================================================================
// P2 500 Hz 稀疏对称 15 态 Joseph ESKF + 导航/模式/FFT 环（TIM6_DAC P2）
// ============================================================================

#[embassy_executor::task]
pub async fn p2_eskf_fusion_task(
    baro_prom: Ms5611Prom,
    baro_ok: bool,
    rm3100_spi1_ok: bool,
    initial_params: CoreParams,
) -> ! {
    let mut params = initial_params;
    let mut cal_data = cal_data_from_params(&params);
    let mut vehicle_class = VehicleClass::from_frame_class(params.frame_class);

    let mut mode_mgr_init = FlightModeManager::new(FlightMode::Stabilize);
    mode_mgr_init.rtl_altitude_m = params.rtl_alt_m;
    mode_mgr_init.fence.config.enabled = params.fence_enable;
    mode_mgr_init.fence.config.max_radius_m = params.fence_radius_m;
    mode_mgr_init.fence.config.max_alt_m = params.fence_alt_max_m;

    let mut ekf3 = Eskf3Core::new(EskfConfig::default());
    ekf3.set_extended_enabled(params.ek3_enable);

    // P2 EKF3 + FFT + 导航/围栏/任务全部驻留 480 MHz 零等待 DTCM (0x2000_0000)
    let fft_hi_hz = (P2_FREQ_HZ * 0.44).min(220.0);
    let dtcm = init_p2_dtcm(P2DtcmState {
        eskf: ekf3,
        fft_tracker: FftPeakTracker::new(P2_FREQ_HZ, 20.0, fft_hi_hz),
        mode_mgr: mode_mgr_init,
        failsafe: AdvancedFailsafeArbiter::default(),
    });
    dtcm.mode_mgr.apply_params(&params);
    dtcm.failsafe.apply_params(&params);

    let mut baro_pressure_pa: f32 = STANDARD_SEA_LEVEL_PA;
    let mut baro_temp_c: f32 = 25.0;
    let mut baro_alt_ref_m: Option<f32> = None;

    let mut mag_mgauss = [0i16; 3];
    let mut mag_any_ok = rm3100_spi1_ok;
    let mut last_ext_mag_ts: u64 = 0;
    let mut last_gnss_ts: u64 = 0;

    let mut last_fft_peak_hz: f32 = params.ins_hntch_freq_hz;
    let mut notch_target_hz: f32 = params.ins_hntch_freq_hz;
    let mut p2_count: u32 = 0;
    let mut win_p2_max_exec_us: u32 = 0;
    let mut prev_armed = false;
    #[cfg(not(feature = "renode-sim"))]
    let mut last_iwdg_p1_count = 0u32;

    loop {
        let pkt = ESKF_IMU_SIGNAL.wait().await;
        #[cfg(not(feature = "renode-sim"))]
        if pkt.p1_loop_count != last_iwdg_p1_count {
            crate::kick_iwdg();
            last_iwdg_p1_count = pkt.p1_loop_count;
        }
        let p2_start_us = Instant::now().as_micros();
        p2_count = p2_count.wrapping_add(1);

        if p2_count == 1 {
            push_status_event(
                6,
                if dtcm.eskf.extended_enabled() {
                    "EKF3 24-state P2 active"
                } else {
                    "EKF3 extension disabled by EK3_ENABLE"
                },
            );
        }

        // 1. 零等待拉取参数更新与航点同步
        if let Some(new_params) = P2_PARAM_SIGNAL.try_take() {
            if new_params.frame_class != params.frame_class {
                vehicle_class = VehicleClass::from_frame_class(new_params.frame_class);
            }
            dtcm.mode_mgr.rtl_altitude_m = new_params.rtl_alt_m;
            dtcm.mode_mgr.fence.config.enabled = new_params.fence_enable;
            dtcm.mode_mgr.fence.config.max_radius_m = new_params.fence_radius_m;
            dtcm.mode_mgr.fence.config.max_alt_m = new_params.fence_alt_max_m;
            dtcm.mode_mgr.apply_params(&new_params);
            dtcm.failsafe.apply_params(&new_params);
            cal_data = cal_data_from_params(&new_params);
            dtcm.eskf.set_extended_enabled(new_params.ek3_enable);
            params = new_params;
        }
        if BARO_ZERO_REQ.swap(false, Ordering::AcqRel) {
            baro_alt_ref_m = None;
        }
        while let Ok(cmd) = MISSION_CMD_CH.try_receive() {
            match cmd {
                MissionSyncCmd::Clear => dtcm.mode_mgr.mission.clear(),
                MissionSyncCmd::SetItem(item) => {
                    let _ = dtcm.mode_mgr.mission.set_item(item);
                }
            }
        }

        // 2. 500 Hz 稀疏对称 15 态 Joseph ESKF 惯导预测与重力倾角辅助（DTCM 加速）
        let now_ts = TimestampUs(pkt.timestamp_us);
        let avg_filt = ImuFiltered {
            sample_time: now_ts,
            gyro: Vec3::new(pkt.avg_gyro[0], pkt.avg_gyro[1], pkt.avg_gyro[2]),
            accel: Vec3::new(pkt.avg_accel[0], pkt.avg_accel[1], pkt.avg_accel[2]),
            delta_angle_rad: [
                pkt.avg_gyro[0] * pkt.dt_s,
                pkt.avg_gyro[1] * pkt.dt_s,
                pkt.avg_gyro[2] * pkt.dt_s,
            ],
            delta_vel_mps: [
                pkt.avg_accel[0] * pkt.dt_s,
                pkt.avg_accel[1] * pkt.dt_s,
                pkt.avg_accel[2] * pkt.dt_s,
            ],
            delta_dt_s: pkt.dt_s,
            healthy: pkt.imu_healthy,
        };
        let mut state = dtcm.eskf.update_imu(&avg_filt, pkt.dt_s);
        state.attitude_healthy = state.attitude_healthy && (pkt.healthy_mask != 0);

        // 3. 50 Hz MS5611 气压融合
        if baro_ok {
            if let Some((d1, d2)) = pkt.baro_raw {
                let r = baro_prom.compensate(d1, d2);
                if r.pressure_pa > 20_000.0 && r.pressure_pa < 130_000.0 {
                    baro_pressure_pa = r.pressure_pa;
                    baro_temp_c = r.temp_c;
                    let raw_alt_m =
                        ms5611::pressure_to_altitude_m(r.pressure_pa, STANDARD_SEA_LEVEL_PA);
                    let base = *baro_alt_ref_m.get_or_insert(raw_alt_m);
                    let _ = dtcm.eskf.fuse_baro(raw_alt_m - base, 0.25);
                    state = dtcm.eskf.vehicle_state();
                }
            }
        }

        // 4. 50 Hz 磁罗盘融合（优先 SPI1 RM3100，其次 SPI2 RM3100 / I2C3 / DroneCAN）
        if params.compass_enable && params.compass_use {
        if let Some((raw_ut, raw_mg)) = pkt.spi1_mag_raw {
            RAW_MAG_CAL_SAMPLE.lock(|c| c.set((raw_mg, pkt.timestamp_us)));
            let cal_ut = cal_data.apply_mag_ut(raw_ut);
            let cal_mg = cal_data.apply_mag_mgauss(raw_mg);
            mag_mgauss = [cal_mg[0] as i16, cal_mg[1] as i16, cal_mg[2] as i16];
            mag_any_ok = true;
            let _ = dtcm.eskf.fuse_mag(cal_ut, params.compass_dec_rad, 0.04);
            state = dtcm.eskf.vehicle_state();
        } else if p2_count % 10 == 2 {
            let ext = read_ext_mag();
            if ext.timestamp_us != 0 && ext.timestamp_us != last_ext_mag_ts {
                last_ext_mag_ts = ext.timestamp_us;
                let raw_mg = [
                    ext.mag_mgauss[0] as f32,
                    ext.mag_mgauss[1] as f32,
                    ext.mag_mgauss[2] as f32,
                ];
                RAW_MAG_CAL_SAMPLE.lock(|c| c.set((raw_mg, ext.timestamp_us)));
                let cal_ut = cal_data.apply_mag_ut(ext.mag_ut);
                let cal_mg = cal_data.apply_mag_mgauss(raw_mg);
                mag_mgauss = [cal_mg[0] as i16, cal_mg[1] as i16, cal_mg[2] as i16];
                mag_any_ok = true;
                let _ = dtcm.eskf.fuse_mag(cal_ut, params.compass_dec_rad, 0.06);
                state = dtcm.eskf.vehicle_state();
            }
        }
        }

        // 5. 10 Hz GNSS 位置与速度融合
        let gnss = read_gnss_fix();
        if p2_count % 10 == 7 && gnss.fix.valid_fix && gnss.fix.timestamp.as_u64() != last_gnss_ts {
            last_gnss_ts = gnss.fix.timestamp.as_u64();
            if let Some(pos_ned) = gnss.local_ned {
                let _ = dtcm.eskf.fuse_gnss_pos_vel(
                    Vec3::<WorldNed, Meters>::new(pos_ned[0], pos_ned[1], pos_ned[2]),
                    Vec3::<WorldNed, Mps>::new(
                        gnss.fix.vel_ned_mps[0],
                        gnss.fix.vel_ned_mps[1],
                        gnss.fix.vel_ned_mps[2],
                    ),
                    { let v = gnss.fix.h_acc_m.max(0.8); v * v },
                    { let v = gnss.fix.s_acc_mps.max(0.3); v * v },
                );
                state = dtcm.eskf.vehicle_state();
                if !dtcm.mode_mgr.home.valid {
                    dtcm.mode_mgr.set_home_from_state(
                        &state,
                        gnss.fix.lat_deg_1e7,
                        gnss.fix.lon_deg_1e7,
                        gnss.fix.alt_msl_mm as f32 * 0.001,
                    );
                }
            }
        }

        // 6. 500 Hz 64 点 FFT 振动峰值追踪 → 同步动态谐波陷波中心频率给 P1
        if let Some(peak_hz) = dtcm.fft_tracker.push_sample(pkt.fft_sample_x) {
            last_fft_peak_hz = peak_hz;
            notch_target_hz = peak_hz;
        }

        // 7. 模式切换、Home 设置、Failsafe 仲裁与外环制导（生成 AttitudeRateSetpoint 馈入 4 kHz P1）
        if let Some((lat_e7, lon_e7, alt_m)) = HOME_CMD_SIGNAL.try_take() {
            dtcm.mode_mgr
                .set_home_from_state(&state, lat_e7, lon_e7, alt_m);
            push_status_event(6, "EKF3 IMU0 origin set");
        }
        if let Some(target_ned) = GUIDED_TARGET_SIGNAL.try_take() {
            dtcm.mode_mgr.set_guided_target_ned(target_ned);
        }
        if let Some(command) = GUIDED_ATTITUDE_SIGNAL.try_take() {
            dtcm.mode_mgr.set_guided_attitude(
                command.target_att,
                command.collective_thrust,
                command.attitude_mode,
            );
            let _ = dtcm.mode_mgr.set_mode(FlightMode::GuidedNoGps, &state);
        }
        while let Some((sector, distance_m)) = OBSTACLE_SECTOR_SIGNAL.try_take() {
            let _ = dtcm.mode_mgr.update_obstacle_sector(sector, distance_m);
        }
        if let Some(observation) = LANDING_TARGET_SIGNAL.try_take() {
            dtcm.mode_mgr.update_landing_target(observation);
        }
        if let Some(target) = ADSB_SIGNAL.try_take() {
            dtcm.mode_mgr.update_adsb_target(target);
        }
        if let Some(req_mode) = MODE_CMD_SIGNAL.try_take() {
            let prev = dtcm.mode_mgr.mode();
            if dtcm.mode_mgr.set_mode(req_mode, &state) {
                if dtcm.mode_mgr.mode() != prev {
                    push_status_event(6, mode_change_banner(dtcm.mode_mgr.mode()));
                }
            } else {
                push_status_event(4, "Mode change rejected: sensor not ready");
            }
        }
        let mut ctrl_in = read_control_input();
        if params.batt_monitor != 0 {
            let pwr = power_adc::read_power_readings();
            if pwr.timestamp_us != 0 {
                ctrl_in.battery =
                    pwr.to_battery_status(params.batt_low_volt, params.batt_low_volt + 3.6);
            }
            let now_us = Instant::now().as_micros();
            let can_ts_u32 = crate::periph::DRONECAN_BATTERY_TIMESTAMP_US.load(Ordering::Acquire);
            let can_mv = crate::periph::DRONECAN_BATTERY_VOLTAGE_MV.load(Ordering::Acquire);
            let can_age_us = (now_us as u32).wrapping_sub(can_ts_u32);
            if !pwr.batt_healthy && can_ts_u32 != 0 && can_mv >= 3000 && can_age_us < 2_000_000 {
                ctrl_in.battery.voltage_v = can_mv as f32 * 0.001;
                ctrl_in.battery.current_a = crate::periph::DRONECAN_BATTERY_CURRENT_MA.load(Ordering::Acquire) as f32 * 0.001;
                ctrl_in.battery.healthy = true;
                ctrl_in.battery.timestamp = TimestampUs(now_us);
            }
        }
        let raw_fs_decision = dtcm.failsafe.evaluate(P2_DT_S, FailsafeInputs {
            emergency_stop: ctrl_in.emergency_stop,
            crash_detected: false,
            rc_lost: ctrl_in.rc.failsafe,
            gcs_lost: false,
            gps_unhealthy: !state.position_healthy,
            ekf_unhealthy: !state.attitude_healthy,
            terrain_unhealthy: false,
            geofence_breached: false,
            battery_voltage_v: ctrl_in.battery.voltage_v,
            battery_remaining_pct: ctrl_in.battery.remaining_pct as f32,
            battery_healthy: ctrl_in.battery.healthy,
            landed: !pkt.armed,
            armed: pkt.armed,
            position_healthy: state.position_healthy,
        });
        // 严格对齐 ArduPilot：未解锁时绝不因 RC/电池 Failsafe 强行切入 RTL/Land，保持用户当前模式（默认 Stabilize）
        let fs_action = if pkt.armed {
            raw_fs_decision.action
        } else {
            FailsafeAction::None
        };
        dtcm.mode_mgr.set_armed(pkt.armed);
        if pkt.armed && !prev_armed {
            dtcm.mode_mgr.reset_for_arm(&state);
        }
        if pkt.armed {
            dtcm.mode_mgr.apply_failsafe_action(fs_action, &state, vehicle_class);
        }
        if pkt.armed && dtcm.mode_mgr.take_auto_disarm_request() {
            set_arm_request(false);
            push_status_event(6, "Auto-disarm: landed");
        }
        prev_armed = pkt.armed;
        let setpoint = dtcm.mode_mgr.update(
            P2_DT_S,
            vehicle_class,
            &ctrl_in.rc,
            &state,
            &params,
            fs_action,
        );

        let mut prearm_mask = 0u8;
        if !state.attitude_healthy {
            prearm_mask |= PREARM_BIT_ATTITUDE;
        }
        if ctrl_in.battery.healthy && ctrl_in.battery.voltage_v < params.batt_low_volt {
            prearm_mask |= PREARM_BIT_BATTERY;
        }
        if ctrl_in.rc.failsafe {
            prearm_mask |= PREARM_BIT_RC_FAILSAFE;
        }
        if ctrl_in.rc.throttle > 0.08 {
            prearm_mask |= PREARM_BIT_THROTTLE;
        }
        if pkt.safety_engaged {
            prearm_mask |= PREARM_BIT_SAFETY;
        }
        if ctrl_in.emergency_stop {
            prearm_mask |= PREARM_BIT_ESTOP;
        }

        // 发布最新 500 Hz ESKF 锚点与外环期望给 4 kHz P1
        ESKF_TO_P1.lock(|c| {
            c.set(EskfToP1Anchor {
                seq: p2_count,
                att_b2n: state.att_b2n,
                gyro_bias: dtcm.eskf.gyro_bias(),
                pos_ned: state.pos_ned,
                vel_ned: state.vel_ned,
                attitude_healthy: state.attitude_healthy,
                position_healthy: state.position_healthy,
                setpoint,
                failsafe_action: fs_action,
                notch_target_hz,
                baro_ok: dtcm.eskf.baro_initialized(),
                mag_ok: dtcm.eskf.mag_initialized(),
                mode: dtcm.mode_mgr.mode(),
            })
        });

        let p2_exec_us = Instant::now().as_micros().saturating_sub(p2_start_us) as u32;
        if p2_exec_us > win_p2_max_exec_us {
            win_p2_max_exec_us = p2_exec_us;
        }

        let EulerRpy { roll, pitch, yaw } = state.att_b2n.to_euler();
        let alt_m = dtcm.eskf.altitude_m();
        let ekf3_ext = dtcm.eskf.extended_state();

        // 8. 发布遥测快照（真机 100 Hz，Renode 50 Hz）
        let snap_div = if cfg!(feature = "renode-sim") { 2 } else { 5 };
        if p2_count.is_multiple_of(snap_div) {
            publish_snapshot(RtSnapshot {
                timestamp_us: pkt.timestamp_us,
                roll_rad: roll,
                pitch_rad: pitch,
                yaw_rad: yaw,
                alt_m,
                pos_ned: state.pos_ned.raw,
                vel_ned: state.vel_ned.raw,
                pressure_pa: baro_pressure_pa,
                baro_temp_c,
                gyro_rad_s: state.gyro_body.raw,
                accel_mps2: pkt.avg_accel,
                imu2_gyro_rad_s: pkt.imu2_gyro,
                imu2_accel_mps2: pkt.imu2_accel,
                imu3_gyro_rad_s: pkt.imu3_gyro,
                imu3_accel_mps2: pkt.imu3_accel,
                gyro_bias_rad_s: dtcm.eskf.gyro_bias().raw,
                ekf3_wind_ne_mps: ekf3_ext.wind_ne_mps,
                ekf3_terrain_height_m: ekf3_ext.terrain_height_m,
                ekf3_active_lane: state.active_ekf_lane,
                mag_mgauss,
                temp_c: pkt.temp_c,
                prearm_mask,
                cal_active: pkt.cal_active,
                attitude_wxyz: state.att_b2n.wxyz,
                target_att_wxyz: setpoint.target_att.wxyz,
                target_thrust: setpoint.collective_thrust,
                home_valid: dtcm.mode_mgr.home.valid,
                home_lat_e7: dtcm.mode_mgr.home.lat_1e7,
                home_lon_e7: dtcm.mode_mgr.home.lon_1e7,
                home_alt_mm: (dtcm.mode_mgr.home.alt_m * 1000.0) as i32,
                loop_count: pkt.p1_loop_count,
                p2_loop_count: p2_count,
                active_imu: pkt.active_imu,
                imu_healthy_mask: pkt.healthy_mask,
                baro_ok,
                mag_ok: mag_any_ok,
                imu_healthy: state.attitude_healthy,
                armed: pkt.armed,
                safety_engaged: pkt.safety_engaged,
                motor_test_active: pkt.motor_test_active,
                dshot_rate_khz: pkt.dshot_rate_khz,
                mode: dtcm.mode_mgr.mode(),
                vehicle_class,
                fft_peak_hz: last_fft_peak_hz,
                notch_center_hz: notch_target_hz,
                vibe_mps2: pkt.vibe_rms,
                clip_count: pkt.clip_count,
                mission_seq: dtcm.mode_mgr.mission.current_index() as u16,
                mission_count: dtcm.mode_mgr.mission.len() as u16,
                gps_fix_type: gnss.fix.fix_type,
                gps_sats: gnss.fix.num_sv,
                gps_lat_e7: gnss.fix.lat_deg_1e7,
                gps_lon_e7: gnss.fix.lon_deg_1e7,
                gps_alt_mm: gnss.fix.alt_msl_mm,
                gps_pdop: gnss.fix.pdop,
                gps_groundspeed_mps: gnss.fix.ground_speed_mps,
                rc_channels_us: ctrl_in.rc_channels_us,
                rc_rssi: ctrl_in.rc.link_quality,
                rc_failsafe: ctrl_in.rc.failsafe,
                max_jitter_us: pkt.p1_max_jitter_us,
                p1_max_cpu_us: pkt.p1_max_cpu_us,
                max_exec_us: pkt.p1_max_wall_us,
                p2_max_exec_us: win_p2_max_exec_us,
                pwm_us: pkt.pwm_us,
                boot_gyro_cal_done: pkt.boot_gyro_cal_done,
                on_ground: pkt.on_ground,
                ekf_variances: dtcm.eskf.ekf_variances(),
                ekf_baro_ok: dtcm.eskf.baro_initialized(),
                ekf_gnss_ok: state.position_healthy,
                ekf_mag_ok: dtcm.eskf.mag_initialized(),
            });
        }

        // 9. 50 Hz 推给低优先级黑匣子写 DataFlash .bin
        if p2_count % 10 == 1 {
            let rad2deg = 180.0 / core::f32::consts::PI;
            let mut pwm16 = [1000u16; 16];
            pwm16[..8].copy_from_slice(&pkt.pwm_us);
            let _ = try_push_blackbox(BlackboxSample {
                time_us: pkt.timestamp_us,
                roll_deg: roll * rad2deg,
                pitch_deg: pitch * rad2deg,
                yaw_deg: yaw * rad2deg,
                vel_ned: state.vel_ned.raw,
                gyro: pkt.avg_gyro,
                accel: pkt.avg_accel,
                vibe_mps2: pkt.vibe_rms,
                clip_count: pkt.clip_count,
                alt_m,
                pressure_pa: baro_pressure_pa,
                baro_temp_cdeg: (baro_temp_c * 100.0) as i16,
                mag_mgauss,
                active_imu: pkt.active_imu,
                pwm_us: pwm16,
            });
        }

        // 10. 1 Hz 投递诊断记录给 UART7 并复位 P2 统计窗
        let diag_div = P2_FREQ_HZ as u32;
        if p2_count.is_multiple_of(diag_div) {
            let rad2deg = 180.0 / core::f32::consts::PI;
            let _ = try_push_diag(DiagRecord {
                uptime_s: p2_count / diag_div,
                p1_loops: pkt.p1_loop_count,
                p2_loops: p2_count,
                roll_deg: roll * rad2deg,
                pitch_deg: pitch * rad2deg,
                yaw_deg: yaw * rad2deg,
                alt_m,
                pressure_hpa: baro_pressure_pa * 0.01,
                temp_c: pkt.temp_c,
                active_imu: pkt.active_imu,
                imu_mask: pkt.healthy_mask,
                p1_jit_us: pkt.p1_max_jitter_us,
                p1_cpu_us: pkt.p1_max_cpu_us,
                p1_wall_us: pkt.p1_max_wall_us,
                p2_exec_us: win_p2_max_exec_us,
                armed: pkt.armed,
                usb_connected: USB_CONNECTED_HINT.load(Ordering::Relaxed),
            });
            win_p2_max_exec_us = 0;
        }
    }
}

fn mode_change_banner(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Manual => "Flight mode: MANUAL",
        FlightMode::Acro => "Flight mode: ACRO",
        FlightMode::Stabilize => "Flight mode: STABILIZE",
        FlightMode::AltHold => "Flight mode: ALTHOLD",
        FlightMode::Loiter => "Flight mode: LOITER",
        FlightMode::Guided => "Flight mode: GUIDED",
        FlightMode::Auto => "Flight mode: AUTO",
        FlightMode::Rtl => "Flight mode: RTL",
        FlightMode::Land => "Flight mode: LAND",
        FlightMode::Fbwa => "Flight mode: FBWA",
        FlightMode::Cruise => "Flight mode: CRUISE",
        FlightMode::QStabilize => "Flight mode: QSTABILIZE",
        FlightMode::QHover => "Flight mode: QHOVER",
        FlightMode::QLoiter => "Flight mode: QLOITER",
        FlightMode::QRtl => "Flight mode: QRTL",
        FlightMode::Circle => "Flight mode: CIRCLE",
        FlightMode::Drift => "Flight mode: DRIFT",
        FlightMode::Sport => "Flight mode: SPORT",
        FlightMode::AutoTune => "Flight mode: AUTOTUNE",
        FlightMode::PosHold => "Flight mode: POSHOLD",
        FlightMode::Brake => "Flight mode: BRAKE",
        FlightMode::Throw => "Flight mode: THROW",
        FlightMode::GuidedNoGps => "Flight mode: GUIDED_NOGPS",
        FlightMode::SmartRtl => "Flight mode: SMART_RTL",
        FlightMode::FlowHold => "Flight mode: FLOWHOLD",
        FlightMode::Follow => "Flight mode: FOLLOW",
        FlightMode::ZigZag => "Flight mode: ZIGZAG",
        FlightMode::SystemId => "Flight mode: SYSTEMID",
        FlightMode::Autorotate => "Flight mode: AUTOROTATE",
        FlightMode::Turtle => "Flight mode: TURTLE",
    }
}

#[inline(always)]
fn sqrt_approx(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    let mut y = x;
    let mut i = y.to_bits();
    i = 0x5f37_59df - (i >> 1);
    y = f32::from_bits(i);
    y *= 1.5 - 0.5 * x * y * y;
    x * y
}

// ============================================================================
// Thread Mode 低优先级异步 UART7 诊断打印任务
// ============================================================================

#[embassy_executor::task]
pub async fn diag_uart_task(mut uart: Uart<'static, Blocking>) -> ! {
    let mut line: String<240> = String::new();
    loop {
        let rec = DIAG_CHANNEL.receive().await;
        line.clear();
        let _ = writeln!(
            line,
            "[X7+ {}s] P1={} P2={} imu={}({:03b}) rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m jit={}us p1={}/{}us p2={}us arm={}\r",
            rec.uptime_s,
            rec.p1_loops,
            rec.p2_loops,
            rec.active_imu,
            rec.imu_mask,
            rec.roll_deg,
            rec.pitch_deg,
            rec.yaw_deg,
            rec.alt_m,
            rec.p1_jit_us,
            rec.p1_cpu_us,
            rec.p1_wall_us,
            rec.p2_exec_us,
            rec.armed as u8,
        );
        for chunk in line.as_bytes().chunks(16) {
            let _ = uart.blocking_write(chunk);
            yield_now().await;
        }
    }
}




