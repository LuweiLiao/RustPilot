#![allow(dead_code, unused_imports, unused_variables, unused_assignments)]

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

pub fn to_runtime_power(p: rp_hal_stm32::power_adc::PowerReadings) -> rp_runtime::state::PowerReadings {
    rp_runtime::state::PowerReadings { batt_voltage_v: p.batt_voltage_v, batt_current_a: p.batt_current_a, vdd_5v_v: p.vdd_5v_v, vdd_3v3_v: p.vdd_3v3_v, vservo_v: p.vservo_v, batt_healthy: p.batt_healthy, timestamp_us: p.timestamp_us }
}
pub fn to_hal_tone(t: rp_runtime::state::TonePattern) -> rp_hal_stm32::safety_buzzer::TonePattern {
    match t {
        rp_runtime::state::TonePattern::Startup => rp_hal_stm32::safety_buzzer::TonePattern::Startup,
        rp_runtime::state::TonePattern::Arming => rp_hal_stm32::safety_buzzer::TonePattern::Arming,
        rp_runtime::state::TonePattern::Disarm => rp_hal_stm32::safety_buzzer::TonePattern::Disarm,
        rp_runtime::state::TonePattern::CalSuccess => rp_hal_stm32::safety_buzzer::TonePattern::CalSuccess,
        rp_runtime::state::TonePattern::CalFail => rp_hal_stm32::safety_buzzer::TonePattern::CalFail,
        rp_runtime::state::TonePattern::SafetyToggle => rp_hal_stm32::safety_buzzer::TonePattern::SafetyToggle,
        rp_runtime::state::TonePattern::FailsafeWarn => rp_hal_stm32::safety_buzzer::TonePattern::FailsafeWarn,
    }
}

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
    kernel: rp_runtime::flight_kernel::FastLoopKernel,
}

struct P2DtcmState {
    slow: rp_runtime::flight_kernel::SlowLoopKernel,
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

pub use rp_runtime::state::{
    prearm_reason_text, face_prompt_text, Am32DirectionJob, Am32DirectionRequest, BlackboxSample,
    CalCommand, CalEvent, DiagRecord, EskfToP1Anchor, ExtMagSample, GnssSnapshot,
    GuidedAttitudeCommand, ImuDecimPacket, MissionSyncCmd, MotorTestCmd, PREARM_BIT_ATTITUDE,
    PREARM_BIT_BATTERY, PREARM_BIT_ESTOP, PREARM_BIT_RC_FAILSAFE, PREARM_BIT_SAFETY,
    PREARM_BIT_THROTTLE, RtControlInput,
};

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

fn merge_runtime_snapshot(r: rp_runtime::state::RtSnapshot) -> RtSnapshot {
    let mut s = read_snapshot();
    s.timestamp_us = r.timestamp_us;
    s.roll_rad = r.roll_rad; s.pitch_rad = r.pitch_rad; s.yaw_rad = r.yaw_rad;
    s.alt_m = r.alt_m; s.pressure_pa = r.pressure_pa; s.baro_temp_c = r.baro_temp_c;
    s.pos_ned = r.pos_ned; s.vel_ned = r.vel_ned; s.gyro_rad_s = r.gyro_rad_s; s.accel_mps2 = r.accel_mps2;
    s.imu2_gyro_rad_s = r.imu2_gyro_rad_s; s.imu2_accel_mps2 = r.imu2_accel_mps2; s.imu3_gyro_rad_s = r.imu3_gyro_rad_s; s.imu3_accel_mps2 = r.imu3_accel_mps2;
    s.gyro_bias_rad_s = r.gyro_bias_rad_s; s.mag_mgauss = r.mag_mgauss; s.temp_c = r.temp_c;
    s.prearm_mask = r.prearm_mask; s.cal_active = r.cal_active; s.target_att_wxyz = r.target_att_wxyz; s.target_thrust = r.target_thrust;
    s.home_valid = r.home_valid; s.home_lat_e7 = r.home_lat_e7; s.home_lon_e7 = r.home_lon_e7; s.home_alt_mm = r.home_alt_mm;
    s.loop_count = r.p1_loop_count; s.p2_loop_count = r.p2_loop_count; s.active_imu = r.active_imu; s.imu_healthy_mask = r.healthy_mask;
    s.baro_ok = r.baro_ok; s.mag_ok = r.mag_ok; s.imu_healthy = r.imu_healthy; s.armed = r.armed; s.safety_engaged = r.safety_engaged;
    s.motor_test_active = r.motor_test_active; s.dshot_rate_khz = r.dshot_rate_khz; s.mode = r.mode; s.vehicle_class = r.vehicle_class;
    s.fft_peak_hz = r.fft_peak_hz; s.notch_center_hz = r.notch_target_hz; s.vibe_mps2 = r.vibe_mps2; s.clip_count = r.vibe_clips;
    s.gps_fix_type = r.gps_fix_type; s.gps_sats = r.gps_sats; s.gps_lat_e7 = r.gps_lat_e7; s.gps_lon_e7 = r.gps_lon_e7; s.gps_alt_mm = r.gps_alt_mm; s.gps_pdop = r.gps_eph; s.gps_groundspeed_mps = r.gps_vel_cms as f32 * 0.01;
    s.rc_channels_us = r.rc_channels_us; s.rc_failsafe = r.rc_failsafe; s.max_jitter_us = r.p1_max_jitter_us; s.p1_max_cpu_us = r.p1_max_cpu_us; s.max_exec_us = r.p1_max_wall_us; s.p2_max_exec_us = r.p2_max_exec_us; s.pwm_us = r.pwm_us;
    s.boot_gyro_cal_done = r.boot_gyro_cal_done; s.on_ground = r.on_ground; s.ekf_variances = r.ekf_variances; s.ekf_baro_ok = r.baro_ok; s.ekf_gnss_ok = r.position_healthy; s.ekf_mag_ok = r.mag_ok;
    s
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

    // 全部高频控制/滤波/标定核心结构驻留 480 MHz 零等待 DTCM (0x2000_0000)
    let dtcm = init_p1_dtcm(P1DtcmState {
        kernel: rp_runtime::flight_kernel::FastLoopKernel::new(&params, P1_FREQ_HZ, P2_DECIM_DIV, cfg!(feature = "renode-sim")),
    });
    let (axi, sram4) = init_spi_dma_buffers();

    // 预填充静态 SPI 命令首字节（后续每拍仅零拷贝直发 DMA）
    axi.spi4_tx[0] = icm42688p::REG_TEMP_DATA1 | 0x80;
    axi.spi1_tx[0] = icm20689::REG_ACCEL_XOUT_H | 0x80;
    sram4.tx[0] = icm20689::REG_ACCEL_XOUT_H | 0x80;

    let mut pending_baro_d1: u32 = 0;
    let mut pending_baro_pair: Option<(u32, u32)> = None;
    let mut pending_spi1_mag: Option<([f32; 3], [f32; 3])> = None;

    // 振动指标（高频低开销一阶方差近似）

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
    let on_ground = true;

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

        // 1. 零等待拉取参数热更新与控制命令
        if let Some(new_params) = P1_PARAM_SIGNAL.try_take() {
            dtcm.kernel.apply_params(&new_params);
            params = new_params;
        }
        if let Some(cmd) = CAL_CMD_SIGNAL.try_take() {
            if let Some(ev) = dtcm.kernel.handle_cal_command(cmd) { let _ = CAL_EVENT_CH.try_send(ev); }
        }
        if let Some(cmd) = MOTOR_TEST_SIGNAL.try_take() {
            match cmd {
                MotorTestCmd::Start(req) => { let _ = dtcm.kernel.start_motor_test(req, safety_buzzer::is_safety_engaged(), tick_start_us); }
                MotorTestCmd::Stop => dtcm.kernel.stop_motor_test(),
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

        // 3. 解析三路 IMU 帧并交给 rp-runtime FastLoopKernel
        let now_ts = TimestampUs(tick_start_us);
        let parse_imu = |which: u8| -> Option<ImuSample> {
            let (ok, buf): (bool, &[u8]) = match which {
                0 => (ok4, &axi.spi4_rx[1..15]),
                1 => (ok1, &axi.spi1_rx[1..15]),
                _ => (ok6, &sram4.rx[1..15]),
            };
            if !ok { return None; }
            let raw: &[u8; 14] = buf.try_into().ok()?;
            let (temp_c, gyro, accel, clipped) = if which == 0 {
                icm42688p::parse_burst_14(raw, SensorRotation::Pitch180Yaw270)
            } else {
                icm20689::parse_burst_14(raw, SensorRotation::Pitch180Yaw270)
            };
            Some(ImuSample {
                imu_id: which,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            })
        };
        let raw_imus = [parse_imu(0), parse_imu(1), parse_imu(2)];
        let ctrl = read_control_input();
        let safety_engaged = rp_hal_stm32::safety_buzzer::is_safety_engaged();
        let pwr = rp_hal_stm32::power_adc::read_power_readings();
        let cpu_us = Instant::now().as_micros().saturating_sub(cpu_start_us) as u32;
        win_max_cpu_us = win_max_cpu_us.max(cpu_us);
        let fast_input = rp_runtime::flight_kernel::FastLoopInput {
            raw_imus,
            timestamp_us: tick_start_us,
            gyro: raw_imus[0].map(|x| x.gyro.raw).unwrap_or([0.0; 3]),
            accel: raw_imus[0].map(|x| x.accel.raw).unwrap_or([0.0, 0.0, -STANDARD_GRAVITY_MPS2]),
            anchor: ESKF_TO_P1.lock(|c| c.get()),
            ctrl,
            safety_engaged,
            board_5v: pwr.vdd_5v_v,
            dshot_rate_khz,
            baro_raw: pending_baro_pair.take(),
            spi1_mag_raw: pending_spi1_mag.take(),
            p1_max_jitter_us: win_max_jitter_us,
            p1_max_cpu_us: win_max_cpu_us,
            p1_max_wall_us: win_max_wall_us,
            temp_c: raw_imus[0].map(|x| x.temp_c).unwrap_or(25.0),
            dt_s: P1_DT_S,
            armed: dtcm.kernel.is_armed(),
            esc_passthrough_active: is_esc_passthrough_active(),
        };
        let out = dtcm.kernel.step(&fast_input);
        if out.arm_request_clear { modify_control_input(|ci| ci.arm_request = false); }
        if let Some(armed) = out.system_armed_change { rp_hal_stm32::safety_buzzer::set_system_armed(armed); }
        if let Some(tone) = out.tone { rp_hal_stm32::safety_buzzer::play_tone(to_hal_tone(tone)); }
        if let Some(ev) = out.cal_event { let _ = CAL_EVENT_CH.try_send(ev); }
        for ev in out.status_events.into_iter().flatten() { push_status_event(ev.0, ev.1); }
        let act_cmd = out.act_cmd;
        let mtest_active = out.motor_test_active && !act_cmd.armed;
        test_pwm16 = out.motor_test_pwm16;
        if am32_job.is_none() {
            if let Some(req) = AM32_DIRECTION_SIGNAL.try_take() {
                if !act_cmd.armed && !safety_engaged && dshot_rate_khz > 0 {
                    dtcm.kernel.motor_test.stop();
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

        let wall_us = Instant::now().as_micros().saturating_sub(tick_start_us) as u32;
        win_max_wall_us = win_max_wall_us.max(wall_us);
        if let Some(pkt) = out.decim_pkt { ESKF_IMU_SIGNAL.signal(pkt); }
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
    let dtcm = init_p2_dtcm(P2DtcmState {
        slow: rp_runtime::flight_kernel::SlowLoopKernel::new(&params, P2_DT_S),
    });
    let mut p2_count: u32 = 0;
    let mut win_p2_max_exec_us: u32 = 0;
    #[cfg(not(feature = "renode-sim"))]
    let mut last_iwdg_p1_count = 0u32;

    loop {
        let pkt = ESKF_IMU_SIGNAL.wait().await;
        #[cfg(not(feature = "renode-sim"))]
        if pkt.p1_loop_count != last_iwdg_p1_count {
            rp_hal_stm32::boot::kick_iwdg();
            last_iwdg_p1_count = pkt.p1_loop_count;
        }
        let p2_start_us = Instant::now().as_micros();
        p2_count = p2_count.wrapping_add(1);

        if p2_count == 1 {
            push_status_event(
                6,
                if dtcm.slow.eskf.extended_enabled() {
                    "EKF3 24-state P2 active"
                } else {
                    "EKF3 extension disabled by EK3_ENABLE"
                },
            );
        }

        // 1. Forward P2 commands and execute the shared slow-loop kernel.
        if let Some(p) = P2_PARAM_SIGNAL.try_take() {
            dtcm.slow.apply_params(&p);
            params = p;
        }
        if BARO_ZERO_REQ.swap(false, Ordering::AcqRel) { dtcm.slow.zero_baro(); }
        if let Some(mode) = MODE_CMD_SIGNAL.try_take() { dtcm.slow.request_mode_switch(mode); }
        if let Some((lat, lon, alt)) = HOME_CMD_SIGNAL.try_take() { dtcm.slow.set_home(lat, lon, alt); }
        if let Some(target) = GUIDED_TARGET_SIGNAL.try_take() { dtcm.slow.set_guided_target_ned(target); }
        if let Some(command) = GUIDED_ATTITUDE_SIGNAL.try_take() { dtcm.slow.set_guided_attitude(command); }
        while let Ok(cmd) = MISSION_CMD_CH.try_receive() {
            match cmd {
                MissionSyncCmd::Clear => dtcm.slow.clear_mission(),
                MissionSyncCmd::SetItem(item) => dtcm.slow.set_mission_item(item),
            }
        }
        while let Some((sector, distance)) = OBSTACLE_SECTOR_SIGNAL.try_take() { dtcm.slow.update_obstacle_sector(sector, distance); }
        if let Some(observation) = LANDING_TARGET_SIGNAL.try_take() { dtcm.slow.update_landing_target(observation); }
        if let Some(target) = ADSB_SIGNAL.try_take() { dtcm.slow.update_adsb_target(target); }

        let pwr = rp_hal_stm32::power_adc::read_power_readings();
        let now_us = Instant::now().as_micros();
        let mut ctrl = read_control_input();
        if params.batt_monitor != 0 && pwr.timestamp_us != 0 {
            ctrl.battery = pwr.to_battery_status(params.batt_low_volt, params.batt_low_volt + 3.6);
        }
        let can_ts = crate::periph::DRONECAN_BATTERY_TIMESTAMP_US.load(Ordering::Acquire);
        let can_mv = crate::periph::DRONECAN_BATTERY_VOLTAGE_MV.load(Ordering::Acquire);
        if !pwr.batt_healthy && can_ts != 0 && can_mv >= 3000
            && (now_us as u32).wrapping_sub(can_ts) < 2_000_000
        {
            ctrl.battery.voltage_v = can_mv as f32 * 0.001;
            ctrl.battery.current_a = crate::periph::DRONECAN_BATTERY_CURRENT_MA.load(Ordering::Acquire) as f32 * 0.001;
            ctrl.battery.healthy = true;
            ctrl.battery.timestamp = TimestampUs(now_us);
        }
        modify_control_input(|ci| ci.battery = ctrl.battery);
        let slow_input = rp_runtime::flight_kernel::SlowLoopInput {
            timestamp_us: pkt.timestamp_us,
            pkt,
            baro_prom,
            baro_ok,
            ext_mag: read_ext_mag(),
            gnss: read_gnss_fix(),
            ctrl,
            power: to_runtime_power(pwr),
            p2_exec_us: win_p2_max_exec_us,
            gcs_lost: false,
            crash_detected: false,
            position_healthy: read_snapshot().imu_healthy,
            baro2_pressure_pa: None,
            baro2_temp_c: 25.0,
        };
        let out = dtcm.slow.step(&slow_input);
        ESKF_TO_P1.lock(|c| c.set(out.anchor));
        publish_snapshot(merge_runtime_snapshot(out.snapshot));
        for ev in out.status_events.into_iter().flatten() { push_status_event(ev.0, ev.1); }
        if let Some(bb) = out.blackbox_sample { let _ = try_push_blackbox(bb); }
        if let Some((mag, ts)) = out.raw_mag_for_cal { RAW_MAG_CAL_SAMPLE.lock(|c| c.set((mag, ts))); }
        if out.auto_disarm_requested { modify_control_input(|ci| ci.arm_request = false); }
        let exec_us = Instant::now().as_micros().saturating_sub(p2_start_us) as u32;
        win_p2_max_exec_us = win_p2_max_exec_us.max(exec_us);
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

