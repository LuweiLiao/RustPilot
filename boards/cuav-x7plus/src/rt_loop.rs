//! CUAV X7+ 硬实时 1 kHz 抢占式控制环 v0.4（实飞必备闭环整合版）。
//!
//! ## 中断优先级分层（STM32H743 4-bit NVIC: `P0` 最高 .. `P15` 最低）
//! - `P0` (`TIM2`): Embassy 微秒级单调时钟与 `Ticker` 唤醒源
//! - `P1` (`DMA1_STREAM0`): `TIM5_UP` 4 路硬件 DShot DMA 突发完成中断
//! - `P2` (`TIM7` `InterruptExecutor`): **1 kHz 硬实时采样、三冗余投票、传感器标定前向补偿、
//!   64 点 FFT 动态谐波陷波、1 kHz 捷联姿态推演 + 250 Hz 15 态 Joseph ESKF 融合、
//!   全模式导航/围栏/任务、11 机型动态分配、`DO_MOTOR_TEST` 安全状态机与 PWM/DShot 硬件输出**
//! - `P6` (`OTG_FS`): USB 全速中断
//! - `P8` (`SDMMC1` / `FDCAN1` / `USART1` / `UART8`): 异步外设中断
//! - Thread Mode (最低): USB MAVLink/MAVFTP/Mission、标定后台求解与 FRAM 落盘、
//!   ADC1 电源监测、安全开关/蜂鸣器、次级控制台、UART7、黑匣子、I2C3、OSD、Wasm 沙箱、RGB

use core::cell::Cell;
use core::fmt::Write as FmtWrite;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_executor::{InterruptExecutor, SendSpawner};
use embassy_futures::yield_now;
use embassy_stm32::gpio::Output;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::mode::Master;
use embassy_stm32::spi::Spi;
use embassy_stm32::usart::Uart;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use heapless::String;

use rp_bus::{ActuatorCommand, BatteryStatus, ImuSample, RcInput, TimestampUs};
use rp_control::{
    ActuatorFeedback, AllocationStatus, CascadedPidController, ControlAllocator, DynamicAllocator,
    FftPeakTracker, HarmonicNotchBank, InnerLoopController,
};
use rp_drivers::ext_sensors::dshot::{encode_frame, throttle_from_normalized, DShotRate};
use rp_drivers::ms5611::{
    self, Ms5611Prom, CMD_ADC_READ, CMD_CONVERT_D1_4096, CMD_CONVERT_D2_4096,
    STANDARD_SEA_LEVEL_PA,
};
use rp_drivers::{icm20689, icm42688p, rm3100, SensorRotation};
use rp_estimator::{
    AccelCalResult, AccelCalibrator, AccelFace, EskfConfig, EskfCore, GyroCalStatus,
    GyroCalibrator, ImuFrontend, MultiImuVoter, SensorCalibrationData, StateEstimator, VoterConfig,
    STANDARD_GRAVITY_MPS2,
};
use rp_flight_core::{
    Armed, Disarmed, FailsafeAction, FailsafeArbiter, FlightModeManager, MissionItem,
    MotorTestController, MotorTestRejectReason, MotorTestRequest, SafetyOutputStage,
};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Mps2, RadPerSec, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_protocols::ubx::GnssFix;
use rp_vehicles::{FlightMode, VehicleClass};

use crate::dshot_dma::{X7DShotOutputs, DSHOT_CMD_MOTOR_STOP};
use crate::power_adc;
use crate::pwm::{X7AuxPwm, X7PwmOutputs};
use crate::safety_buzzer::{self, TonePattern};

// ============================================================================
// 硬实时调度参数与中断优先级表
// ============================================================================

pub const RT_PERIOD_US: u64 = 1_000;
pub const RT_FREQ_HZ: f32 = 1_000.0;
pub const RT_DT_S: f32 = 0.001;

pub const PRIO_TIME_DRIVER: Priority = Priority::P0;
pub const PRIO_DMA_DSHOT: Priority = Priority::P1;
pub const PRIO_RT_LOOP: Priority = Priority::P2;
pub const PRIO_USB_OTG: Priority = Priority::P6;
pub const PRIO_PERIPH_ASYNC: Priority = Priority::P8;

// ============================================================================
// P2 抢占式 InterruptExecutor（绑定空闲基本定时器中断 `TIM7`）
// ============================================================================

pub static RT_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
#[allow(non_snake_case)]
fn TIM7() {
    // Safety: 仅在 TIM7 中断向量中调用，且 `start_rt_executor()` 已完成优先级配置与初始化。
    unsafe {
        RT_EXECUTOR.on_interrupt();
    }
}

pub fn configure_irq_priorities() {
    interrupt::TIM2.set_priority(PRIO_TIME_DRIVER);
    interrupt::DMA1_STREAM0.set_priority(PRIO_DMA_DSHOT);
    interrupt::TIM7.set_priority(PRIO_RT_LOOP);
    interrupt::OTG_FS.set_priority(PRIO_USB_OTG);
    interrupt::SDMMC1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::FDCAN1_IT0.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::FDCAN1_IT1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::USART1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::UART8.set_priority(PRIO_PERIPH_ASYNC);
}

pub fn start_rt_executor() -> SendSpawner {
    configure_irq_priorities();
    RT_EXECUTOR.start(interrupt::TIM7)
}

// ============================================================================
// 统一执行器硬件输出级（普通 400Hz PWM 或 4 路 TIM5 DMA DShot + TIM4 辅助 PWM）
// ============================================================================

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

    pub async fn apply_normal(&mut self, cmd: &ActuatorCommand) {
        match self {
            Self::Pwm(p) => p.apply_command(cmd),
            Self::DShot {
                dshot,
                aux,
                last_us,
            } => {
                if !cmd.armed {
                    dshot.send_disarmed_stop(crate::Irqs).await;
                    aux.apply_us([1500; 4]);
                    *last_us = [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500];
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
}

// ============================================================================
// 跨优先级无阻塞快照、控制输入、标定、电机测试与热更新通道
// ============================================================================

pub struct RtSensors {
    pub spi4: Spi<'static, Blocking, Master>,
    pub cs_icm42688: Output<'static>,
    pub cs_ms5611_imu: Output<'static>,
    pub icm42688_ok: bool,
    pub baro_prom: Ms5611Prom,
    pub baro_ok: bool,

    pub spi1: Spi<'static, Blocking, Master>,
    pub cs_icm20689_1: Output<'static>,
    pub cs_rm3100: Option<Output<'static>>,
    pub icm20689_1_ok: bool,
    pub rm3100_ok: bool,

    pub spi6: Spi<'static, Blocking, Master>,
    pub cs_icm20689_2: Output<'static>,
    pub icm20689_2_ok: bool,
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
    pub mag_mgauss: [i16; 3],
    pub temp_c: f32,
    pub loop_count: u32,
    pub active_imu: u8,
    pub imu_healthy_mask: u8,
    pub baro_ok: bool,
    pub mag_ok: bool,
    pub imu_healthy: bool,
    pub armed: bool,
    pub safety_engaged: bool,
    pub motor_test_active: bool,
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
    pub max_jitter_us: u32,
    #[allow(dead_code)]
    pub last_exec_us: u32,
    pub max_exec_us: u32,
    pub pwm_us: [u16; 8],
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
            mag_mgauss: [0; 3],
            temp_c: 25.0,
            loop_count: 0,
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
            max_jitter_us: 0,
            last_exec_us: 0,
            max_exec_us: 0,
            pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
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
    pub loop_count: u32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub alt_m: f32,
    pub pressure_hpa: f32,
    pub temp_c: f32,
    pub active_imu: u8,
    pub imu_mask: u8,
    pub max_jitter_us: u32,
    pub max_exec_us: u32,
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
        mag_mgauss: [0; 3],
        temp_c: 25.0,
        loop_count: 0,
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
        max_jitter_us: 0,
        last_exec_us: 0,
        max_exec_us: 0,
        pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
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

static PARAM_UPDATE_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static MODE_CMD_SIGNAL: Signal<CriticalSectionRawMutex, FlightMode> = Signal::new();
static CAL_CMD_SIGNAL: Signal<CriticalSectionRawMutex, CalCommand> = Signal::new();
static MOTOR_TEST_SIGNAL: Signal<CriticalSectionRawMutex, MotorTestCmd> = Signal::new();
static CAL_EVENT_CH: Channel<CriticalSectionRawMutex, CalEvent, 8> = Channel::new();
static MISSION_CMD_CH: Channel<CriticalSectionRawMutex, MissionSyncCmd, 16> = Channel::new();
static DIAG_CHANNEL: Channel<CriticalSectionRawMutex, DiagRecord, 4> = Channel::new();
static LOG_CHANNEL: Channel<CriticalSectionRawMutex, BlackboxSample, 8> = Channel::new();
static USB_CONNECTED_HINT: AtomicBool = AtomicBool::new(false);
static DIAG_DROPPED: AtomicU32 = AtomicU32::new(0);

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

#[inline]
pub fn publish_control_input(input: RtControlInput) {
    RT_CTRL_IN.lock(|c| c.set(input));
}

#[inline]
pub fn read_control_input() -> RtControlInput {
    RT_CTRL_IN.lock(|c| c.get())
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
    PARAM_UPDATE_SIGNAL.signal(params);
}

#[inline]
pub fn read_current_params() -> CoreParams {
    RT_PARAMS_CACHE.lock(|c| c.get())
}

#[inline]
pub fn poll_param_update() -> Option<CoreParams> {
    PARAM_UPDATE_SIGNAL.try_take()
}

#[inline]
pub fn request_mode_switch(mode: FlightMode) {
    MODE_CMD_SIGNAL.signal(mode);
}

#[inline]
pub fn request_calibration(cmd: CalCommand) {
    CAL_CMD_SIGNAL.signal(cmd);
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

// ============================================================================
// SPI 传感器短帧读写辅助（P2 环独占）
// ============================================================================

#[inline(always)]
fn spi_read_burst(
    spi: &mut Spi<'static, Blocking, Master>,
    cs: &mut Output<'static>,
    start_reg: u8,
    buf: &mut [u8],
) {
    buf[0] = start_reg | 0x80;
    for b in &mut buf[1..] {
        *b = 0x00;
    }
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(buf);
    cs.set_high();
}

#[inline(always)]
fn spi_read_u8(spi: &mut Spi<'static, Blocking, Master>, cs: &mut Output<'static>, reg: u8) -> u8 {
    let mut buf = [reg | 0x80, 0x00];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut buf);
    cs.set_high();
    buf[1]
}

#[inline(always)]
fn ms5611_cmd(spi: &mut Spi<'static, Blocking, Master>, cs: &mut Output<'static>, cmd: u8) {
    cs.set_low();
    let _ = spi.blocking_write(&[cmd]);
    cs.set_high();
}

#[inline(always)]
fn ms5611_read_adc24(spi: &mut Spi<'static, Blocking, Master>, cs: &mut Output<'static>) -> u32 {
    let mut buf = [CMD_ADC_READ, 0, 0, 0];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut buf);
    cs.set_high();
    ms5611::parse_adc_24(&[buf[1], buf[2], buf[3]])
}

enum ArmStage {
    Disarmed(SafetyOutputStage<Disarmed>),
    Armed(SafetyOutputStage<Armed>),
}

// ============================================================================
// P2 抢占式 1 kHz 硬实时控制主环（v0.4 实飞闭环）
// ============================================================================

#[embassy_executor::task]
pub async fn rt_control_loop_task(
    mut sensors: RtSensors,
    mut output: X7OutputStage<'static>,
    initial_params: CoreParams,
) -> ! {
    RT_PARAMS_CACHE.lock(|c| c.set(initial_params));
    let mut params = initial_params;
    let mut cal_data = cal_data_from_params(&params);
    let mut vehicle_class = VehicleClass::from_frame_class(params.frame_class);

    let mut voter = MultiImuVoter::new(VoterConfig::default());
    let mut imu_front = ImuFrontend::new(RT_FREQ_HZ, params.gyro_lpf_hz, 20.0);
    let mut notch: HarmonicNotchBank<3> = HarmonicNotchBank::new(
        RT_FREQ_HZ,
        params.ins_hntch_freq_hz,
        params.ins_hntch_bw_hz,
        params.ins_hntch_att_db,
    );
    notch.set_freq_smoothing(0.15);
    let mut fft_tracker = FftPeakTracker::new(RT_FREQ_HZ * 0.5, 25.0, 220.0);
    let mut last_fft_peak_hz: f32 = params.ins_hntch_freq_hz;
    let mut pending_notch_hz: Option<f32> = None;

    let mut eskf = EskfCore::new(EskfConfig::default());
    let mut mode_mgr = FlightModeManager::new(FlightMode::Stabilize);
    mode_mgr.rtl_altitude_m = params.rtl_alt_m;
    let mut pid = CascadedPidController::new();
    let mut allocator = DynamicAllocator::from_frame_class(params.frame_class);
    let mut failsafe = FailsafeArbiter::default();
    let mut arm_stage = ArmStage::Disarmed(SafetyOutputStage::new_disarmed());
    let mut prev_sat = AllocationStatus::default();
    let mut motor_test = MotorTestController::new().with_servo_channels(allocator.bipolar_servo_mask());

    // 在线标定器状态（陀螺静止零偏 + 6 面加计采集 + 简易水平标定；LM 求解下沉至 Thread Mode）
    let mut gyro_cal = GyroCalibrator::new();
    let mut accel_cal = AccelCalibrator::new().with_samples_per_face(64);
    let mut accel_capturing_face: Option<AccelFace> = None;
    let mut accel_simple_active = false;
    let mut accel_simple_sum = [0.0f64; 3];
    let mut accel_simple_cnt: u16 = 0;

    let mut ticker = Ticker::every(Duration::from_micros(RT_PERIOD_US));
    let mut last_tick_us = Instant::now().as_micros();
    let mut loop_count: u32 = 0;
    let mut window_max_jitter_us: u32 = 0;
    let mut window_max_exec_us: u32 = 0;

    let mut eskf_acc_gyro = [0.0f32; 3];
    let mut eskf_acc_accel = [0.0f32; 3];
    let mut eskf_acc_cnt: u8 = 0;
    let mut cached_state = eskf.vehicle_state();

    let mut accel_lp = [0.0f32, 0.0, -STANDARD_GRAVITY_MPS2];
    let mut vibe_var = [0.0f32; 3];
    let mut clip_count: u32 = 0;

    let mut baro_d1_adc: u32 = 0;
    let mut baro_pressure_pa: f32 = STANDARD_SEA_LEVEL_PA;
    let mut baro_temp_c: f32 = 25.0;
    let mut baro_alt_ref_m: Option<f32> = None;

    let mut mag_mgauss = [0i16; 3];
    let mut mag_any_ok = sensors.rm3100_ok;
    let mut last_ext_mag_ts: u64 = 0;
    let mut last_gnss_ts: u64 = 0;

    if sensors.baro_ok {
        ms5611_cmd(&mut sensors.spi4, &mut sensors.cs_ms5611_imu, CMD_CONVERT_D1_4096);
    }

    let mut raw15 = [0u8; 15];
    let mut mag10 = [0u8; 10];
    let mut test_pwm16 = [1000u16; 16];
    let dshot_rate_khz = output.dshot_rate_khz();

    loop {
        ticker.next().await;

        let tick_start_us = Instant::now().as_micros();
        let dt_us = tick_start_us.saturating_sub(last_tick_us);
        last_tick_us = tick_start_us;

        let jitter_us = dt_us.abs_diff(RT_PERIOD_US) as u32;
        if loop_count > 20 && jitter_us > window_max_jitter_us {
            window_max_jitter_us = jitter_us;
        }
        loop_count = loop_count.wrapping_add(1);

        // 1. 零等待拉取参数热更新（同步标定补偿/滤波器/机型分配器/围栏/RTL）
        if let Some(new_params) = poll_param_update() {
            if (new_params.gyro_lpf_hz - params.gyro_lpf_hz).abs() > 0.1 {
                imu_front = ImuFrontend::new(RT_FREQ_HZ, new_params.gyro_lpf_hz, 20.0);
            }
            if new_params.frame_class != params.frame_class {
                vehicle_class = VehicleClass::from_frame_class(new_params.frame_class);
                allocator = DynamicAllocator::from_frame_class(new_params.frame_class);
                motor_test.set_servo_channels(allocator.bipolar_servo_mask());
            }
            if (new_params.ins_hntch_freq_hz - params.ins_hntch_freq_hz).abs() > 0.5
                || (new_params.ins_hntch_bw_hz - params.ins_hntch_bw_hz).abs() > 0.5
            {
                notch = HarmonicNotchBank::new(
                    RT_FREQ_HZ,
                    new_params.ins_hntch_freq_hz,
                    new_params.ins_hntch_bw_hz,
                    new_params.ins_hntch_att_db,
                );
                notch.set_freq_smoothing(0.15);
            }
            mode_mgr.rtl_altitude_m = new_params.rtl_alt_m;
            mode_mgr.fence.config.enabled = new_params.fence_enable;
            mode_mgr.fence.config.max_radius_m = new_params.fence_radius_m;
            mode_mgr.fence.config.max_alt_m = new_params.fence_alt_max_m;
            cal_data = cal_data_from_params(&new_params);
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
                        gyro_cal.start(500, 0.06);
                        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg(
                            "Gyro cal started: keep vehicle still",
                        ));
                    }
                    CalCommand::AccelStart => {
                        accel_cal.start();
                        accel_capturing_face = None;
                        accel_simple_active = false;
                        let _ = CAL_EVENT_CH.try_send(CalEvent::AccelFacePrompt(AccelFace::Level));
                    }
                    CalCommand::AccelFace(face) => {
                        if !accel_cal.is_active() {
                            accel_cal.start();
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
                        baro_alt_ref_m = None;
                        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg("Baro ground zeroed"));
                    }
                    CalCommand::Cancel => {
                        gyro_cal.cancel();
                        accel_cal.cancel();
                        accel_capturing_face = None;
                        accel_simple_active = false;
                        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg("Calibration cancelled"));
                    }
                }
            }
        }

        // 零等待拉取航点同步命令
        while let Ok(cmd) = MISSION_CMD_CH.try_receive() {
            match cmd {
                MissionSyncCmd::Clear => mode_mgr.mission.clear(),
                MissionSyncCmd::SetItem(item) => {
                    let _ = mode_mgr.mission.set_item(item);
                }
            }
        }

        let now_ts = TimestampUs(tick_start_us);

        // 2. 三冗余 IMU 确定性采集（全部对齐 FRD Pitch180Yaw270）
        if sensors.icm42688_ok {
            spi_read_burst(
                &mut sensors.spi4,
                &mut sensors.cs_icm42688,
                icm42688p::REG_TEMP_DATA1,
                &mut raw15,
            );
            let raw14: &[u8; 14] = raw15[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm42688p::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            if clipped {
                clip_count = clip_count.saturating_add(1);
            }
            voter.push_sample(ImuSample {
                imu_id: 0,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        if sensors.icm20689_1_ok {
            spi_read_burst(
                &mut sensors.spi1,
                &mut sensors.cs_icm20689_1,
                icm20689::REG_ACCEL_XOUT_H,
                &mut raw15,
            );
            let raw14: &[u8; 14] = raw15[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm20689::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            voter.push_sample(ImuSample {
                imu_id: 1,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        if sensors.icm20689_2_ok {
            spi_read_burst(
                &mut sensors.spi6,
                &mut sensors.cs_icm20689_2,
                icm20689::REG_ACCEL_XOUT_H,
                &mut raw15,
            );
            let raw14: &[u8; 14] = raw15[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm20689::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            voter.push_sample(ImuSample {
                imu_id: 2,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        // 3. 三冗余投票 -> 在线标定原始样本采集 -> 应用出厂/标定补偿 -> 错峰 FFT + 动态谐波陷波
        let mut voted = voter.vote(now_ts);
        let uncal_gyro = voted.sample.gyro.raw;
        let uncal_accel = voted.sample.accel.raw;

        // 3a. 陀螺静止零偏标定（使用未补偿原始值，保证反复标定幂等）
        if gyro_cal.is_active() {
            if let GyroCalStatus::Done(bias) = gyro_cal.push_sample(uncal_gyro, uncal_accel) {
                cal_data.gyro_offset_rad_s = bias;
                let _ = CAL_EVENT_CH.try_send(CalEvent::GyroDone(bias));
            }
        }

        // 3b. 6 面加速度计逐面静止采集（集齐 6 面后交 Thread Mode 做 f64 LM 求解，不阻塞 1 kHz 环）
        if let Some(face) = accel_capturing_face {
            if accel_cal.capture_face_sample(face, uncal_accel) {
                accel_capturing_face = None;
                if accel_cal.all_faces_captured() {
                    let mut faces = [[0.0f32; 3]; 6];
                    for idx in 0..6 {
                        if let Some(f) = AccelFace::from_index(idx as u8) {
                            if let Some(avg) = accel_cal.face_average(f) {
                                faces[idx] = avg;
                            }
                        }
                    }
                    accel_cal.cancel();
                    let _ = CAL_EVENT_CH.try_send(CalEvent::AccelSolveFaces(faces));
                } else if let Some(next_face) =
                    (0u8..6).filter_map(AccelFace::from_index).find(|&f| !accel_cal.is_face_captured(f))
                {
                    let _ = CAL_EVENT_CH.try_send(CalEvent::AccelFacePrompt(next_face));
                }
            }
        }

        // 3c. 简易单点水平校准（128 拍静止平均，直接计算三轴偏移）
        if accel_simple_active {
            for i in 0..3 {
                accel_simple_sum[i] += uncal_accel[i] as f64;
            }
            accel_simple_cnt += 1;
            if accel_simple_cnt >= 128 {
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
                accel_simple_active = false;
                let _ = CAL_EVENT_CH.try_send(CalEvent::AccelSimpleDone(res));
            }
        }

        // 3d. 应用前向标定补偿（热路径纯内联乘加）
        let cal_g = cal_data.apply_gyro(uncal_gyro);
        let cal_a = cal_data.apply_accel(uncal_accel);
        voted.sample.gyro = Vec3::<BodyFrd, RadPerSec>::new(cal_g[0], cal_g[1], cal_g[2]);
        voted.sample.accel = Vec3::<BodyFrd, Mps2>::new(cal_a[0], cal_a[1], cal_a[2]);

        // 错峰 500 Hz 64 点 FFT 追踪 + 错峰动态谐波陷波更新
        if loop_count % 2 == 1 {
            if let Some(peak_hz) = fft_tracker.push_sample(cal_g[0]) {
                last_fft_peak_hz = peak_hz;
                if params.harmonic_notch_enable && (peak_hz - notch.center_hz()).abs() > 2.0 {
                    pending_notch_hz = Some(peak_hz);
                }
            }
        } else if loop_count % 4 == 2 {
            if let Some(hz) = pending_notch_hz.take() {
                notch.update_center_freq(hz);
            }
        }
        if params.harmonic_notch_enable {
            let notched = notch.apply(cal_g);
            voted.sample.gyro = Vec3::<BodyFrd, RadPerSec>::new(notched[0], notched[1], notched[2]);
        }

        // 振动能量指标（供 DataFlash VIBE）
        let acc_raw = voted.sample.accel.raw;
        for i in 0..3 {
            accel_lp[i] += 0.02 * (acc_raw[i] - accel_lp[i]);
            let diff = acc_raw[i] - accel_lp[i];
            vibe_var[i] += 0.02 * (diff * diff - vibe_var[i]);
        }

        let filt = imu_front.process(&voted.sample, RT_DT_S);

        // 4. 1 kHz 捷联姿态推演 + 250 Hz 15 态 Joseph ESKF 协方差更新
        for i in 0..3 {
            eskf_acc_gyro[i] += filt.gyro.raw[i];
            eskf_acc_accel[i] += filt.accel.raw[i];
        }
        eskf_acc_cnt += 1;

        if eskf_acc_cnt >= 4 {
            let inv = 0.25f32;
            let avg_filt = rp_bus::ImuFiltered {
                sample_time: now_ts,
                gyro: Vec3::new(
                    eskf_acc_gyro[0] * inv,
                    eskf_acc_gyro[1] * inv,
                    eskf_acc_gyro[2] * inv,
                ),
                accel: Vec3::new(
                    eskf_acc_accel[0] * inv,
                    eskf_acc_accel[1] * inv,
                    eskf_acc_accel[2] * inv,
                ),
                delta_angle_rad: [
                    eskf_acc_gyro[0] * RT_DT_S,
                    eskf_acc_gyro[1] * RT_DT_S,
                    eskf_acc_gyro[2] * RT_DT_S,
                ],
                delta_vel_mps: [
                    eskf_acc_accel[0] * RT_DT_S,
                    eskf_acc_accel[1] * RT_DT_S,
                    eskf_acc_accel[2] * RT_DT_S,
                ],
                delta_dt_s: RT_DT_S * 4.0,
                healthy: filt.healthy,
            };
            eskf_acc_gyro = [0.0; 3];
            eskf_acc_accel = [0.0; 3];
            eskf_acc_cnt = 0;
            cached_state = eskf.update_imu(&avg_filt, RT_DT_S * 4.0);
        } else {
            let omega = filt.gyro - eskf.gyro_bias();
            cached_state.att_b2n = cached_state.att_b2n.integrate_body_rate(omega, RT_DT_S);
            cached_state.gyro_body = omega;
            cached_state.timestamp = now_ts;
        }
        cached_state.attitude_healthy = cached_state.attitude_healthy && (voted.healthy_mask != 0);

        // 5. 50 Hz 非阻塞 MS5611 气压融合
        if sensors.baro_ok {
            match loop_count % 20 {
                10 => {
                    baro_d1_adc = ms5611_read_adc24(&mut sensors.spi4, &mut sensors.cs_ms5611_imu);
                    ms5611_cmd(
                        &mut sensors.spi4,
                        &mut sensors.cs_ms5611_imu,
                        CMD_CONVERT_D2_4096,
                    );
                }
                0 => {
                    let d2_adc = ms5611_read_adc24(&mut sensors.spi4, &mut sensors.cs_ms5611_imu);
                    ms5611_cmd(
                        &mut sensors.spi4,
                        &mut sensors.cs_ms5611_imu,
                        CMD_CONVERT_D1_4096,
                    );
                    if baro_d1_adc > 0 && d2_adc > 0 {
                        let r = sensors.baro_prom.compensate(baro_d1_adc, d2_adc);
                        if r.pressure_pa > 20_000.0 && r.pressure_pa < 130_000.0 {
                            baro_pressure_pa = r.pressure_pa;
                            baro_temp_c = r.temp_c;
                            let raw_alt_m = ms5611::pressure_to_altitude_m(
                                r.pressure_pa,
                                STANDARD_SEA_LEVEL_PA,
                            );
                            let base = *baro_alt_ref_m.get_or_insert(raw_alt_m);
                            let _ = eskf.fuse_baro(raw_alt_m - base, 0.25);
                        }
                    }
                }
                _ => {}
            }
        }

        // 6. 50 Hz 磁罗盘融合（支持板载 SPI1 RM3100 + SPI2 RM3100 / I2C3 / DroneCAN，应用标定补偿）
        if loop_count % 20 == 5 {
            if sensors.rm3100_ok {
                if let Some(cs_rm) = sensors.cs_rm3100.as_mut() {
                    let st = spi_read_u8(&mut sensors.spi1, cs_rm, rm3100::REG_STATUS);
                    if (st & rm3100::STATUS_DRDY_BIT) != 0 {
                        spi_read_burst(&mut sensors.spi1, cs_rm, rm3100::REG_MX2, &mut mag10);
                        let raw9: &[u8; 9] = mag10[1..10].try_into().unwrap();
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
                        RAW_MAG_CAL_SAMPLE.lock(|c| c.set((raw_mg, tick_start_us)));
                        let cal_ut = cal_data.apply_mag_ut(raw_ut);
                        let cal_mg = cal_data.apply_mag_mgauss(raw_mg);
                        mag_mgauss = [cal_mg[0] as i16, cal_mg[1] as i16, cal_mg[2] as i16];
                        mag_any_ok = true;
                        let _ = eskf.fuse_mag(cal_ut, 0.0, 0.04);
                    }
                }
            } else {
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
                    let _ = eskf.fuse_mag(cal_ut, 0.0, 0.06);
                }
            }
        }

        // 7. 异步 UBX / DroneCAN GNSS 位置与速度融合（10 Hz 错峰）
        let gnss = read_gnss_fix();
        if loop_count % 20 == 15
            && gnss.fix.valid_fix
            && gnss.fix.timestamp.as_u64() != last_gnss_ts
        {
            last_gnss_ts = gnss.fix.timestamp.as_u64();
            if let Some(pos_ned) = gnss.local_ned {
                let _ = eskf.fuse_gnss_pos_vel(
                    Vec3::<WorldNed, Meters>::new(pos_ned[0], pos_ned[1], pos_ned[2]),
                    Vec3::<WorldNed, Mps>::new(
                        gnss.fix.vel_ned_mps[0],
                        gnss.fix.vel_ned_mps[1],
                        gnss.fix.vel_ned_mps[2],
                    ),
                    gnss.fix.h_acc_m.max(0.8),
                    gnss.fix.s_acc_mps.max(0.3),
                );
                if !mode_mgr.home.valid {
                    mode_mgr.set_home_from_state(
                        &cached_state,
                        gnss.fix.lat_deg_1e7,
                        gnss.fix.lon_deg_1e7,
                        gnss.fix.alt_msl_mm as f32 * 0.001,
                    );
                }
            }
        }

        // 8. 模式切换请求（来自 MAVLink SET_MODE / Wasm 脚本）
        if let Some(req_mode) = MODE_CMD_SIGNAL.try_take() {
            let _ = mode_mgr.set_mode(req_mode, &cached_state);
        }

        let EulerRpy { roll, pitch, yaw } = cached_state.att_b2n.to_euler();
        let alt_m = eskf.altitude_m();

        // 9. 安全状态机（Type-State 解锁门禁 + 硬件安全开关 + ADC 电池监测 + Failsafe + PID + 11 机型分配）
        let mut ctrl_in = read_control_input();
        let safety_engaged = safety_buzzer::is_safety_engaged();
        if params.batt_monitor != 0 {
            let pwr = power_adc::read_power_readings();
            if pwr.timestamp_us != 0 {
                ctrl_in.battery =
                    pwr.to_battery_status(params.batt_low_volt, params.batt_low_volt + 3.6);
            }
        }

        let fs_action = failsafe.evaluate(
            &cached_state,
            &ctrl_in.battery,
            &ctrl_in.rc,
            &params,
            ctrl_in.emergency_stop,
        );

        let bipolar_mask = allocator.bipolar_servo_mask();
        let (next_stage, act_cmd) = match arm_stage {
            ArmStage::Disarmed(stage) => {
                if ctrl_in.arm_request && !ctrl_in.emergency_stop && !safety_engaged {
                    match stage.try_arm(
                        &cached_state,
                        &ctrl_in.battery,
                        &ctrl_in.rc,
                        &params,
                        ctrl_in.emergency_stop,
                    ) {
                        Ok(armed_stage) => {
                            motor_test.stop();
                            pid.reset();
                            prev_sat = AllocationStatus::default();
                            safety_buzzer::play_tone(TonePattern::Arming);
                            let cmd =
                                armed_stage.build_armed_frame(now_ts, &[0.0; 16], &bipolar_mask);
                            (ArmStage::Armed(armed_stage), cmd)
                        }
                        Err((still_disarmed, _flags)) => {
                            let cmd = still_disarmed.safe_disarmed_frame(now_ts);
                            (ArmStage::Disarmed(still_disarmed), cmd)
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
                    || matches!(fs_action, FailsafeAction::DisarmKill)
                {
                    let disarmed = stage.disarm();
                    pid.reset();
                    prev_sat = AllocationStatus::default();
                    safety_buzzer::play_tone(TonePattern::Disarm);
                    let cmd = disarmed.safe_disarmed_frame(now_ts);
                    (ArmStage::Disarmed(disarmed), cmd)
                } else {
                    let sp = mode_mgr.update(
                        RT_DT_S,
                        vehicle_class,
                        &ctrl_in.rc,
                        &cached_state,
                        &params,
                        fs_action,
                    );
                    let wrench = pid.update(RT_DT_S, &sp, &cached_state, &filt, &params, prev_sat);
                    let mut norm_out = [0.0f32; 16];
                    prev_sat =
                        allocator.allocate(&wrench, &ActuatorFeedback::default(), &mut norm_out);
                    let cmd = stage.build_armed_frame(now_ts, &norm_out, &bipolar_mask);
                    (ArmStage::Armed(stage), cmd)
                }
            }
        };
        arm_stage = next_stage;

        // 9b. `DO_MOTOR_TEST` (MAV_CMD 209) 状态机：仅在 `!armed && !safety_engaged` 下放行
        if let Some(mcmd) = MOTOR_TEST_SIGNAL.try_take() {
            match mcmd {
                MotorTestCmd::Start(req) => {
                    let _ = motor_test.start(req, act_cmd.armed, safety_engaged, tick_start_us);
                }
                MotorTestCmd::Stop => motor_test.stop(),
            }
        }
        let mtest_active = !act_cmd.armed
            && motor_test.update(tick_start_us, act_cmd.armed, safety_engaged, &mut test_pwm16);

        // 10. 硬件 PWM / DShot DMA 输出（未解锁且非电机测试时二次强制 1000/1500 us 或 DShot 0）
        if mtest_active {
            output.apply_motor_test(&test_pwm16).await;
        } else {
            output.apply_normal(&act_cmd).await;
        }
        let applied_pwm = output.last_applied_us();

        let exec_us = Instant::now().as_micros().saturating_sub(tick_start_us) as u32;
        if exec_us > window_max_exec_us {
            window_max_exec_us = exec_us;
        }

        // 11. 100 Hz 发布极短临界区快照供 MAVLink / OSD / Wasm 沙箱 / 控制台读取
        if loop_count % 10 == 0 {
            let vibe_rms = [
                sqrt_approx(vibe_var[0]),
                sqrt_approx(vibe_var[1]),
                sqrt_approx(vibe_var[2]),
            ];
            publish_snapshot(RtSnapshot {
                timestamp_us: tick_start_us,
                roll_rad: roll,
                pitch_rad: pitch,
                yaw_rad: yaw,
                alt_m,
                pos_ned: cached_state.pos_ned.raw,
                vel_ned: cached_state.vel_ned.raw,
                pressure_pa: baro_pressure_pa,
                baro_temp_c,
                gyro_rad_s: cached_state.gyro_body.raw,
                accel_mps2: filt.accel.raw,
                mag_mgauss,
                temp_c: voted.sample.temp_c,
                loop_count,
                active_imu: voted.active_imu,
                imu_healthy_mask: voted.healthy_mask,
                baro_ok: sensors.baro_ok,
                mag_ok: mag_any_ok,
                imu_healthy: cached_state.attitude_healthy,
                armed: act_cmd.armed,
                safety_engaged,
                motor_test_active: mtest_active,
                dshot_rate_khz,
                mode: mode_mgr.mode(),
                vehicle_class,
                fft_peak_hz: last_fft_peak_hz,
                notch_center_hz: notch.center_hz(),
                vibe_mps2: vibe_rms,
                clip_count,
                mission_seq: mode_mgr.mission.current_index() as u16,
                mission_count: mode_mgr.mission.len() as u16,
                gps_fix_type: gnss.fix.fix_type,
                gps_sats: gnss.fix.num_sv,
                gps_lat_e7: gnss.fix.lat_deg_1e7,
                gps_lon_e7: gnss.fix.lon_deg_1e7,
                gps_alt_mm: gnss.fix.alt_msl_mm,
                gps_pdop: gnss.fix.pdop,
                gps_groundspeed_mps: gnss.fix.ground_speed_mps,
                rc_channels_us: ctrl_in.rc_channels_us,
                rc_rssi: ctrl_in.rc.link_quality,
                max_jitter_us: window_max_jitter_us,
                last_exec_us: exec_us,
                max_exec_us: window_max_exec_us,
                pwm_us: applied_pwm,
            });
        }

        // 12. 50 Hz 无阻塞推给低优先级黑匣子任务写 DataFlash .bin
        if loop_count % 20 == 2 {
            let rad2deg = 180.0 / core::f32::consts::PI;
            let mut pwm16 = [1000u16; 16];
            pwm16[..8].copy_from_slice(&applied_pwm);
            let _ = try_push_blackbox(BlackboxSample {
                time_us: tick_start_us,
                roll_deg: roll * rad2deg,
                pitch_deg: pitch * rad2deg,
                yaw_deg: yaw * rad2deg,
                vel_ned: cached_state.vel_ned.raw,
                gyro: filt.gyro.raw,
                accel: filt.accel.raw,
                vibe_mps2: [
                    sqrt_approx(vibe_var[0]),
                    sqrt_approx(vibe_var[1]),
                    sqrt_approx(vibe_var[2]),
                ],
                clip_count,
                alt_m,
                pressure_pa: baro_pressure_pa,
                baro_temp_cdeg: (baro_temp_c * 100.0) as i16,
                mag_mgauss,
                active_imu: voted.active_imu,
                pwm_us: pwm16,
            });
        }

        // 13. 1 Hz 投递结构化诊断记录给低优先级 UART7 任务
        if loop_count % 1000 == 0 {
            let _ = try_push_diag(DiagRecord {
                uptime_s: loop_count / 1000,
                loop_count,
                roll_deg: roll * (180.0 / core::f32::consts::PI),
                pitch_deg: pitch * (180.0 / core::f32::consts::PI),
                yaw_deg: yaw * (180.0 / core::f32::consts::PI),
                alt_m,
                pressure_hpa: baro_pressure_pa * 0.01,
                temp_c: voted.sample.temp_c,
                active_imu: voted.active_imu,
                imu_mask: voted.healthy_mask,
                max_jitter_us: window_max_jitter_us,
                max_exec_us: window_max_exec_us,
                armed: act_cmd.armed,
                usb_connected: USB_CONNECTED_HINT.load(Ordering::Relaxed),
            });
            window_max_jitter_us = 0;
            window_max_exec_us = 0;
        }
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
    let mut line: String<224> = String::new();
    loop {
        let rec = DIAG_CHANNEL.receive().await;
        line.clear();
        let _ = writeln!(
            line,
            "[X7+ {}s] imu={}({:03b}) rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m P={:.1}hPa T={:.1}C jit={}us exec={}us arm={}\r",
            rec.uptime_s,
            rec.active_imu,
            rec.imu_mask,
            rec.roll_deg,
            rec.pitch_deg,
            rec.yaw_deg,
            rec.alt_m,
            rec.pressure_hpa,
            rec.temp_c,
            rec.max_jitter_us,
            rec.max_exec_us,
            rec.armed as u8,
        );
        for chunk in line.as_bytes().chunks(16) {
            let _ = uart.blocking_write(chunk);
            yield_now().await;
        }
    }
}
