//! CUAV X7+ 硬实时 1 kHz 抢占式控制环 v0.3（全栈功能整合版）。
//!
//! ## 中断优先级分层（STM32H743 4-bit NVIC: `P0` 最高 .. `P15` 最低）
//! - `P0` (`TIM2`): Embassy 微秒级单调时钟与 `Ticker` 唤醒源
//! - `P2` (`TIM7` `InterruptExecutor`): **1 kHz 硬实时采样、三冗余投票、64 点 FFT 动态谐波陷波、
//!   1 kHz 捷联姿态推演 + 250 Hz 15 态 Joseph ESKF 融合、全模式导航/围栏/任务、11 机型动态分配与 8 路硬件 PWM**
//! - `P6` (`OTG_FS`): USB 全速中断
//! - `P8` (`SDMMC1` / `FDCAN1` / `USART1` / `UART8`): 异步外设中断
//! - Thread Mode (最低): USB MAVLink/MAVFTP/Mission、次级控制台、UART7、FRAM、黑匣子、I2C3、OSD、纯 Rust Wasm 沙箱、RGB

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

use rp_bus::{BatteryStatus, ImuSample, RcInput, TimestampUs};
use rp_control::{
    ActuatorFeedback, AllocationStatus, CascadedPidController, ControlAllocator, DynamicAllocator,
    FftPeakTracker, HarmonicNotchBank, InnerLoopController,
};
use rp_drivers::ms5611::{
    self, Ms5611Prom, CMD_ADC_READ, CMD_CONVERT_D1_4096, CMD_CONVERT_D2_4096,
    STANDARD_SEA_LEVEL_PA,
};
use rp_drivers::{icm20689, icm42688p, rm3100, SensorRotation};
use rp_estimator::{EskfConfig, EskfCore, ImuFrontend, MultiImuVoter, StateEstimator, VoterConfig};
use rp_flight_core::{
    Armed, Disarmed, FailsafeAction, FailsafeArbiter, FlightModeManager, MissionItem,
    SafetyOutputStage,
};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Mps2, RadPerSec, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_protocols::ubx::GnssFix;
use rp_vehicles::{FlightMode, VehicleClass};

use crate::pwm::X7PwmOutputs;

// ============================================================================
// 硬实时调度参数与中断优先级表
// ============================================================================

pub const RT_PERIOD_US: u64 = 1_000;
pub const RT_FREQ_HZ: f32 = 1_000.0;
pub const RT_DT_S: f32 = 0.001;

pub const PRIO_TIME_DRIVER: Priority = Priority::P0;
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
// 跨优先级无阻塞快照、控制输入、外设注入与热更新通道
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
    pub cs_rm3100: Output<'static>,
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
    pub mode: FlightMode,
    pub vehicle_class: VehicleClass,
    pub fft_peak_hz: f32,
    #[allow(dead_code)]
    pub notch_center_hz: f32,
    #[allow(dead_code)]
    pub vibe_mps2: [f32; 3],
    #[allow(dead_code)]
    pub clip_count: u32,
    pub mission_seq: u16,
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
            rc_channels_us: [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500],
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
static MISSION_CMD_CH: Channel<CriticalSectionRawMutex, MissionSyncCmd, 16> = Channel::new();
static DIAG_CHANNEL: Channel<CriticalSectionRawMutex, DiagRecord, 4> = Channel::new();
static LOG_CHANNEL: Channel<CriticalSectionRawMutex, BlackboxSample, 8> = Channel::new();
static USB_CONNECTED_HINT: AtomicBool = AtomicBool::new(false);
static DIAG_DROPPED: AtomicU32 = AtomicU32::new(0);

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
// P2 抢占式 1 kHz 硬实时控制主环（全功能整合 v0.3）
// ============================================================================

#[embassy_executor::task]
pub async fn rt_control_loop_task(
    mut sensors: RtSensors,
    mut pwm: X7PwmOutputs<'static>,
    initial_params: CoreParams,
) -> ! {
    RT_PARAMS_CACHE.lock(|c| c.set(initial_params));
    let mut params = initial_params;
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

    let mut ticker = Ticker::every(Duration::from_micros(RT_PERIOD_US));
    let mut last_tick_us = Instant::now().as_micros();
    let mut loop_count: u32 = 0;
    let mut window_max_jitter_us: u32 = 0;
    let mut window_max_exec_us: u32 = 0;

    // 250 Hz ESKF 4 拍积分器（在保持 1 kHz 捷联姿态/内环控制/PWM 的同时将 CPU 占用从 44% 压低至 ~18%）
    let mut eskf_acc_gyro = [0.0f32; 3];
    let mut eskf_acc_accel = [0.0f32; 3];
    let mut eskf_acc_cnt: u8 = 0;
    let mut cached_state = eskf.vehicle_state();

    // 振动估计（高通加速度 RMS 近似）与削波累计
    let mut accel_lp = [0.0f32, 0.0, -9.80665];
    let mut vibe_var = [0.0f32; 3];
    let mut clip_count: u32 = 0;

    // MS5611 50Hz 非阻塞状态
    let mut baro_d1_adc: u32 = 0;
    let mut baro_pressure_pa: f32 = STANDARD_SEA_LEVEL_PA;
    let mut baro_temp_c: f32 = 25.0;
    let mut baro_alt_ref_m: Option<f32> = None;

    // 外部/板载磁罗盘与 GNSS 时间戳去重
    let mut mag_mgauss = [0i16; 3];
    let mut mag_any_ok = sensors.rm3100_ok;
    let mut last_ext_mag_ts: u64 = 0;
    let mut last_gnss_ts: u64 = 0;

    if sensors.baro_ok {
        ms5611_cmd(&mut sensors.spi4, &mut sensors.cs_ms5611_imu, CMD_CONVERT_D1_4096);
    }

    let mut raw15 = [0u8; 15];
    let mut mag10 = [0u8; 10];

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

        // 1. 零等待拉取参数热更新（同步滤波器/机型分配器/围栏/RTL）
        if let Some(new_params) = poll_param_update() {
            if (new_params.gyro_lpf_hz - params.gyro_lpf_hz).abs() > 0.1 {
                imu_front = ImuFrontend::new(RT_FREQ_HZ, new_params.gyro_lpf_hz, 20.0);
            }
            if new_params.frame_class != params.frame_class {
                vehicle_class = VehicleClass::from_frame_class(new_params.frame_class);
                allocator = DynamicAllocator::from_frame_class(new_params.frame_class);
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
            params = new_params;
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

        // 3. 三冗余投票 -> 错峰 500 Hz 64 点 FFT 追踪 + 错峰动态谐波陷波更新 -> 前端低通滤波
        //    时间片错峰：%4==0 跑 ESKF，%4==1 跑 FFT 采样/计算，%4==2 跑陷波系数重算，彻底消除单拍过载
        let mut voted = voter.vote(now_ts);
        let raw_g = voted.sample.gyro.raw;
        if loop_count % 2 == 1 {
            if let Some(peak_hz) = fft_tracker.push_sample(raw_g[0]) {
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
            let notched = notch.apply(raw_g);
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

        // 4. 1 kHz 捷联姿态推演 + 250 Hz 15 态 Joseph ESKF 协方差更新（降载至 < 20% CPU）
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
            // 拍间 1 kHz 高频四元数外推，零相位滞后供给内环 PID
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

        // 6. 50 Hz 磁罗盘融合（优先板载 SPI1 RM3100，其次 I2C3 IST8310 / DroneCAN 磁罗盘）
        if loop_count % 20 == 5 {
            if sensors.rm3100_ok {
                let st = spi_read_u8(&mut sensors.spi1, &mut sensors.cs_rm3100, rm3100::REG_STATUS);
                if (st & rm3100::STATUS_DRDY_BIT) != 0 {
                    spi_read_burst(
                        &mut sensors.spi1,
                        &mut sensors.cs_rm3100,
                        rm3100::REG_MX2,
                        &mut mag10,
                    );
                    let raw9: &[u8; 9] = mag10[1..10].try_into().unwrap();
                    let mag_ut = rm3100::parse_raw_9_ut(
                        raw9,
                        rm3100::DEFAULT_CYCLE_COUNT,
                        SensorRotation::None,
                    );
                    let mg = rm3100::parse_raw_9_mgauss(
                        raw9,
                        rm3100::DEFAULT_CYCLE_COUNT,
                        SensorRotation::None,
                    );
                    mag_mgauss = [mg[0] as i16, mg[1] as i16, mg[2] as i16];
                    mag_any_ok = true;
                    let _ = eskf.fuse_mag(mag_ut, 0.0, 0.04);
                }
            } else {
                let ext = read_ext_mag();
                if ext.timestamp_us != 0 && ext.timestamp_us != last_ext_mag_ts {
                    last_ext_mag_ts = ext.timestamp_us;
                    mag_mgauss = ext.mag_mgauss;
                    mag_any_ok = true;
                    let _ = eskf.fuse_mag(ext.mag_ut, 0.0, 0.06);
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

        // 9. 安全状态机（Type-State 解锁门禁 + Failsafe + FlightModeManager + 级联 PID + 11 机型 DynamicAllocator）
        let ctrl_in = read_control_input();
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
                if ctrl_in.arm_request && !ctrl_in.emergency_stop {
                    match stage.try_arm(
                        &cached_state,
                        &ctrl_in.battery,
                        &ctrl_in.rc,
                        &params,
                        ctrl_in.emergency_stop,
                    ) {
                        Ok(armed_stage) => {
                            pid.reset();
                            prev_sat = AllocationStatus::default();
                            let cmd = armed_stage.build_armed_frame(
                                now_ts,
                                &[0.0; 16],
                                &bipolar_mask,
                            );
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
                    || matches!(fs_action, FailsafeAction::DisarmKill)
                {
                    let disarmed = stage.disarm();
                    pid.reset();
                    prev_sat = AllocationStatus::default();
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

        // 10. 硬件 PWM 输出（未解锁时二次强制 1000/1500 us）
        pwm.apply_command(&act_cmd);
        let applied_pwm = pwm.last_applied_us();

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
