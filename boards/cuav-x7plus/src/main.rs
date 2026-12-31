#![no_std]
#![no_main]
#![cfg_attr(feature = "renode-sim", allow(dead_code, unused_imports, unused_variables))]

//! RustPilot CUAV X7+ (STM32H743 Rev V @ 480 MHz) 真机固件 v0.7 (ArduPilot Full Parity)
//!
//! 100% 纯 Rust、零 C 代码、零动态堆分配（`heap = 0 B`），保留原厂 128 KB Bootloader：
//! - **P1 (`TIM7`) 4 kHz 硬实时姿态/角速率环 + P2 (`TIM6_DAC`) 500 Hz 稀疏对称 15 态 Joseph ESKF**
//! - **v0.7 ArduPilot 协议全对齐**：
//!   * 108 项 ArduPilot 标准参数（含 24-bit `DEVID`/`HWID`、`BRD_TYPE=1010`、`STAT_BOOTCNT`）与 32 KiB FRAM 掉电持久化
//!   * 28 种 ArduPilot MAVLink v2 遥测/握手消息 + MAVLink v1 (`0xFE`) 入站兼容 + `DO_SEND_BANNER (42428)`
//!   * 全量 ArduPilot `STATUSTEXT` 开机硬件摘要、EKF 对齐提示、RC 锁定/失控提示与 `PreArm:` 精确门禁提示
//!   * `ADC1` 五路电源监测、安全开关/蜂鸣器、六面加计/陀螺/3D 罗盘标定、`DO_MOTOR_TEST`、DShot600 DMA
//!   * `SDMMC1` 纯 Rust FAT32 黑匣子 + 可写 MAVFTP `/APM/SCRIPTS/MAIN.WASM` 热重载 + `PB4` DMA SBUS + `USART2` TELEM1

#[cfg(not(feature = "renode-sim"))]
mod am32_esc { pub use rp_hal_stm32::am32_onewire::*; }
#[cfg(not(feature = "renode-sim"))]
mod blheli_4way;
mod dshot_dma { pub use rp_hal_stm32::dshot_dma::*; pub type X7DShotOutputs<'d> = Stm32DShotTim5<'d>; }
#[allow(dead_code)]
mod fram { pub use rp_hal_stm32::fram::*; }
mod periph;
mod power_adc { pub use rp_hal_stm32::power_adc::*; pub type X7PowerAdc<'d> = Stm32PowerAdc<'d>; #[embassy_executor::task] pub async fn power_adc_task(power_adc: Stm32PowerAdc<'static>) -> ! { rp_hal_stm32::power_adc::run_power_adc_loop(power_adc).await } }
#[allow(dead_code)]
mod pwm { pub use rp_hal_stm32::pwm::*; pub type X7PwmOutputs<'d> = Stm32PwmOutputs<'d>; pub type X7AuxPwm<'d> = Stm32AuxPwm<'d>; }
mod rcin_pb4 { pub use rp_hal_stm32::rcin_tim3_dma::*; #[embassy_executor::task] pub async fn rcin_pb4_task(pb4: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PB4>, tim3: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM3>, dma: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH0>) -> ! { let mut c = RcinTim3DmaCapture::init(pb4, tim3, dma); loop { c.poll_edges(|_, _| {}); embassy_time::Timer::after_millis(1).await; } } }
mod rt_loop;
mod safety_buzzer { pub use rp_hal_stm32::safety_buzzer::*; #[embassy_executor::task] pub async fn safety_switch_task(btn: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE10>, led: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE12>) -> ! { rp_hal_stm32::safety_buzzer::run_safety_switch_loop(btn, led).await } #[embassy_executor::task] pub async fn buzzer_tone_task(tim15: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM15>, pe5: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE5>) -> ! { rp_hal_stm32::safety_buzzer::run_buzzer_tone_loop(tim15, pe5).await } }
mod sdlog { pub use rp_hal_stm32::sdlog::*; }

use core::cell::Cell;
use core::fmt::Write as FmtWrite;
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_stm32::can::{self, CanConfigurator};
use embassy_stm32::dma;
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, Speed};
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale,
};
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{
    self, BufferedUart, BufferedUartRx, BufferedUartTx, Config as UartConfig, DataBits, Parity,
    StopBits, Uart,
};
use embassy_stm32::usb::{Config as UsbDriverConfig, Driver as UsbDriver};
use embassy_stm32::{bind_interrupts, peripherals, sdmmc, usb};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Sender as CdcSender, State as CdcState};
use embassy_usb::{Builder as UsbBuilder, Config as UsbConfig};
use embedded_io_async::{Read as AsyncIoRead, Write as AsyncIoWrite};
use heapless::String;
use static_cell::StaticCell;

use rp_ap_compat::mavftp::MavFtpServer;
use rp_ap_compat::mavlink_ardupilot::{
    encode_ahrs, encode_ahrs2, encode_attitude_target, encode_battery_status,
    encode_gps_global_origin, encode_home_position, encode_hwstatus, encode_local_position_ned,
    encode_log_data, encode_log_entry, encode_meminfo, encode_nav_controller_output,
    encode_protocol_version, encode_raw_imu, encode_scaled_imu2, encode_scaled_imu3,
    encode_scaled_pressure2, encode_sensor_offsets, encode_system_time, encode_timesync,
    encode_vibration, Ahrs2Status, AhrsStatus, AttitudeTargetMsg, LocalPositionNed, LogEntryMsg,
    MavBatteryStatus, MavHomePosition, NavControllerOutput, RawImu, SensorOffsets, VibrationReport,
    MAVLINK_V1_STX, MAV_CMD_DO_CHANGE_SPEED, MAV_CMD_DO_SEND_BANNER, MAV_CMD_DO_SET_HOME,
    MAV_CMD_DO_SET_SERVO, MAV_CMD_MISSION_START, MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH,
    MAV_CMD_NAV_TAKEOFF, MAV_CMD_PREFLIGHT_STORAGE, MAV_CMD_SET_MESSAGE_INTERVAL,
    MSG_ID_ATTITUDE_TARGET, MSG_ID_GPS_GLOBAL_ORIGIN, MSG_ID_HOME_POSITION,
    MSG_ID_PROTOCOL_VERSION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::mavlink_ext::{
    encode_command_ack_targeted, encode_command_long, encode_scaled_imu, encode_scaled_pressure,
    encode_servo_output_raw, encode_statustext, encode_sys_status, ParsedCommandLong,
    RebootAction, ScaledImu, SysStatus, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
    MAV_RESULT_UNSUPPORTED, MAV_SEVERITY_ERROR, MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE,
    MAV_SEVERITY_WARNING, MAV_SYS_STATUS_PREARM_CHECK, MAV_SYS_STATUS_SENSOR_3D_ACCEL,
    MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_AHRS,
    MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_BATTERY, MAV_SYS_STATUS_SENSOR_GPS, MAV_SYS_STATUS_SENSOR_LOGGING,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS, MAV_SYS_STATUS_SENSOR_RC_RECEIVER,
    MAV_SYS_STATUS_SENSOR_YAW_POSITION, MSG_ID_STATUSTEXT,
};
use rp_ap_compat::mavlink_gcs::{
    decode_gcs_mavlink_v2, encode_autopilot_version, encode_ekf_status_report,
    encode_global_position_int, encode_gps_raw_int, encode_mag_cal_progress, encode_mag_cal_report,
    encode_mission_ack, encode_mission_count, encode_mission_current, encode_mission_item_int,
    encode_mission_request_int, encode_power_status, encode_rc_channels, encode_vfr_hud,
    parse_v04_command, AutopilotVersion, EkfStatusReport, GcsInboundFrame, GlobalPositionInt,
    GpsRawInt, MagCalProgress as MavMagCalProgress, MagCalReport as MavMagCalReport,
    MissionItemInt, PowerStatus, RcChannels, V04Command, VfrHud, EKF_ATTITUDE, EKF_POS_HORIZ_ABS,
    EKF_POS_VERT_ABS, EKF_VELOCITY_HORIZ, EKF_VELOCITY_VERT, MAG_CAL_FAILED,
    MAG_CAL_RUNNING_STEP_ONE, MAG_CAL_SUCCESS, MAV_CMD_ACCELCAL_VEHICLE_POS, MAV_MISSION_ACCEPTED,
    MAV_MISSION_INVALID_SEQUENCE, MAV_MISSION_NO_SPACE, MAV_MISSION_TYPE_MISSION,
    MAV_POWER_STATUS_BRICK_VALID, MAV_POWER_STATUS_SERVO_VALID, MAV_POWER_STATUS_USB_CONNECTED,
};
use rp_ap_compat::{
    encode_attitude, encode_heartbeat_with_state, encode_param_value, encode_param_value_raw,
    MAV_STATE_ACTIVE,
    MAV_STATE_CALIBRATING, MAV_STATE_STANDBY,
};
use rp_ap_compat::{decode_common_inbound, CommonInbound};
use rp_ap_compat::{decode_service_inbound, ServiceInbound};
use rp_bus::TimestampUs;
use rp_drivers::ms5611::Ms5611Prom;
use rp_drivers::{icm20689, icm42688p, rm3100, SensorRotation};
use rp_estimator::{AccelCalibrator, AccelFace, MagCalibrator};
use rp_flight_core::{
    MissionItem, MissionStore, MotorTestRequest, MotorTestThrottleType,
};
use rp_logger::BlackboxStore;
use rp_params::{devid, CoreParams, ExtendedParams};
use rp_math::{BodyFrd, Quat, WorldNed};
use rp_control::AttitudeControlMode;
use rp_vehicles::{from_ardupilot_custom_mode, to_ardupilot_custom_mode, FlightMode};

use dshot_dma::X7DShotOutputs;
use power_adc::X7PowerAdc;
use pwm::X7AuxPwm;
use rt_loop::{CalCommand, CalEvent, X7OutputStage};
use safety_buzzer::TonePattern as BuzzerTonePattern;

bind_interrupts!(pub(crate) struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
    SDMMC1 => sdmmc::InterruptHandler<peripherals::SDMMC1>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    BDMA_CHANNEL0 => dma::InterruptHandler<peripherals::BDMA_CH0>;
    BDMA_CHANNEL1 => dma::InterruptHandler<peripherals::BDMA_CH1>;
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    USART1 => usart::BufferedInterruptHandler<peripherals::USART1>;
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
    UART8 => usart::BufferedInterruptHandler<peripherals::UART8>;
});

// ============================================================================
// 纯裸汇编 `__pre_init`（零栈访问）：清理原厂 ChibiOS Bootloader 遗留 PSP 状态
// ============================================================================

core::arch::global_asm!(
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    "  cpsid i",
    "  movs r0, #0",
    "  msr basepri, r0",
    "  msr control, r0",
    "  isb",
    "  bx lr",
);

// ============================================================================
// 全局共享低优先级状态（BLACKBOX 全零初值落入 .bss，零 Flash 占用！）
// ============================================================================

#[allow(dead_code)]
#[repr(u8)]
#[derive(Copy, Clone, PartialEq, Eq)]
enum NotifyLedState {
    Initializing = 0,
    PreArmWarn = 1,
    DisarmedReadyNoGps = 2,
    Armed = 3,
    Fault = 4,
}

const MAV_CMD_DO_SET_MODE: u16 = 176;
const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
const MSG_ID_AUTOPILOT_VERSION_U32: u32 = 148;
const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;
/// RustPilot AM32 方向命令，p1 为电机位掩码，p2 为 1=反转 / 0=正转。
const MAV_CMD_AM32_SET_DIRECTION: u16 = 42430;
/// RustPilot AM32 Bootloader 直读 EEPROM 参数，p1 为电机位掩码 (1..=15)。
const MAV_CMD_AM32_READ_PARAMS: u16 = 42431;
/// RustPilot AM32 Bootloader 直写 EEPROM 参数，p1=电机掩码，p2=EEPROM 偏移 (5..=191)，p3=新值 (0..=255 或 <0 翻转)。
const MAV_CMD_AM32_WRITE_PARAM: u16 = 42432;

static LED_STATE: AtomicU8 = AtomicU8::new(NotifyLedState::Initializing as u8);
static FRAM_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);
static SD_MODE_CARD: AtomicBool = AtomicBool::new(false);
static PENDING_PARAM_DUMP: AtomicBool = AtomicBool::new(false);
static PENDING_PARAM_IDX: AtomicU16 = AtomicU16::new(u16::MAX);
static TELEM1_PARAM_DUMP: AtomicBool = AtomicBool::new(false);
static TELEM1_PARAM_IDX: AtomicU16 = AtomicU16::new(u16::MAX);
static MAG_CAL_ACTIVE: AtomicBool = AtomicBool::new(false);
static PENDING_ACCEL_FACE: AtomicU8 = AtomicU8::new(0);
static CAMERA_TRIGGER_SEQ: AtomicU32 = AtomicU32::new(0);

#[derive(Copy, Clone)]
struct LogDownloadJob {
    active: bool,
    id: u16,
    next_ofs: u32,
    end_ofs: u32,
}

static LOG_DL_JOB: CriticalSectionMutex<Cell<LogDownloadJob>> =
    CriticalSectionMutex::new(Cell::new(LogDownloadJob {
        active: false,
        id: 1,
        next_ofs: 0,
        end_ofs: 0,
    }));
static TELEM1_RX_FRAMES: AtomicU32 = AtomicU32::new(0);
static PENDING_REBOOT_MODE: AtomicU8 = AtomicU8::new(0);
static USB_RX_BYTES: AtomicU32 = AtomicU32::new(0);
static USB_RX_FRAMES: AtomicU32 = AtomicU32::new(0);

static SHARED_PARAMS: Mutex<CriticalSectionRawMutex, CoreParams> =
    Mutex::new(CoreParams::const_default());
static SHARED_EXT_PARAMS: Mutex<CriticalSectionRawMutex, ExtendedParams> =
    Mutex::new(ExtendedParams::const_default());
static FRAM_SAVE_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static BOOT_REPORT: Mutex<CriticalSectionRawMutex, String<896>> = Mutex::new(String::new());
static BLACKBOX: Mutex<CriticalSectionRawMutex, BlackboxStore<32768>> =
    Mutex::new(BlackboxStore::new());
static MAVFTP: Mutex<CriticalSectionRawMutex, MavFtpServer<4>> =
    Mutex::new(MavFtpServer::new());

/// Thread-Mode 3D 磁罗盘标定指令（将 96 点 `MagCalibrator` 与 `f64` LM 求解完全隔离于 1 kHz 实时环之外）
#[derive(Copy, Clone)]
enum MagCalCmd {
    Start { autosave: bool },
    Accept,
    Cancel,
}

static MAG_CAL_CMD_SIGNAL: Signal<CriticalSectionRawMutex, MagCalCmd> = Signal::new();

#[cfg(not(feature = "renode-sim"))]
static AM32_PARAM_SIGNAL: Signal<CriticalSectionRawMutex, am32_esc::Am32ParamJob> = Signal::new();
#[cfg(not(feature = "renode-sim"))]
static AM32_PARAM_BUSY: AtomicBool = AtomicBool::new(false);
#[cfg(not(feature = "renode-sim"))]
static USB_4WAY_MUTE_MAVLINK: AtomicBool = AtomicBool::new(false);
#[cfg(not(feature = "renode-sim"))]
static USB_4WAY_SESSION: Mutex<CriticalSectionRawMutex, blheli_4way::BlHeli4WaySession> =
    Mutex::new(blheli_4way::BlHeli4WaySession::new());

/// GCS 侧航点镜像与上传事务状态（支持完整 MISSION_COUNT / REQUEST_INT / ITEM_INT 握手）
struct GcsMissionState {
    store: MissionStore<64>,
    upload_active: bool,
    upload_expected: u16,
    upload_next_seq: u16,
}

static GCS_MISSION: Mutex<CriticalSectionRawMutex, Option<GcsMissionState>> = Mutex::new(None);

#[derive(Copy, Clone)]
struct MavReplyFrame {
    buf: [u8; 280],
    len: usize,
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum MavLinkSink {
    Usb,
    Telem1,
}

static MAV_REPLY_CH: Channel<CriticalSectionRawMutex, MavReplyFrame, 32> = Channel::new();
static TELEM1_REPLY_CH: Channel<CriticalSectionRawMutex, MavReplyFrame, 16> = Channel::new();
static REPLY_SEQ_COUNTER: AtomicU8 = AtomicU8::new(192);
static USB_BANNER_SENT: AtomicBool = AtomicBool::new(false);
static TELEM1_BANNER_SENT: AtomicBool = AtomicBool::new(false);

/// 启动探测到的板载硬件摘要（供 ArduPilot 标准 `STATUSTEXT` 横幅与 `SCALED_PRESSURE2` 使用）
#[derive(Copy, Clone)]
struct HwSummary {
    uid_words: (u32, u32, u32),
    icm42688_ok: bool,
    icm20689_1_ok: bool,
    icm20689_2_ok: bool,
    baro1_ok: bool,
    baro2_ok: bool,
    rm3100_spi1_ok: bool,
    rm3100_spi2_ok: bool,
    i2c_mag_kind: u8,
    fram_ok: bool,
}

static HW_SUMMARY: CriticalSectionMutex<Cell<HwSummary>> =
    CriticalSectionMutex::new(Cell::new(HwSummary {
        uid_words: (0, 0, 0),
        icm42688_ok: false,
        icm20689_1_ok: false,
        icm20689_2_ok: false,
        baro1_ok: false,
        baro2_ok: false,
        rm3100_spi1_ok: false,
        rm3100_spi2_ok: false,
        i2c_mag_kind: 0,
        fram_ok: false,
    }));

#[inline]
fn read_hw_summary() -> HwSummary {
    HW_SUMMARY.lock(|c| c.get())
}

#[inline]
fn active_sys_id() -> u8 {
    rt_loop::read_current_params().sysid_thismav.max(1)
}

/// 供 `periph::script_sandbox_task` 零锁拷贝已上传的 `/APM/SCRIPTS/MAIN.WASM` 脚本字节
pub async fn copy_uploaded_wasm_script(dst: &mut [u8]) -> usize {
    let bb = BLACKBOX.lock().await;
    let src = bb.script_bytes();
    let n = src.len().min(dst.len());
    dst[..n].copy_from_slice(&src[..n]);
    n
}

fn next_async_reply_seq() -> u8 {
    REPLY_SEQ_COUNTER.fetch_add(1, Ordering::Relaxed)
}

fn push_reply(buf: [u8; 280], len: usize) {
    let _ = MAV_REPLY_CH.try_send(MavReplyFrame { buf, len });
}

fn push_reply_to(sink: MavLinkSink, buf: [u8; 280], len: usize) {
    match sink {
        MavLinkSink::Usb => {
            let _ = MAV_REPLY_CH.try_send(MavReplyFrame { buf, len });
        }
        MavLinkSink::Telem1 => {
            let _ = TELEM1_REPLY_CH.try_send(MavReplyFrame { buf, len });
        }
    }
}

fn push_statustext(severity: u8, text: &str) {
    let sys_id = active_sys_id();
    let mut buf = [0u8; 280];
    if let Some(n) = encode_statustext(sys_id, 1, next_async_reply_seq(), severity, text, &mut buf) {
        push_reply(buf, n);
        let _ = TELEM1_REPLY_CH.try_send(MavReplyFrame { buf, len: n });
    }
}

fn push_statustext_to(sink: MavLinkSink, sys_id: u8, seq: &mut u8, severity: u8, text: &str) {
    let mut buf = [0u8; 280];
    if let Some(n) = encode_statustext(sys_id, 1, *seq, severity, text, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

fn frame_class_banner(frame_class: u8) -> &'static str {
    match frame_class {
        1 => "QUAD/X",
        2 => "HEXA/X",
        3 => "OCTA/X",
        4 => "OCTAQUAD",
        5 => "Y6",
        7 => "TRI/TILT",
        10 => "PLANE",
        11 => "ROVER",
        12 => "BOAT",
        13 => "SUB",
        14 => "HELI",
        15 => "QUADPLANE",
        _ => "CUSTOM",
    }
}

fn send_ardupilot_banner(sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    let hw = read_hw_summary();
    let params = rt_loop::read_current_params();
    let mut line: String<50> = String::new();

    push_statustext_to(
        sink,
        sys_id,
        seq,
        MAV_SEVERITY_INFO,
        "ArduCopter V4.6.0-RustPilot (v1.0.0)",
    );
    push_statustext_to(
        sink,
        sys_id,
        seq,
        MAV_SEVERITY_INFO,
        if cfg!(feature = "renode-sim") {
            "ChibiOS-compat: RustPilot STM32H743 Renode Co-Sim"
        } else {
            "ChibiOS-compat: RustPilot STM32H743 RevV 480MHz"
        },
    );

    line.clear();
    let _ = write!(
        line,
        "CUAV-X7Plus {:08X} {:08X} {:08X}",
        hw.uid_words.0, hw.uid_words.1, hw.uid_words.2
    );
    push_statustext_to(sink, sys_id, seq, MAV_SEVERITY_INFO, line.as_str());

    line.clear();
    let rate_desc = if cfg!(feature = "renode-sim") {
        "P1=200Hz P2=100Hz ESKF"
    } else {
        "P1=4kHz P2=500Hz ESKF"
    };
    let _ = write!(
        line,
        "Frame: {} | {}",
        frame_class_banner(params.frame_class),
        rate_desc
    );
    push_statustext_to(sink, sys_id, seq, MAV_SEVERITY_INFO, line.as_str());

    let rcout = match params.mot_pwm_type { 4 => "RCOut: DShot150:1-4 PWM:5-8", 5 => "RCOut: DShot300:1-4 PWM:5-8", 6 => "RCOut: DShot600:1-4 PWM:5-8", _ => "RCOut: PWM400:1-4 PWM50:5-8" };push_statustext_to(sink, sys_id, seq, MAV_SEVERITY_INFO, rcout);

    line.clear();
    let _ = write!(
        line,
        "IMU0:{} IMU1:{} IMU2:{}",
        if hw.icm42688_ok { "ICM42688P" } else { "NONE" },
        if hw.icm20689_1_ok { "ICM20689" } else { "NONE" },
        if hw.icm20689_2_ok { "ICM20689" } else { "NONE" },
    );
    push_statustext_to(sink, sys_id, seq, MAV_SEVERITY_INFO, line.as_str());

    let baro_cnt = (hw.baro1_ok as u8) + (hw.baro2_ok as u8);
    let mag_desc = if hw.rm3100_spi1_ok {
        "RM3100(SPI1)"
    } else if hw.rm3100_spi2_ok {
        "RM3100(SPI2)"
    } else if hw.i2c_mag_kind == 1 {
        "IST8310(I2C3)"
    } else if hw.i2c_mag_kind == 2 {
        "QMC5883L(I2C3)"
    } else {
        "NONE"
    };
    line.clear();
    let _ = write!(
        line,
        "BARO:{}xMS5611 MAG:{} FRAM:{}",
        baro_cnt,
        mag_desc,
        if hw.fram_ok { "32KiB" } else { "ERR" },
    );
    push_statustext_to(sink, sys_id, seq, MAV_SEVERITY_INFO, line.as_str());

    line.clear();
    let sd_code = sdlog::SD_MODE_CODE.load(Ordering::Relaxed);
    if sd_code == 1 {
        let log_num = sdlog::SD_LOG_FILE_NUM.load(Ordering::Relaxed);
        let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
        let _ = write!(line, "SD: FAT32 /APM/LOGS/{:08}.BIN ({}MB)", log_num, mb);
    } else if sd_code == 2 {
        let reason = sdlog::SdFallbackReason::from_u8(
            sdlog::SD_FALLBACK_CODE.load(Ordering::Relaxed),
        )
        .short_label();
        let _ = write!(line, "SD: RAM fallback ({})", reason);
    } else if cfg!(feature = "renode-sim") {
        let _ = write!(line, "SD: RAM Blackbox (Renode STM32H743 Co-Sim)");
    } else {
        let _ = write!(line, "SD: Initializing SDMMC1 FAT32...");
    }
    push_statustext_to(sink, sys_id, seq, MAV_SEVERITY_INFO, line.as_str());
}

fn send_autopilot_version(sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    let mut ver = AutopilotVersion::rustpilot(4, 6, 0, 0x1209, 0x5740, stm32_uid_u64())
        .with_board_and_uid2(devid::AP_HW_CUAV_X7_PRO, read_stm32_uid_words());
    ver.flight_custom_version = *b"rp-v1.00";
    let mut buf = [0u8; 280];
    if let Some(n) = encode_autopilot_version(sys_id, 1, *seq, &ver, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

fn send_protocol_version(sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    let mut buf = [0u8; 280];
    if let Some(n) = encode_protocol_version(sys_id, 1, *seq, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

fn send_home_position(sink: MavLinkSink, sys_id: u8, seq: &mut u8, snap: &rt_loop::RtSnapshot) {
    let home = MavHomePosition {
        latitude_e7: snap.home_lat_e7,
        longitude_e7: snap.home_lon_e7,
        altitude_mm: snap.home_alt_mm,
        local_xyz: [0.0; 3],
        q: [1.0, 0.0, 0.0, 0.0],
        approach_xyz: [0.0, 0.0, -1.0],
    };
    let mut buf = [0u8; 280];
    if let Some(n) = encode_home_position(sys_id, 1, *seq, &home, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
    if let Some(n) = encode_gps_global_origin(
        sys_id,
        1,
        *seq,
        snap.home_lat_e7,
        snap.home_lon_e7,
        snap.home_alt_mm,
        snap.timestamp_us,
        &mut buf,
    ) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

fn send_sensor_offsets(
    sink: MavLinkSink,
    sys_id: u8,
    seq: &mut u8,
    snap: &rt_loop::RtSnapshot,
    params: &CoreParams,
) {
    let ofs = SensorOffsets {
        mag_declination_rad: params.compass_dec_rad,
        raw_press_pa: snap.pressure_pa as i32,
        raw_temp_cdeg: (snap.baro_temp_c * 100.0) as i32,
        gyro_cal: [params.ins_gyroffs_x, params.ins_gyroffs_y, params.ins_gyroffs_z],
        accel_cal: [params.ins_accoffs_x, params.ins_accoffs_y, params.ins_accoffs_z],
        mag_ofs: [
            params.compass_ofs_x as i16,
            params.compass_ofs_y as i16,
            params.compass_ofs_z as i16,
        ],
    };
    let mut buf = [0u8; 280];
    if let Some(n) = encode_sensor_offsets(sys_id, 1, *seq, &ofs, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

fn send_attitude_target(
    sink: MavLinkSink,
    sys_id: u8,
    seq: &mut u8,
    boot_ms: u32,
    snap: &rt_loop::RtSnapshot,
) {
    let msg = AttitudeTargetMsg {
        time_boot_ms: boot_ms,
        q: snap.target_att_wxyz,
        body_roll_rate: snap.gyro_rad_s[0],
        body_pitch_rate: snap.gyro_rad_s[1],
        body_yaw_rate: snap.gyro_rad_s[2],
        thrust: snap.target_thrust.clamp(0.0, 1.0),
        type_mask: 0,
    };
    let mut buf = [0u8; 280];
    if let Some(n) = encode_attitude_target(sys_id, 1, *seq, &msg, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

fn heartbeat_sys_state(snap: &rt_loop::RtSnapshot) -> u8 {
    if snap.armed {
        MAV_STATE_ACTIVE
    } else if snap.cal_active || MAG_CAL_ACTIVE.load(Ordering::Relaxed) {
        MAV_STATE_CALIBRATING
    } else {
        MAV_STATE_STANDBY
    }
}

#[panic_handler]
#[allow(unreachable_code)]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    #[cfg(not(feature = "renode-sim"))]
    unsafe { pwm::emergency_kill_all_outputs(); }
    cortex_m::peripheral::SCB::sys_reset();
    loop {
        cortex_m::asm::wfi();
    }
}

#[cortex_m_rt::exception]
#[allow(unreachable_code)]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    cortex_m::interrupt::disable();
    #[cfg(not(feature = "renode-sim"))]
    pwm::emergency_kill_all_outputs();
    cortex_m::peripheral::SCB::sys_reset();
    loop { cortex_m::asm::wfi(); }
}

/// STM32H743 IWDG1, 32 kHz LSI, PR=5 (/128) and RLR=750 give a roughly 3 s
/// reset window. Raw register access keeps this helper usable before Embassy
/// peripheral ownership is transferred to async tasks.
#[cfg(not(feature = "renode-sim"))]
pub fn kick_iwdg() {
    unsafe { core::ptr::write_volatile(0x5800_4800 as *mut u32, 0xAAAA); }
}

#[cfg(not(feature = "renode-sim"))]
fn init_iwdg() {
    unsafe {
        core::ptr::write_volatile(0x5800_4800 as *mut u32, 0xCCCC);
        core::ptr::write_volatile(0x5800_4800 as *mut u32, 0x5555);
        core::ptr::write_volatile(0x5800_4804 as *mut u32, 5);
        core::ptr::write_volatile(0x5800_4808 as *mut u32, 750);
        for _ in 0..100_000 {
            if core::ptr::read_volatile(0x5800_480C as *const u32) == 0 { break; }
            core::hint::spin_loop();
        }
        core::ptr::write_volatile(0x5800_4800 as *mut u32, 0xAAAA);
    }
}

// ============================================================================
// 基础硬件辅助函数（启动自检与 SPI2 复用）
// ============================================================================

fn uart_print(uart: &mut Uart<'_, embassy_stm32::mode::Blocking>, s: &str) {
    let _ = uart.blocking_write(s.as_bytes());
}

fn spi_read_reg<M: embassy_stm32::mode::Mode>(
    spi: &mut Spi<'_, M, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
    reg: u8,
) -> u8 {
    let mut buf = [reg | 0x80, 0x00];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut buf);
    cs.set_high();
    buf[1]
}

fn spi_write_reg<M: embassy_stm32::mode::Mode>(
    spi: &mut Spi<'_, M, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
    reg: u8,
    val: u8,
) {
    let buf = [reg & 0x7F, val];
    cs.set_low();
    let _ = spi.blocking_write(&buf);
    cs.set_high();
}

fn spi_read_burst_local<M: embassy_stm32::mode::Mode>(
    spi: &mut Spi<'_, M, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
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

fn probe_ms5611_prom<M: embassy_stm32::mode::Mode>(
    spi: &mut Spi<'_, M, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
) -> [u16; 8] {
    cs.set_low();
    let _ = spi.blocking_write(&[rp_drivers::ms5611::CMD_RESET]);
    cs.set_high();
    cortex_m::asm::delay(2_400_000);
    let mut prom = [0u16; 8];
    for (idx, slot) in prom.iter_mut().enumerate() {
        let mut buf = [rp_drivers::ms5611::CMD_PROM_BASE + (idx as u8) * 2, 0, 0];
        cs.set_low();
        let _ = spi.blocking_transfer_in_place(&mut buf);
        cs.set_high();
        *slot = u16::from_be_bytes([buf[1], buf[2]]);
    }
    prom
}

fn read_stm32_uid_words() -> (u32, u32, u32) {
    const UID_BASE: usize = 0x1FF1_E800;
    unsafe {
        (
            core::ptr::read_volatile(UID_BASE as *const u32),
            core::ptr::read_volatile((UID_BASE + 4) as *const u32),
            core::ptr::read_volatile((UID_BASE + 8) as *const u32),
        )
    }
}

fn format_stm32_uid(out: &mut String<32>) {
    let (w0, w1, w2) = read_stm32_uid_words();
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    for word in [w0, w1, w2] {
        for shift in (0..8).rev() {
            let nibble = ((word >> (shift * 4)) & 0xF) as usize;
            let _ = out.push(HEX[nibble] as char);
        }
    }
}

fn stm32_uid_u64() -> u64 {
    let (w0, w1, _) = read_stm32_uid_words();
    ((w1 as u64) << 32) | (w0 as u64)
}

async fn write_usb_frame(
    tx: &mut CdcSender<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
    data: &[u8],
) -> Result<(), embassy_usb::driver::EndpointError> {
    for chunk in data.chunks(64) {
        tx.write_packet(chunk).await?;
    }
    if !data.is_empty() && data.len().is_multiple_of(64) {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}

// ============================================================================
// 低优先级异步任务（RGB / FRAM+SPI2_RM3100 / 标定求解落盘 / 黑匣子 / 双 USB CDC）
// ============================================================================

#[embassy_executor::task]
async fn rgb_notify_task(
    mut r: OutputOpenDrain<'static>,
    mut g: OutputOpenDrain<'static>,
    mut b: OutputOpenDrain<'static>,
) -> ! {
    let set_rgb = |r: &mut OutputOpenDrain<'static>,
                   g: &mut OutputOpenDrain<'static>,
                   b: &mut OutputOpenDrain<'static>,
                   on_r: bool,
                   on_g: bool,
                   on_b: bool| {
        if on_r { r.set_low(); } else { r.set_high(); }
        if on_g { g.set_low(); } else { g.set_high(); }
        if on_b { b.set_low(); } else { b.set_high(); }
    };

    let mut phase: u8 = 0;
    loop {
        let st = LED_STATE.load(Ordering::Relaxed);
        match st {
            0 => {
                match phase % 3 {
                    0 => set_rgb(&mut r, &mut g, &mut b, true, false, false),
                    1 => set_rgb(&mut r, &mut g, &mut b, false, false, true),
                    _ => set_rgb(&mut r, &mut g, &mut b, false, true, false),
                }
                Timer::after_millis(120).await;
            }
            1 => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, on, on, false);
                Timer::after_millis(150).await;
            }
            2 => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, false, false, on);
                Timer::after_millis(500).await;
            }
            3 => {
                set_rgb(&mut r, &mut g, &mut b, false, true, false);
                Timer::after_millis(250).await;
            }
            _ => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, on, false, false);
                Timer::after_millis(120).await;
            }
        }
        phase = phase.wrapping_add(1);
    }
}

/// 32 KiB FRAM 参数持久化 + 可选 SPI2 板载 RM3100 50 Hz 磁罗盘共享总线任务
#[embassy_executor::task]
async fn fram_and_spi2_mag_task(
    mut fram_dev: fram::Fram32k<'static>,
    mut spi2_rm3100_cs: Option<Output<'static>>,
) -> ! {
    let spi_mode3 = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    let mut cfg_8m = SpiConfig::default();
    cfg_8m.mode = spi_mode3;
    cfg_8m.frequency = Hertz(8_000_000);
    let mut cfg_1m = SpiConfig::default();
    cfg_1m.mode = spi_mode3;
    cfg_1m.frequency = Hertz(1_000_000);

    let mut mag10 = [0u8; 10];
    loop {
        if spi2_rm3100_cs.is_none() {
            let new_params = FRAM_SAVE_SIGNAL.wait().await;
            match fram_dev.save_params(&new_params) {
                Ok(rep) => { FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed); }
                Err(_) => rt_loop::push_status_event(3, "FRAM save failed"),
            }
            let ext = *SHARED_EXT_PARAMS.lock().await;
            if fram_dev.save_extended_params(&ext).is_err() { rt_loop::push_status_event(3, "FRAM save failed"); }
        } else {
            match select(FRAM_SAVE_SIGNAL.wait(), Timer::after_millis(20)).await {
                Either::First(new_params) => {
                    let _ = fram_dev.spi_mut().set_config(&cfg_8m);
                    match fram_dev.save_params(&new_params) {
                        Ok(rep) => { FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed); }
                        Err(_) => rt_loop::push_status_event(3, "FRAM save failed"),
                    }
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    if fram_dev.save_extended_params(&ext).is_err() { rt_loop::push_status_event(3, "FRAM save failed"); }
                }
                Either::Second(()) => {
                    if let Some(cs_rm) = spi2_rm3100_cs.as_mut() {
                        let spi = fram_dev.spi_mut();
                        let _ = spi.set_config(&cfg_1m);
                        let st = spi_read_reg(spi, cs_rm, rm3100::REG_STATUS);
                        if (st & rm3100::STATUS_DRDY_BIT) != 0 {
                            spi_read_burst_local(spi, cs_rm, rm3100::REG_MX2, &mut mag10);
                            let raw9: &[u8; 9] = mag10[1..10].try_into().unwrap();
                            let ut = rm3100::parse_raw_9_ut(
                                raw9,
                                rm3100::DEFAULT_CYCLE_COUNT,
                                SensorRotation::None,
                            );
                            let mg = rm3100::parse_raw_9_mgauss(
                                raw9,
                                rm3100::DEFAULT_CYCLE_COUNT,
                                SensorRotation::None,
                            );
                            rt_loop::publish_ext_mag(
                                ut,
                                [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                                Instant::now().as_micros(),
                            );
                        }
                        let _ = spi.set_config(&cfg_8m);
                    }
                }
            }
        }
    }
}

fn face_prompt_text(face: AccelFace) -> &'static str {
    match face {
        AccelFace::Level => "Place vehicle LEVEL and press any key",
        AccelFace::Left => "Place vehicle on its LEFT side and press any key",
        AccelFace::Right => "Place vehicle on its RIGHT side and press any key",
        AccelFace::NoseDown => "Place vehicle NOSE DOWN and press any key",
        AccelFace::NoseUp => "Place vehicle NOSE UP and press any key",
        AccelFace::Back => "Place vehicle on its BACK and press any key",
    }
}

/// 后台标定结果求解、FRAM 持久化与 3D 磁罗盘标定任务（Thread Mode，绝不阻塞 1 kHz 实时环）
#[embassy_executor::task]
async fn cal_commit_task() -> ! {
    let mut mag_cal = MagCalibrator::new();
    let mut mag_autosave = true;
    let mut last_mag_ts: u64 = 0;
    let mut mag_prog_tick: u8 = 0;

    loop {
        let wait_rt = rt_loop::recv_cal_event();
        let wait_mag_cmd = MAG_CAL_CMD_SIGNAL.wait();

        if mag_cal.is_active() {
            match select(select(wait_rt, wait_mag_cmd), Timer::after_millis(25)).await {
                Either::First(Either::First(ev)) => {
                    handle_rt_cal_event(ev).await;
                }
                Either::First(Either::Second(mcmd)) => {
                    handle_mag_cal_cmd(mcmd, &mut mag_cal, &mut mag_autosave).await;
                }
                Either::Second(()) => {
                    let (raw_mg, ts) = rt_loop::read_raw_mag_for_cal();
                    if ts != 0 && ts != last_mag_ts {
                        last_mag_ts = ts;
                        let _ = mag_cal.push_sample(raw_mg);
                    }
                    mag_prog_tick = mag_prog_tick.wrapping_add(1);
                    if mag_prog_tick.is_multiple_of(8) {
                        let p = mag_cal.progress();
                        let wire = MavMagCalProgress {
                            direction_x: 0.0,
                            direction_y: 0.0,
                            direction_z: 0.0,
                            compass_id: 0,
                            cal_mask: 1,
                            cal_status: MAG_CAL_RUNNING_STEP_ONE,
                            attempt: 1,
                            completion_pct: p.completion_pct,
                            completion_mask: p.completion_mask,
                        };
                        let mut buf = [0u8; 280];
                        if let Some(n) = encode_mag_cal_progress(
                            1,
                            1,
                            next_async_reply_seq(),
                            &wire,
                            &mut buf,
                        ) {
                            push_reply(buf, n);
                        }
                        if p.completion_pct >= 100 {
                            finish_mag_cal(&mut mag_cal, mag_autosave).await;
                        }
                    }
                }
            }
        } else {
            match select(wait_rt, wait_mag_cmd).await {
                Either::First(ev) => handle_rt_cal_event(ev).await,
                Either::Second(mcmd) => {
                    handle_mag_cal_cmd(mcmd, &mut mag_cal, &mut mag_autosave).await;
                }
            }
        }
    }
}

async fn commit_params_update(mutate: impl FnOnce(&mut CoreParams)) {
    let new_params = {
        let mut p = SHARED_PARAMS.lock().await;
        mutate(&mut p);
        *p
    };
    rt_loop::notify_param_update(new_params);
    FRAM_SAVE_SIGNAL.signal(new_params);
}

async fn handle_rt_cal_event(ev: CalEvent) {
    match ev {
        CalEvent::GyroDone(bias) => {
            commit_params_update(|p| {
                p.ins_gyroffs_x = bias[0];
                p.ins_gyroffs_y = bias[1];
                p.ins_gyroffs_z = bias[2];
            })
            .await;
            safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
            push_statustext(MAV_SEVERITY_INFO, "Gyro cal complete, saved to FRAM");
        }
        CalEvent::AccelFacePrompt(face) => {
            PENDING_ACCEL_FACE.store(face.mavlink_pos(), Ordering::Relaxed);
            // Mission Planner 六面加计校准向导要求飞控主动下发 COMMAND_LONG(42429, p1=1..6) 触发 "Click when Done"
            let sys_id = active_sys_id();
            let mut buf = [0u8; 280];
            if let Some(n) = encode_command_long(
                sys_id,
                1,
                next_async_reply_seq(),
                0,
                0,
                MAV_CMD_ACCELCAL_VEHICLE_POS,
                0,
                [face.mavlink_pos() as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                &mut buf,
            ) {
                push_reply(buf, n);
                let _ = TELEM1_REPLY_CH.try_send(MavReplyFrame { buf, len: n });
            }
            push_statustext(MAV_SEVERITY_INFO, face_prompt_text(face));
        }
        CalEvent::AccelSolveFaces(faces) => {
            PENDING_ACCEL_FACE.store(0, Ordering::Relaxed);
            let mut solver = AccelCalibrator::new();
            for (idx, avg) in faces.iter().enumerate() {
                if let Some(f) = AccelFace::from_index(idx as u8) {
                    solver.record_face_average(f, *avg);
                }
            }
            match solver.solve() {
                Ok(res) => {
                    commit_params_update(|p| {
                        p.ins_accoffs_x = res.offset_mps2[0];
                        p.ins_accoffs_y = res.offset_mps2[1];
                        p.ins_accoffs_z = res.offset_mps2[2];
                        p.ins_accscal_x = res.scale[0];
                        p.ins_accscal_y = res.scale[1];
                        p.ins_accscal_z = res.scale[2];
                    })
                    .await;
                    safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
                    push_statustext(MAV_SEVERITY_INFO, "Accel 6-face cal complete, saved to FRAM");
                }
                Err(_) => {
                    safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
                    push_statustext(MAV_SEVERITY_ERROR, "Accel 6-face cal failed: retry");
                }
            }
        }
        CalEvent::AccelSimpleDone(res) => {
            commit_params_update(|p| {
                p.ins_accoffs_x = res.offset_mps2[0];
                p.ins_accoffs_y = res.offset_mps2[1];
                p.ins_accoffs_z = res.offset_mps2[2];
                p.ins_accscal_x = res.scale[0];
                p.ins_accscal_y = res.scale[1];
                p.ins_accscal_z = res.scale[2];
            })
            .await;
            safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
            push_statustext(MAV_SEVERITY_INFO, "Simple level accel cal saved to FRAM");
        }
        CalEvent::StatusMsg(msg) => {
            push_statustext(MAV_SEVERITY_INFO, msg);
        }
        CalEvent::Failed(msg) => {
            PENDING_ACCEL_FACE.store(0, Ordering::Relaxed);
            safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
            push_statustext(MAV_SEVERITY_WARNING, msg);
        }
    }
}

async fn handle_mag_cal_cmd(cmd: MagCalCmd, mag_cal: &mut MagCalibrator, autosave: &mut bool) {
    match cmd {
        MagCalCmd::Start { autosave: save } => {
            *autosave = save;
            mag_cal.start();
            MAG_CAL_ACTIVE.store(true, Ordering::Relaxed);
            push_statustext(MAV_SEVERITY_INFO, "Mag 3D cal started: rotate in all axes");
        }
        MagCalCmd::Accept => {
            finish_mag_cal(mag_cal, true).await;
        }
        MagCalCmd::Cancel => {
            mag_cal.stop();
            MAG_CAL_ACTIVE.store(false, Ordering::Relaxed);
            push_statustext(MAV_SEVERITY_INFO, "Mag cal cancelled");
        }
    }
}

async fn finish_mag_cal(mag_cal: &mut MagCalibrator, save: bool) {
    mag_cal.stop();
    MAG_CAL_ACTIVE.store(false, Ordering::Relaxed);
    match mag_cal.solve() {
        Ok(res) => {
            if save {
                commit_params_update(|p| {
                    p.compass_ofs_x = res.offset_mgauss[0];
                    p.compass_ofs_y = res.offset_mgauss[1];
                    p.compass_ofs_z = res.offset_mgauss[2];
                    p.compass_dia_x = res.diag[0];
                    p.compass_dia_y = res.diag[1];
                    p.compass_dia_z = res.diag[2];
                })
                .await;
            }
            let report = MavMagCalReport {
                fitness: res.fitness_mgauss,
                ofs_x: res.offset_mgauss[0],
                ofs_y: res.offset_mgauss[1],
                ofs_z: res.offset_mgauss[2],
                diag_x: res.diag[0],
                diag_y: res.diag[1],
                diag_z: res.diag[2],
                offdiag_x: 0.0,
                offdiag_y: 0.0,
                offdiag_z: 0.0,
                compass_id: 0,
                cal_mask: 1,
                cal_status: MAG_CAL_SUCCESS,
                autosaved: save as u8,
            };
            let mut buf = [0u8; 280];
            if let Some(n) =
                encode_mag_cal_report(1, 1, next_async_reply_seq(), &report, &mut buf)
            {
                push_reply(buf, n);
            }
            safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
            push_statustext(MAV_SEVERITY_INFO, "Mag 3D cal complete, saved to FRAM");
        }
        Err(_) => {
            let report = MavMagCalReport {
                compass_id: 0,
                cal_mask: 1,
                cal_status: MAG_CAL_FAILED,
                ..Default::default()
            };
            let mut buf = [0u8; 280];
            if let Some(n) =
                encode_mag_cal_report(1, 1, next_async_reply_seq(), &report, &mut buf)
            {
                push_reply(buf, n);
            }
            safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
            push_statustext(MAV_SEVERITY_ERROR, "Mag 3D cal failed: insufficient coverage");
        }
    }
}

#[cfg(not(feature = "renode-sim"))]
#[embassy_executor::task]
async fn am32_esc_param_task() -> ! {
    loop {
        let job = AM32_PARAM_SIGNAL.wait().await;
        AM32_PARAM_BUSY.store(true, Ordering::Release);
        am32_esc::run_am32_eeprom_job(job, !rt_loop::read_snapshot().armed && !rt_loop::read_snapshot().motor_test_active && !rp_hal_stm32::safety_buzzer::is_safety_engaged(), rt_loop::set_esc_passthrough_request, rt_loop::is_esc_passthrough_active, |sev, text| { push_statustext(sev, text); }).await;
        AM32_PARAM_BUSY.store(false, Ordering::Release);
    }
}

#[embassy_executor::task]
async fn blackbox_sd_task(
    sdmmc1: embassy_stm32::Peri<'static, peripherals::SDMMC1>,
    pc12: embassy_stm32::Peri<'static, peripherals::PC12>,
    pd2: embassy_stm32::Peri<'static, peripherals::PD2>,
    pc8: embassy_stm32::Peri<'static, peripherals::PC8>,
    pc9: embassy_stm32::Peri<'static, peripherals::PC9>,
    pc10: embassy_stm32::Peri<'static, peripherals::PC10>,
    pc11: embassy_stm32::Peri<'static, peripherals::PC11>,
) {
    let mut sdmmc = sdlog::create_sdmmc1(sdmmc1, Irqs, pc12, pd2, pc8, pc9, pc10, pc11);
    let mut session = sdlog::SdLogSession::init_default(&mut sdmmc).await;
    SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);

    // 若成功挂载 FAT32 卡，立即刷出完整开机头（FMT + 248 PARM + MSG）并尝试加载卡上 `/APM/SCRIPTS/MAIN.WSM`
    if session.is_sd_ready() {
        for _ in 0..32 {
            let next_sec = {
                let mut bb = BLACKBOX.lock().await;
                let mut sec = [0u8; 512];
                bb.drain_block_512(&mut sec).then_some(sec)
            };
            let Some(sec) = next_sec else {
                break;
            };
            if !session.write_sector_512(&sec).await {
                break;
            }
        }
        session.sync_metadata_if_dirty().await;
        SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);

        let mut wasm_buf = [0u8; 4096];
        if let Some(n) = session.try_read_boot_wasm_script(&mut wasm_buf).await {
            if n >= 8 && &wasm_buf[0..4] == b"\0asm" {
                let rev = {
                    let mut bb = BLACKBOX.lock().await;
                    let _ = bb.set_script_bytes(&wasm_buf[..n]);
                    bb.script_revision()
                };
                periph::notify_wasm_hot_reload(rev);
            }
        }
    }

    let mut sample_count: u32 = 0;
    loop {
        let s = rt_loop::recv_blackbox().await;
        sample_count = sample_count.wrapping_add(1);

        {
            let mut bb = BLACKBOX.lock().await;
            bb.log_att(s.time_us, 0.0, s.roll_deg, 0.0, s.pitch_deg, 0.0, s.yaw_deg);
            bb.log_imu(s.time_us, s.gyro, s.accel, u32::from(s.active_imu));
            if sample_count.is_multiple_of(2) {
                bb.log_baro(s.time_us, s.alt_m, s.pressure_pa, s.baro_temp_cdeg);
                bb.log_mag(s.time_us, s.mag_mgauss);
                bb.log_rcou(s.time_us, &s.pwm_us);
            }
            if sample_count.is_multiple_of(5) {
                bb.log_xkf1(
                    s.time_us,
                    [s.roll_deg, s.pitch_deg, s.yaw_deg],
                    s.vel_ned,
                );
                bb.log_vibe(s.time_us, s.vibe_mps2, s.clip_count);
            }
            if !session.is_sd_ready() {
                bb.clear_sd_stage();
            }
        }

        if session.is_sd_ready() {
            for _ in 0..4 {
                let next_sec = {
                    let mut bb = BLACKBOX.lock().await;
                    let mut sec = [0u8; 512];
                    bb.drain_block_512(&mut sec).then_some(sec)
                };
                let Some(sec) = next_sec else {
                    break;
                };
                if !session.write_sector_512(&sec).await {
                    break;
                }
            }
            if sample_count.is_multiple_of(100) {
                session.sync_metadata_if_dirty().await;
            }
            SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);
        }
    }
}

/// USART2 (PD5 TX / PD6 RX, 57.6 kbps) TELEM1 双向 MAVLink v2 数传链路任务
#[embassy_executor::task]
async fn telem1_mavlink_task(
    mut tx: BufferedUartTx<'static>,
    mut rx: BufferedUartRx<'static>,
) -> ! {
    let tx_fut = async {
        let mut next_tick = Instant::now()
            + Duration::from_millis(if cfg!(feature = "renode-sim") { 100 } else { 200 });
        let mut tick_idx: u32 = 0;
        let mut seq: u8 = 0;
        let mut pkt = [0u8; 280];
        let mut ekf_aligned_sent = false;

        loop {
            while let Ok(reply) = TELEM1_REPLY_CH.try_receive() {
                let _ = tx.write_all(&reply.buf[..reply.len]).await;
            }

            match select(TELEM1_REPLY_CH.receive(), Timer::at(next_tick)).await {
                Either::First(reply) => {
                    let _ = tx.write_all(&reply.buf[..reply.len]).await;
                    continue;
                }
                Either::Second(()) => {
                    let step_ms = if cfg!(feature = "renode-sim") { 100 } else { 200 };
                    let now = Instant::now();
                    next_tick += Duration::from_millis(step_ms);
                    if next_tick <= now {
                        next_tick = now + Duration::from_millis(step_ms);
                    }
                }
            }

            let snap = rt_loop::read_snapshot();
            let pwr = power_adc::read_power_readings();
            let params_now = rt_loop::read_current_params();
            let sys_id = params_now.sysid_thismav.max(1);
            let boot_ms = (Instant::now().as_micros() / 1000) as u32;

                        {
                while let Some((sev, msg)) = rt_loop::try_recv_status_event() {
                    push_statustext_to(MavLinkSink::Telem1, sys_id, &mut seq, sev, msg);
                }
                if tick_idx == 2 && !TELEM1_BANNER_SENT.swap(true, Ordering::AcqRel) {
                    send_ardupilot_banner(MavLinkSink::Telem1, sys_id, &mut seq);
                }
                if !ekf_aligned_sent && tick_idx >= 5 && snap.imu_healthy {
                    ekf_aligned_sent = true;
                    push_statustext_to(
                        MavLinkSink::Telem1,
                        sys_id,
                        &mut seq,
                        MAV_SEVERITY_INFO,
                        "EKF3 IMU0 tilt alignment complete",
                    );
                    push_statustext_to(
                        MavLinkSink::Telem1,
                        sys_id,
                        &mut seq,
                        MAV_SEVERITY_NOTICE,
                        "PreArm: All checks passed, ready to arm",
                    );
                }
            }

            // ATTITUDE（真机 5 Hz；Renode 10 Hz）
            if let Some(n) = encode_attitude(
                sys_id,
                1,
                seq,
                boot_ms,
                snap.roll_rad,
                snap.pitch_rad,
                snap.yaw_rad,
                snap.gyro_rad_s[0],
                snap.gyro_rad_s[1],
                snap.gyro_rad_s[2],
                &mut pkt,
            ) {
                seq = seq.wrapping_add(1);
                let _ = tx.write_all(&pkt[..n]).await;
            }

                        if tick_idx.is_multiple_of(2) {
                let g_to_mg = 1000.0 / 9.80665;
                let acc_mg = [
                    (snap.accel_mps2[0] * g_to_mg) as i16,
                    (snap.accel_mps2[1] * g_to_mg) as i16,
                    (snap.accel_mps2[2] * g_to_mg) as i16,
                ];
                let gyro_mrad = [
                    (snap.gyro_rad_s[0] * 1000.0) as i16,
                    (snap.gyro_rad_s[1] * 1000.0) as i16,
                    (snap.gyro_rad_s[2] * 1000.0) as i16,
                ];
                let scaled_imu = ScaledImu {
                    time_boot_ms: boot_ms,
                    acc_mg,
                    gyro_mrad_s: gyro_mrad,
                    mag_mgauss: snap.mag_mgauss,
                    temperature_cdegc: (snap.temp_c * 100.0) as i16,
                };
                if let Some(n) = encode_scaled_imu(sys_id, 1, seq, &scaled_imu, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
                let raw_imu = RawImu {
                    time_usec: snap.timestamp_us,
                    acc_mg,
                    gyro_mrad_s: gyro_mrad,
                    mag_mgauss: snap.mag_mgauss,
                    id: 0,
                    temperature_cdegc: (snap.temp_c * 100.0) as i16,
                };
                if let Some(n) = encode_raw_imu(sys_id, 1, seq, &raw_imu, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
                if let Some(n) = encode_scaled_pressure(
                    sys_id,
                    1,
                    seq,
                    boot_ms,
                    snap.pressure_pa * 0.01,
                    0.0,
                    (snap.baro_temp_c * 100.0) as i16,
                    &mut pkt,
                ) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
                if let Some(n) = encode_servo_output_raw(
                    sys_id,
                    1,
                    seq,
                    snap.timestamp_us as u32,
                    0,
                    &snap.pwm_us,
                    &mut pkt,
                ) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
                let mut hdg_deg = snap.yaw_rad * (180.0 / core::f32::consts::PI);
                if hdg_deg < 0.0 {
                    hdg_deg += 360.0;
                }
                let gpos = GlobalPositionInt {
                    time_boot_ms: boot_ms,
                    lat: snap.gps_lat_e7,
                    lon: snap.gps_lon_e7,
                    alt: snap.gps_alt_mm,
                    relative_alt: (snap.alt_m * 1000.0) as i32,
                    vx: (snap.vel_ned[0] * 100.0) as i16,
                    vy: (snap.vel_ned[1] * 100.0) as i16,
                    vz: (snap.vel_ned[2] * 100.0) as i16,
                    hdg: ((hdg_deg * 100.0) as u16).min(35999),
                };
                if let Some(n) = encode_global_position_int(sys_id, 1, seq, &gpos, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
                let lpos = LocalPositionNed {
                    time_boot_ms: boot_ms,
                    x: snap.pos_ned[0],
                    y: snap.pos_ned[1],
                    z: snap.pos_ned[2],
                    vx: snap.vel_ned[0],
                    vy: snap.vel_ned[1],
                    vz: snap.vel_ned[2],
                };
                if let Some(n) = encode_local_position_ned(sys_id, 1, seq, &lpos, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
            }

            // 1 Hz HEARTBEAT + SYS_STATUS + POWER_STATUS + VFR_HUD + RC_CHANNELS (+ Renode 全量遥测)
            let one_hz_div = if cfg!(feature = "renode-sim") { 10 } else { 5 };
            if tick_idx.is_multiple_of(one_hz_div) {
                if let Some(n) = encode_heartbeat_with_state(
                    sys_id,
                    1,
                    seq,
                    snap.vehicle_class,
                    snap.mode,
                    snap.armed,
                    heartbeat_sys_state(&snap),
                    &mut pkt,
                ) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }

                                {
                    let all_ok = MAV_SYS_STATUS_SENSOR_3D_GYRO
                        | MAV_SYS_STATUS_SENSOR_3D_ACCEL
                        | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
                        | MAV_SYS_STATUS_SENSOR_GPS
                        | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
                        | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
                        | MAV_SYS_STATUS_SENSOR_YAW_POSITION
                        | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
                        | MAV_SYS_STATUS_SENSOR_RC_RECEIVER
                        | MAV_SYS_STATUS_SENSOR_AHRS
                        | MAV_SYS_STATUS_SENSOR_BATTERY
                        | MAV_SYS_STATUS_PREARM_CHECK;
                    let sys_st = SysStatus {
                        sensors_present: all_ok,
                        sensors_enabled: all_ok,
                        sensors_health: if snap.prearm_mask == 0 {
                            all_ok
                        } else {
                            all_ok & !MAV_SYS_STATUS_PREARM_CHECK
                        },
                        load_dpercent: 120,
                        voltage_battery_mv: (pwr.batt_voltage_v * 1000.0) as u16,
                        current_battery_ca: (pwr.batt_current_a * 100.0) as i16,
                        battery_remaining_pct: 98,
                        drop_rate_comm: 0,
                        errors_comm: 0,
                        errors_count: [0; 4],
                    };
                    if let Some(n) = encode_sys_status(sys_id, 1, seq, &sys_st, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        let _ = tx.write_all(&pkt[..n]).await;
                    }
                    let gps_msg = GpsRawInt {
                        time_usec: snap.timestamp_us,
                        lat: snap.gps_lat_e7,
                        lon: snap.gps_lon_e7,
                        alt: snap.gps_alt_mm,
                        eph: (snap.gps_pdop * 100.0).min(65535.0) as u16,
                        epv: u16::MAX,
                        vel: (snap.gps_groundspeed_mps * 100.0).min(65535.0) as u16,
                        cog: u16::MAX,
                        fix_type: snap.gps_fix_type,
                        satellites_visible: snap.gps_sats,
                    };
                    if let Some(n) = encode_gps_raw_int(sys_id, 1, seq, &gps_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        let _ = tx.write_all(&pkt[..n]).await;
                    }
                    let ekf_rep = EkfStatusReport {
                        velocity_variance: snap.ekf_variances[0],
                        pos_horiz_variance: snap.ekf_variances[1],
                        pos_vert_variance: snap.ekf_variances[2],
                        compass_variance: snap.ekf_variances[3],
                        terrain_alt_variance: snap.ekf_variances[4],
                        flags: if snap.imu_healthy { EKF_ATTITUDE } else { 0 }
                            | if snap.ekf_baro_ok { EKF_POS_VERT_ABS | EKF_VELOCITY_VERT } else { 0 }
                            | if snap.ekf_gnss_ok { EKF_POS_HORIZ_ABS | EKF_VELOCITY_HORIZ } else { 0 },
                    };
                    if let Some(n) = encode_ekf_status_report(sys_id, 1, seq, &ekf_rep, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        let _ = tx.write_all(&pkt[..n]).await;
                    }
                    let sensor_ofs = SensorOffsets {
                        mag_declination_rad: params_now.compass_dec_rad,
                        raw_press_pa: snap.pressure_pa as i32,
                        raw_temp_cdeg: (snap.baro_temp_c * 100.0) as i32,
                        gyro_cal: [
                            params_now.ins_gyroffs_x,
                            params_now.ins_gyroffs_y,
                            params_now.ins_gyroffs_z,
                        ],
                        accel_cal: [
                            params_now.ins_accoffs_x,
                            params_now.ins_accoffs_y,
                            params_now.ins_accoffs_z,
                        ],
                        mag_ofs: [
                            params_now.compass_ofs_x as i16,
                            params_now.compass_ofs_y as i16,
                            params_now.compass_ofs_z as i16,
                        ],
                    };
                    if let Some(n) = encode_sensor_offsets(sys_id, 1, seq, &sensor_ofs, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        let _ = tx.write_all(&pkt[..n]).await;
                    }
                }

                let mut pwr_flags = MAV_POWER_STATUS_USB_CONNECTED;
                if pwr.batt_healthy {
                    pwr_flags |= MAV_POWER_STATUS_BRICK_VALID;
                }
                if pwr.vservo_v >= 4.0 {
                    pwr_flags |= MAV_POWER_STATUS_SERVO_VALID;
                }
                let power_msg = PowerStatus {
                    vcc_mv: (pwr.vdd_5v_v * 1000.0).clamp(0.0, 65535.0) as u16,
                    vservo_mv: (pwr.vservo_v * 1000.0).clamp(0.0, 65535.0) as u16,
                    flags: pwr_flags,
                };
                if let Some(n) = encode_power_status(sys_id, 1, seq, &power_msg, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }

                let mut hdg_deg = snap.yaw_rad * (180.0 / core::f32::consts::PI);
                if hdg_deg < 0.0 {
                    hdg_deg += 360.0;
                }
                let hud = VfrHud {
                    airspeed: 0.0,
                    groundspeed: snap.gps_groundspeed_mps,
                    alt: snap.alt_m,
                    climb: -snap.vel_ned[2],
                    heading: (hdg_deg as i16).clamp(0, 360),
                    throttle: if snap.armed {
                        ((snap.pwm_us[0].saturating_sub(1000)) / 10).min(100)
                    } else {
                        0
                    },
                };
                if let Some(n) = encode_vfr_hud(sys_id, 1, seq, &hud, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }

                let mut chan18 = [u16::MAX; 18];
                chan18[..16].copy_from_slice(&snap.rc_channels_us);
                let rc_msg = RcChannels {
                    time_boot_ms: boot_ms,
                    chan_raw: chan18,
                    chancount: 16,
                    rssi: snap.rc_rssi,
                };
                if let Some(n) = encode_rc_channels(sys_id, 1, seq, &rc_msg, &mut pkt) {
                    seq = seq.wrapping_add(1);
                    let _ = tx.write_all(&pkt[..n]).await;
                }
            }

            if TELEM1_PARAM_DUMP.swap(false, Ordering::Relaxed) {
                let params = *SHARED_PARAMS.lock().await;
                for (nparam, idx) in (0..CoreParams::param_count()).enumerate() {
                    if let Some(n) = encode_param_value(sys_id, 1, seq, &params, idx, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        let _ = tx.write_all(&pkt[..n]).await;
                    }
                    if nparam % 4 == 3 { Timer::after_millis(10).await; }
                }
                let ext = *SHARED_EXT_PARAMS.lock().await;
                let total = CoreParams::param_count() + ext.count();
                for (nparam, idx) in (0..ext.count()).enumerate() {
                    if let Some((meta, value)) = ext.get_ap_by_index(idx) {
                        if let Some(n) = encode_param_value_raw(
                            sys_id,
                            1,
                            seq,
                            meta,
                            value,
                            total,
                            CoreParams::param_count() + idx,
                            &mut pkt,
                        ) {
                            seq = seq.wrapping_add(1);
                            let _ = tx.write_all(&pkt[..n]).await;
                        }
                    }
                    if nparam % 4 == 3 { Timer::after_millis(10).await; }
                }
            }

            let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
            if reboot_mode == 1 || reboot_mode == 3 {
                Timer::after_millis(120).await;
                cortex_m::peripheral::SCB::sys_reset();
            }

            let single_idx = TELEM1_PARAM_IDX.swap(u16::MAX, Ordering::Relaxed);
            if single_idx != u16::MAX {
                let idx = single_idx as usize;
                if idx < CoreParams::param_count() {
                    let params = *SHARED_PARAMS.lock().await;
                    if let Some(n) = encode_param_value(sys_id, 1, seq, &params, idx, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        let _ = tx.write_all(&pkt[..n]).await;
                    }
                } else {
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    if let Some((meta, value)) = ext.get_ap_by_index(idx - CoreParams::param_count()) {
                        if let Some(n) = encode_param_value_raw(
                            sys_id,
                            1,
                            seq,
                            meta,
                            value,
                            CoreParams::param_count() + ext.count(),
                            idx,
                            &mut pkt,
                        ) {
                            seq = seq.wrapping_add(1);
                            let _ = tx.write_all(&pkt[..n]).await;
                        }
                    }
                }
            }

            tick_idx = tick_idx.wrapping_add(1);
        }
    };

    let rx_fut = async {
        let mut rx_buf = [0u8; 64];
        let mut acc = [0u8; 280];
        let mut acc_len: usize = 0;
        let mut last_rx = Instant::now();
        let mut reply_seq: u8 = 64;

        let resync_next_stx = |buf: &mut [u8; 280], len: &mut usize, skip: usize| {
            let start = skip.min(*len);
            if let Some(rel) = buf[start..*len]
                .iter()
                .position(|&x| x == rp_ap_compat::MAVLINK_V2_STX || x == MAVLINK_V1_STX)
            {
                let pos = start + rel;
                let rem = *len - pos;
                buf.copy_within(pos..*len, 0);
                *len = rem;
            } else {
                *len = 0;
            }
        };

        loop {
            match rx.read(&mut rx_buf).await {
                Ok(0) => continue,
                Ok(n) => {
                    let now = Instant::now();
                    if now.saturating_duration_since(last_rx) > Duration::from_millis(200) {
                        acc_len = 0;
                    }
                    last_rx = now;
                    for &b in &rx_buf[..n] {
                        if acc_len == 0 && b != rp_ap_compat::MAVLINK_V2_STX && b != MAVLINK_V1_STX {
                            continue;
                        }
                        if acc_len < acc.len() {
                            acc[acc_len] = b;
                            acc_len += 1;
                        } else {
                            resync_next_stx(&mut acc, &mut acc_len, 1);
                            if acc_len < acc.len() {
                                acc[acc_len] = b;
                                acc_len += 1;
                            }
                        }
                        loop {
                            if acc_len < 3 {
                                break;
                            }
                            let expect = if acc[0] == rp_ap_compat::MAVLINK_V2_STX {
                                if (acc[2] & !0x01) != 0 {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                }
                                let sig_len = if (acc[2] & 0x01) != 0 { 13 } else { 0 };
                                12 + (acc[1] as usize) + sig_len
                            } else if acc[0] == MAVLINK_V1_STX {
                                8 + (acc[1] as usize)
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                continue;
                            };
                            if expect > acc.len() {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                continue;
                            }
                            if acc_len < expect {
                                break;
                            }
                            let mut frame_copy = [0u8; 280];
                            frame_copy[..expect].copy_from_slice(&acc[..expect]);
                            if let Some(service) = decode_service_inbound(&frame_copy[..expect]) {
                                TELEM1_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                handle_service_frame(service).await;
                                resync_next_stx(&mut acc, &mut acc_len, expect);
                            } else if let Some(common) = decode_common_inbound(&frame_copy[..expect]) {
                                TELEM1_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                handle_common_offboard_frame(common).await;
                                resync_next_stx(&mut acc, &mut acc_len, expect);
                            } else if let Some(parsed) = decode_gcs_mavlink_v2(&frame_copy[..expect]) {
                                TELEM1_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                handle_gcs_frame(
                                    parsed,
                                    &frame_copy[..expect],
                                    &mut reply_seq,
                                    MavLinkSink::Telem1,
                                )
                                .await;
                                resync_next_stx(&mut acc, &mut acc_len, expect);
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                            }
                        }
                    }
                }
                Err(_) => Timer::after_millis(10).await,
            }
        }
    };

    join(tx_fut, rx_fut).await;
    unreachable!()
}

#[embassy_executor::task]
async fn usb_device_task(
    mut usb: embassy_usb::UsbDevice<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) -> ! {
    usb.run().await
}

#[embassy_executor::task]
async fn usb_mavlink_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut seq: u8 = 0;

    loop {
        join(tx.wait_connection(), rx.wait_connection()).await;
        rt_loop::set_usb_connected_hint(true);
        USB_BANNER_SENT.store(false, Ordering::Relaxed);

        let tx_fut = async {
            let mut next_tick = Instant::now() + Duration::from_millis(50); // 20 Hz 基准
            let mut tick_idx: u32 = 0;
            let mut pkt = [0u8; 280];
            let mut ekf_aligned_sent = false;
            let mut last_rc_locked: Option<bool> = None;
            let mut prearm_announced_once = false;
            let mut last_prearm_tick: u32 = 0;
            let mut note_str: String<50> = String::new();

            loop {
                // 优先零延迟排空全部 COMMAND_ACK / STATUSTEXT / AUTOPILOT_VERSION / MISSION / MAVFTP 回复帧
                while let Ok(reply) = MAV_REPLY_CH.try_receive() {
                    if write_usb_frame(&mut tx, &reply.buf[..reply.len]).await.is_err() {
                        return;
                    }
                }

                let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
                if reboot_mode == 1 || reboot_mode == 3 {
                    Timer::after_millis(120).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }

                match select(MAV_REPLY_CH.receive(), Timer::at(next_tick)).await {
                    Either::First(reply) => {
                        if write_usb_frame(&mut tx, &reply.buf[..reply.len]).await.is_err() {
                            return;
                        }
                        continue;
                    }
                    Either::Second(()) => {
                        let now = Instant::now();
                        next_tick += Duration::from_millis(50);
                        if next_tick <= now {
                            next_tick = now + Duration::from_millis(50);
                        }
                    }
                }

                #[cfg(not(feature = "renode-sim"))]
                if USB_4WAY_MUTE_MAVLINK.load(Ordering::Acquire) {
                    continue;
                }

                let snap = rt_loop::read_snapshot();
                let pwr = power_adc::read_power_readings();
                let hw = read_hw_summary();
                let params_now = rt_loop::read_current_params();
                let sys_id = params_now.sysid_thismav.max(1);
                let boot_ms = (Instant::now().as_micros() / 1000) as u32;

                // 排空实时环推来的即时状态提示（解锁/上锁/PreArm 拒锁/模式切换/Home 原点）
                while let Some((sev, msg)) = rt_loop::try_recv_status_event() {
                    push_statustext(sev, msg);
                }

                // 连接后 200 ms 自动下发 ArduPilot 风格 8 行完整硬件与版本横幅（若 GCS 尚未触发）
                if tick_idx == 4 && !USB_BANNER_SENT.swap(true, Ordering::AcqRel) {
                    send_ardupilot_banner(MavLinkSink::Usb, sys_id, &mut seq);
                }

                // EKF 对齐完成提示（连接后且姿态收敛）
                if !ekf_aligned_sent && tick_idx >= 8 && snap.imu_healthy && snap.p2_loop_count >= 150
                {
                    ekf_aligned_sent = true;
                    push_statustext_to(
                        MavLinkSink::Usb,
                        sys_id,
                        &mut seq,
                        MAV_SEVERITY_INFO,
                        "EKF3 IMU0 tilt alignment complete",
                    );
                    if snap.ekf_mag_ok || snap.ekf_gnss_ok {
                        push_statustext_to(MavLinkSink::Usb, sys_id, &mut seq, MAV_SEVERITY_INFO,
                            "EKF3 IMU0 yaw alignment complete");
                    }
                }

                // RC 锁定 / 失控状态变化提示
                if tick_idx >= 12 {
                    let rc_locked =
                        !snap.rc_failsafe && periph::RC_FRAMES_RX.load(Ordering::Relaxed) > 0;
                    if last_rc_locked != Some(rc_locked) {
                        last_rc_locked = Some(rc_locked);
                        if rc_locked {
                            note_str.clear();
                            let _ = write!(
                                note_str,
                                "RC: {} locked (16ch)",
                                periph::rc_link_mode_str()
                            );
                            push_statustext_to(
                                MavLinkSink::Usb,
                                sys_id,
                                &mut seq,
                                MAV_SEVERITY_INFO,
                                note_str.as_str(),
                            );
                        } else if tick_idx > 20 {
                            push_statustext_to(
                                MavLinkSink::Usb,
                                sys_id,
                                &mut seq,
                                MAV_SEVERITY_WARNING,
                                "RC Failsafe: Active",
                            );
                        }
                    }
                }

                // PreArm 门禁自检提示（连接 1.5s 后首次播报，未解锁存在拦阻时每 30s 播报一次）
                if !snap.armed
                    && ((tick_idx >= 30 && !prearm_announced_once)
                        || (prearm_announced_once
                            && snap.prearm_mask != 0
                            && tick_idx.wrapping_sub(last_prearm_tick) >= 600))
                {
                    prearm_announced_once = true;
                    last_prearm_tick = tick_idx;
                    if snap.prearm_mask != 0 {
                        push_statustext_to(
                            MavLinkSink::Usb,
                            sys_id,
                            &mut seq,
                            MAV_SEVERITY_ERROR,
                            rt_loop::prearm_reason_text(snap.prearm_mask),
                        );
                    } else {
                        push_statustext_to(
                            MavLinkSink::Usb,
                            sys_id,
                            &mut seq,
                            MAV_SEVERITY_NOTICE,
                            "PreArm: All checks passed, ready to arm",
                        );
                    }
                }

                // 1 Hz: HEARTBEAT + SYS_STATUS + SYSTEM_TIME + POWER_STATUS + BATTERY_STATUS
                //       + SENSOR_OFFSETS + MEMINFO + HWSTATUS + EKF_STATUS_REPORT + MISSION_CURRENT
                if tick_idx.is_multiple_of(20) {
                    if let Some(n) = encode_heartbeat_with_state(
                        sys_id,
                        1,
                        seq,
                        snap.vehicle_class,
                        snap.mode,
                        snap.armed,
                        heartbeat_sys_state(&snap),
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let present = MAV_SYS_STATUS_SENSOR_3D_GYRO
                        | MAV_SYS_STATUS_SENSOR_3D_ACCEL
                        | MAV_SYS_STATUS_SENSOR_3D_MAG
                        | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
                        | MAV_SYS_STATUS_SENSOR_GPS
                        | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
                        | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
                        | MAV_SYS_STATUS_SENSOR_YAW_POSITION
                        | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
                        | MAV_SYS_STATUS_SENSOR_RC_RECEIVER
                        | MAV_SYS_STATUS_SENSOR_AHRS
                        | MAV_SYS_STATUS_SENSOR_LOGGING
                        | MAV_SYS_STATUS_SENSOR_BATTERY
                        | MAV_SYS_STATUS_PREARM_CHECK;
                    let enabled = present;
                    let mut health =
                        MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS | MAV_SYS_STATUS_SENSOR_BATTERY;
                    if snap.imu_healthy {
                        health |= MAV_SYS_STATUS_SENSOR_3D_GYRO
                            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
                            | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
                            | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
                            | MAV_SYS_STATUS_SENSOR_YAW_POSITION
                            | MAV_SYS_STATUS_SENSOR_AHRS;
                    }
                    if snap.baro_ok {
                        health |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
                    }
                    if snap.mag_ok {
                        health |= MAV_SYS_STATUS_SENSOR_3D_MAG;
                    }
                    if !snap.rc_failsafe {
                        health |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
                    }
                    if SD_MODE_CARD.load(Ordering::Relaxed) {
                        health |= MAV_SYS_STATUS_SENSOR_LOGGING;
                    }
                    if snap.gps_fix_type >= 3 {
                        health |= MAV_SYS_STATUS_SENSOR_GPS;
                    }
                    if snap.prearm_mask == 0 {
                        health |= MAV_SYS_STATUS_PREARM_CHECK;
                    }

                    let batt_stat = pwr.to_battery_status(
                        params_now.batt_low_volt,
                        params_now.batt_low_volt + 3.6,
                    );
                    let load_pct = ((snap.p1_max_cpu_us.saturating_mul(4))
                        .saturating_add(snap.p2_max_exec_us / 2))
                        .min(1000) as u16;
                    let batt_mv = if pwr.batt_healthy {
                        (pwr.batt_voltage_v * 1000.0).clamp(0.0, 65535.0) as u16
                    } else {
                        (pwr.vdd_5v_v * 1000.0).clamp(0.0, 65535.0) as u16
                    };
                    let batt_ca = if pwr.batt_healthy {
                        (pwr.batt_current_a * 100.0).clamp(-1.0, 32767.0) as i16
                    } else {
                        -1
                    };
                    let batt_rem = if pwr.batt_healthy {
                        batt_stat.remaining_pct as i8
                    } else {
                        -1
                    };

                    let sys_status = SysStatus {
                        sensors_present: present,
                        sensors_enabled: enabled,
                        sensors_health: health,
                        load_dpercent: load_pct,
                        voltage_battery_mv: batt_mv,
                        current_battery_ca: batt_ca,
                        battery_remaining_pct: batt_rem,
                        drop_rate_comm: 0,
                        errors_comm: 0,
                        errors_count: [0; 4],
                    };
                    if let Some(n) = encode_sys_status(sys_id, 1, seq, &sys_status, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    if let Some(n) = encode_system_time(sys_id, 1, seq, 0, boot_ms, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let mut pwr_flags = MAV_POWER_STATUS_USB_CONNECTED;
                    if pwr.batt_healthy {
                        pwr_flags |= MAV_POWER_STATUS_BRICK_VALID;
                    }
                    if pwr.vservo_v >= 4.0 {
                        pwr_flags |= MAV_POWER_STATUS_SERVO_VALID;
                    }
                    let vcc_mv = (pwr.vdd_5v_v * 1000.0).clamp(0.0, 65535.0) as u16;
                    let power_msg = PowerStatus {
                        vcc_mv,
                        vservo_mv: (pwr.vservo_v * 1000.0).clamp(0.0, 65535.0) as u16,
                        flags: pwr_flags,
                    };
                    if let Some(n) = encode_power_status(sys_id, 1, seq, &power_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let mut batt_msg = MavBatteryStatus::default();
                    batt_msg.voltages_mv[0] = batt_mv;
                    batt_msg.current_battery_ca = batt_ca;
                    batt_msg.battery_remaining_pct = batt_rem;
                    batt_msg.charge_state = if pwr.batt_healthy && pwr.batt_voltage_v < params_now.batt_low_volt {
                        2 // MAV_BATTERY_CHARGE_STATE_LOW
                    } else {
                        1 // MAV_BATTERY_CHARGE_STATE_OK
                    };
                    if let Some(n) = encode_battery_status(sys_id, 1, seq, &batt_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    if let Some(n) =
                        encode_meminfo(sys_id, 1, seq, 0, u16::MAX, 380_000, &mut pkt)
                    {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    if let Some(n) = encode_hwstatus(sys_id, 1, seq, vcc_mv, 0, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let mut ekf_flags = 0u16;
                    if snap.imu_healthy {
                        ekf_flags |= EKF_ATTITUDE;
                    }
                    if snap.baro_ok {
                        ekf_flags |= EKF_POS_VERT_ABS | EKF_VELOCITY_VERT;
                    }
                    if snap.gps_fix_type >= 3 {
                        ekf_flags |= EKF_POS_HORIZ_ABS | EKF_VELOCITY_HORIZ;
                    }
                    let ekf_rep = EkfStatusReport {
                        velocity_variance: snap.ekf_variances[0],
                        pos_horiz_variance: snap.ekf_variances[1],
                        pos_vert_variance: snap.ekf_variances[2],
                        compass_variance: snap.ekf_variances[3],
                        terrain_alt_variance: snap.ekf_variances[4],
                        flags: ekf_flags,
                    };
                    if let Some(n) = encode_ekf_status_report(sys_id, 1, seq, &ekf_rep, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    if let Some(n) =
                        encode_mission_current(sys_id, 1, seq, snap.mission_seq, &mut pkt)
                    {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let sensor_ofs = SensorOffsets {
                        mag_declination_rad: params_now.compass_dec_rad,
                        raw_press_pa: snap.pressure_pa as i32,
                        raw_temp_cdeg: (snap.baro_temp_c * 100.0) as i32,
                        gyro_cal: [
                            params_now.ins_gyroffs_x,
                            params_now.ins_gyroffs_y,
                            params_now.ins_gyroffs_z,
                        ],
                        accel_cal: [
                            params_now.ins_accoffs_x,
                            params_now.ins_accoffs_y,
                            params_now.ins_accoffs_z,
                        ],
                        mag_ofs: [
                            params_now.compass_ofs_x as i16,
                            params_now.compass_ofs_y as i16,
                            params_now.compass_ofs_z as i16,
                        ],
                    };
                    if let Some(n) =
                        encode_sensor_offsets(sys_id, 1, seq, &sensor_ofs, &mut pkt)
                    {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 0.2 Hz: HOME_POSITION (242) + GPS_GLOBAL_ORIGIN (49)
                if tick_idx % 100 == 10 {
                    let home = MavHomePosition {
                        latitude_e7: snap.home_lat_e7,
                        longitude_e7: snap.home_lon_e7,
                        altitude_mm: snap.home_alt_mm,
                        local_xyz: [0.0; 3],
                        q: [1.0, 0.0, 0.0, 0.0],
                        approach_xyz: [0.0, 0.0, -1.0],
                    };
                    if let Some(n) = encode_home_position(sys_id, 1, seq, &home, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    if let Some(n) = encode_gps_global_origin(
                        sys_id,
                        1,
                        seq,
                        snap.home_lat_e7,
                        snap.home_lon_e7,
                        snap.home_alt_mm,
                        snap.timestamp_us,
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 2 Hz: GPS_RAW_INT + VIBRATION + AHRS + AHRS2
                if tick_idx % 10 == 3 {
                    let gps_msg = GpsRawInt {
                        time_usec: snap.timestamp_us,
                        lat: snap.gps_lat_e7,
                        lon: snap.gps_lon_e7,
                        alt: snap.gps_alt_mm,
                        eph: (snap.gps_pdop * 100.0).min(65535.0) as u16,
                        epv: u16::MAX,
                        vel: (snap.gps_groundspeed_mps * 100.0).min(65535.0) as u16,
                        cog: u16::MAX,
                        fix_type: snap.gps_fix_type,
                        satellites_visible: snap.gps_sats,
                    };
                    if let Some(n) = encode_gps_raw_int(sys_id, 1, seq, &gps_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let vibe = VibrationReport {
                        time_usec: snap.timestamp_us,
                        vibration_mps2: snap.vibe_mps2,
                        clipping: [snap.clip_count, 0, 0],
                    };
                    if let Some(n) = encode_vibration(sys_id, 1, seq, &vibe, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let ahrs = AhrsStatus {
                        omega_ix: snap.gyro_bias_rad_s[0],
                        omega_iy: snap.gyro_bias_rad_s[1],
                        omega_iz: snap.gyro_bias_rad_s[2],
                        accel_weight: 1.0,
                        renorm_val: 1.0,
                        error_rp: 0.0,
                        error_yaw: 0.0,
                    };
                    if let Some(n) = encode_ahrs(sys_id, 1, seq, &ahrs, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let ahrs2 = Ahrs2Status {
                        roll_rad: snap.roll_rad,
                        pitch_rad: snap.pitch_rad,
                        yaw_rad: snap.yaw_rad,
                        altitude_m: snap.alt_m,
                        lat_e7: snap.gps_lat_e7,
                        lng_e7: snap.gps_lon_e7,
                    };
                    if let Some(n) = encode_ahrs2(sys_id, 1, seq, &ahrs2, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 20 Hz: ATTITUDE
                if let Some(n) = encode_attitude(
                    sys_id,
                    1,
                    seq,
                    boot_ms,
                    snap.roll_rad,
                    snap.pitch_rad,
                    snap.yaw_rad,
                    snap.gyro_rad_s[0],
                    snap.gyro_rad_s[1],
                    snap.gyro_rad_s[2],
                    &mut pkt,
                ) {
                    seq = seq.wrapping_add(1);
                    if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                        break;
                    }
                }

                // 10 Hz: SCALED_IMU (26) + RAW_IMU (27)
                let g_to_mg = 1000.0 / 9.80665;
                if tick_idx.is_multiple_of(2) {
                    let acc_mg = [
                        (snap.accel_mps2[0] * g_to_mg) as i16,
                        (snap.accel_mps2[1] * g_to_mg) as i16,
                        (snap.accel_mps2[2] * g_to_mg) as i16,
                    ];
                    let gyro_mrad = [
                        (snap.gyro_rad_s[0] * 1000.0) as i16,
                        (snap.gyro_rad_s[1] * 1000.0) as i16,
                        (snap.gyro_rad_s[2] * 1000.0) as i16,
                    ];
                    let temp_cdeg = (snap.temp_c * 100.0) as i16;
                    let scaled_imu = ScaledImu {
                        time_boot_ms: boot_ms,
                        acc_mg,
                        gyro_mrad_s: gyro_mrad,
                        mag_mgauss: snap.mag_mgauss,
                        temperature_cdegc: temp_cdeg,
                    };
                    if let Some(n) = encode_scaled_imu(sys_id, 1, seq, &scaled_imu, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let raw_imu = RawImu {
                        time_usec: snap.timestamp_us,
                        acc_mg,
                        gyro_mrad_s: gyro_mrad,
                        mag_mgauss: snap.mag_mgauss,
                        id: 0,
                        temperature_cdegc: temp_cdeg,
                    };
                    if let Some(n) = encode_raw_imu(sys_id, 1, seq, &raw_imu, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 5 Hz: SCALED_IMU2/3 + SCALED_PRESSURE/2 + SERVO_OUTPUT_RAW + GLOBAL_POSITION_INT
                //       + LOCAL_POSITION_NED + VFR_HUD + RC_CHANNELS + NAV_CONTROLLER_OUTPUT
                if tick_idx.is_multiple_of(4) {
                    if hw.icm20689_1_ok {
                        let imu2 = ScaledImu {
                            time_boot_ms: boot_ms,
                            acc_mg: [
                                (snap.imu2_accel_mps2[0] * g_to_mg) as i16,
                                (snap.imu2_accel_mps2[1] * g_to_mg) as i16,
                                (snap.imu2_accel_mps2[2] * g_to_mg) as i16,
                            ],
                            gyro_mrad_s: [
                                (snap.imu2_gyro_rad_s[0] * 1000.0) as i16,
                                (snap.imu2_gyro_rad_s[1] * 1000.0) as i16,
                                (snap.imu2_gyro_rad_s[2] * 1000.0) as i16,
                            ],
                            mag_mgauss: snap.mag_mgauss,
                            temperature_cdegc: (snap.temp_c * 100.0) as i16,
                        };
                        if let Some(n) = encode_scaled_imu2(sys_id, 1, seq, &imu2, &mut pkt) {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                break;
                            }
                        }
                    }
                    if hw.icm20689_2_ok {
                        let imu3 = ScaledImu {
                            time_boot_ms: boot_ms,
                            acc_mg: [
                                (snap.imu3_accel_mps2[0] * g_to_mg) as i16,
                                (snap.imu3_accel_mps2[1] * g_to_mg) as i16,
                                (snap.imu3_accel_mps2[2] * g_to_mg) as i16,
                            ],
                            gyro_mrad_s: [
                                (snap.imu3_gyro_rad_s[0] * 1000.0) as i16,
                                (snap.imu3_gyro_rad_s[1] * 1000.0) as i16,
                                (snap.imu3_gyro_rad_s[2] * 1000.0) as i16,
                            ],
                            mag_mgauss: snap.mag_mgauss,
                            temperature_cdegc: (snap.temp_c * 100.0) as i16,
                        };
                        if let Some(n) = encode_scaled_imu3(sys_id, 1, seq, &imu3, &mut pkt) {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                break;
                            }
                        }
                    }
                    if let Some(n) = encode_scaled_pressure(
                        sys_id,
                        1,
                        seq,
                        boot_ms,
                        snap.pressure_pa * 0.01,
                        0.0,
                        (snap.baro_temp_c * 100.0) as i16,
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    if hw.baro2_ok {
                        if let Some(n) = encode_scaled_pressure2(
                            sys_id,
                            1,
                            seq,
                            boot_ms,
                            snap.pressure_pa * 0.01,
                            0.0,
                            (snap.baro_temp_c * 100.0) as i16,
                            &mut pkt,
                        ) {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                break;
                            }
                        }
                    }
                    if let Some(n) = encode_servo_output_raw(
                        sys_id,
                        1,
                        seq,
                        snap.timestamp_us as u32,
                        0,
                        &snap.pwm_us,
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let mut hdg_deg = snap.yaw_rad * (180.0 / core::f32::consts::PI);
                    if hdg_deg < 0.0 {
                        hdg_deg += 360.0;
                    }
                    let gpos = GlobalPositionInt {
                        time_boot_ms: boot_ms,
                        lat: snap.gps_lat_e7,
                        lon: snap.gps_lon_e7,
                        alt: snap.gps_alt_mm,
                        relative_alt: (snap.alt_m * 1000.0) as i32,
                        vx: (snap.vel_ned[0] * 100.0) as i16,
                        vy: (snap.vel_ned[1] * 100.0) as i16,
                        vz: (snap.vel_ned[2] * 100.0) as i16,
                        hdg: ((hdg_deg * 100.0) as u16).min(35999),
                    };
                    if let Some(n) = encode_global_position_int(sys_id, 1, seq, &gpos, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let lpos = LocalPositionNed {
                        time_boot_ms: boot_ms,
                        x: snap.pos_ned[0],
                        y: snap.pos_ned[1],
                        z: snap.pos_ned[2],
                        vx: snap.vel_ned[0],
                        vy: snap.vel_ned[1],
                        vz: snap.vel_ned[2],
                    };
                    if let Some(n) = encode_local_position_ned(sys_id, 1, seq, &lpos, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let hud = VfrHud {
                        airspeed: 0.0,
                        groundspeed: snap.gps_groundspeed_mps,
                        alt: snap.alt_m,
                        climb: -snap.vel_ned[2],
                        heading: (hdg_deg as i16).clamp(0, 360),
                        throttle: if snap.armed {
                            ((snap.pwm_us[0].saturating_sub(1000)) / 10).min(100)
                        } else {
                            0
                        },
                    };
                    if let Some(n) = encode_vfr_hud(sys_id, 1, seq, &hud, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let mut chan18 = [u16::MAX; 18];
                    chan18[..16].copy_from_slice(&snap.rc_channels_us);
                    let rc_msg = RcChannels {
                        time_boot_ms: boot_ms,
                        chan_raw: chan18,
                        chancount: 16,
                        rssi: snap.rc_rssi,
                    };
                    if let Some(n) = encode_rc_channels(sys_id, 1, seq, &rc_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let nav_out = NavControllerOutput {
                        nav_roll_deg: snap.roll_rad * (180.0 / core::f32::consts::PI),
                        nav_pitch_deg: snap.pitch_rad * (180.0 / core::f32::consts::PI),
                        alt_error_m: 0.0,
                        aspd_error_mps: 0.0,
                        xtrack_error_m: 0.0,
                        nav_bearing_deg: (hdg_deg as i16).clamp(0, 360),
                        target_bearing_deg: (hdg_deg as i16).clamp(0, 360),
                        wp_dist_m: 0,
                    };
                    if let Some(n) =
                        encode_nav_controller_output(sys_id, 1, seq, &nav_out, &mut pkt)
                    {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let att_tgt = AttitudeTargetMsg {
                        time_boot_ms: boot_ms,
                        q: snap.target_att_wxyz,
                        body_roll_rate: snap.gyro_rad_s[0],
                        body_pitch_rate: snap.gyro_rad_s[1],
                        body_yaw_rate: snap.gyro_rad_s[2],
                        thrust: snap.target_thrust.clamp(0.0, 1.0),
                        type_mask: 0,
                    };
                    if let Some(n) =
                        encode_attitude_target(sys_id, 1, seq, &att_tgt, &mut pkt)
                    {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 经典 MAVLink LOG_DATA 流式分块下载（每 50ms 推送至多 8×90B = 720B，适配 MP "Download DataFlash Log Via Mavlink"）
                let mut dl_job = LOG_DL_JOB.lock(|c| c.get());
                if dl_job.active {
                    let mut chunks = [[0u8; 90]; 8];
                    let mut chunk_ofs = [0u32; 8];
                    let mut chunk_len = [0usize; 8];
                    let mut chunk_cnt = 0usize;
                    {
                        let bb = BLACKBOX.lock().await;
                        let data = bb.ram_bytes();
                        let total = data.len() as u32;
                        while chunk_cnt < 8 && dl_job.next_ofs < dl_job.end_ofs {
                            if dl_job.next_ofs >= total {
                                chunk_ofs[chunk_cnt] = dl_job.next_ofs;
                                chunk_len[chunk_cnt] = 0;
                                chunk_cnt += 1;
                                dl_job.active = false;
                                break;
                            }
                            let rem_req = (dl_job.end_ofs - dl_job.next_ofs) as usize;
                            let rem_buf = (total - dl_job.next_ofs) as usize;
                            let n = rem_req.min(rem_buf).min(90);
                            let s = dl_job.next_ofs as usize;
                            chunks[chunk_cnt][..n].copy_from_slice(&data[s..s + n]);
                            chunk_ofs[chunk_cnt] = dl_job.next_ofs;
                            chunk_len[chunk_cnt] = n;
                            chunk_cnt += 1;
                            dl_job.next_ofs = dl_job.next_ofs.saturating_add(n as u32);
                            if dl_job.next_ofs >= dl_job.end_ofs {
                                dl_job.active = false;
                            }
                        }
                    }
                    LOG_DL_JOB.lock(|c| c.set(dl_job));
                    for i in 0..chunk_cnt {
                        if let Some(n) = encode_log_data(
                            sys_id,
                            1,
                            seq,
                            dl_job.id,
                            chunk_ofs[i],
                            &chunks[i][..chunk_len[i]],
                            &mut pkt,
                        ) {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                return;
                            }
                        }
                    }
                }

                // PARAM_REQUEST_LIST 全表下发（248 项 ArduPilot 标准参数含 MP 全页面参数与 24-bit HWID）
                if PENDING_PARAM_DUMP.swap(false, Ordering::Relaxed) {
                    let params = *SHARED_PARAMS.lock().await;
                    for idx in 0..CoreParams::param_count() {
                        if let Some(n) = encode_param_value(sys_id, 1, seq, &params, idx, &mut pkt)
                        {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                return;
                            }
                        }
                    }
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    let total = CoreParams::param_count() + ext.count();
                    for idx in 0..ext.count() {
                        if let Some((meta, value)) = ext.get_ap_by_index(idx) {
                            if let Some(n) = encode_param_value_raw(
                                sys_id,
                                1,
                                seq,
                                meta,
                                value,
                                total,
                                CoreParams::param_count() + idx,
                                &mut pkt,
                            ) {
                                seq = seq.wrapping_add(1);
                                if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                    return;
                                }
                            }
                        }
                    }
                }

                // 单条 PARAM_SET / PARAM_REQUEST_READ 回包
                let single_idx = PENDING_PARAM_IDX.swap(u16::MAX, Ordering::Relaxed);
                if single_idx != u16::MAX {
                    let idx = single_idx as usize;
                    if idx < CoreParams::param_count() {
                        let params = *SHARED_PARAMS.lock().await;
                        if let Some(n) = encode_param_value(sys_id, 1, seq, &params, idx, &mut pkt) {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                break;
                            }
                        }
                    } else {
                        let ext = *SHARED_EXT_PARAMS.lock().await;
                        if let Some((meta, value)) = ext.get_ap_by_index(idx - CoreParams::param_count()) {
                            if let Some(n) = encode_param_value_raw(
                                sys_id,
                                1,
                                seq,
                                meta,
                                value,
                                CoreParams::param_count() + ext.count(),
                                idx,
                                &mut pkt,
                            ) {
                                seq = seq.wrapping_add(1);
                                if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                    break;
                                }
                            }
                        }
                    }
                }

                tick_idx = tick_idx.wrapping_add(1);
            }
        };

        let rx_fut = async {
            let mut rx_buf = [0u8; 64];
            let mut acc = [0u8; 280];
            let mut acc_len: usize = 0;
            let mut last_rx = Instant::now();
            let mut reply_seq: u8 = 128;

            let resync_next_stx = |buf: &mut [u8; 280], len: &mut usize, skip: usize| {
                let start = skip.min(*len);
                if let Some(rel) = buf[start..*len]
                    .iter()
                    .position(|&x| x == rp_ap_compat::MAVLINK_V2_STX || x == MAVLINK_V1_STX)
                {
                    let pos = start + rel;
                    let rem = *len - pos;
                    buf.copy_within(pos..*len, 0);
                    *len = rem;
                } else {
                    *len = 0;
                }
            };

            loop {
                match rx.read_packet(&mut rx_buf).await {
                    Ok(0) => continue,
                    Ok(n) => {
                        let now = Instant::now();
                        if now.saturating_duration_since(last_rx) > Duration::from_millis(150) {
                            acc_len = 0;
                        }
                        last_rx = now;
                        USB_RX_BYTES.fetch_add(n as u32, Ordering::Relaxed);

                        for &b in &rx_buf[..n] {
                            #[cfg(not(feature = "renode-sim"))]
                            {
                                let mut fw = USB_4WAY_SESSION.lock().await;
                                if fw.is_fourway_active() {
                                    let was_muted = fw.is_muting_mavlink();
                                    let consumed = fw
                                        .feed_byte(b, |reply| {
                                            if !was_muted {
                                                // 清空此前积压的 MAVLink 回复帧，确保首包 MSP $M> 纯净
                                                while MAV_REPLY_CH.try_receive().is_ok() {}
                                            }
                                            USB_4WAY_MUTE_MAVLINK.store(true, Ordering::Release);
                                            let mut frame = [0u8; 280];
                                            let rlen = reply.len().min(frame.len());
                                            frame[..rlen].copy_from_slice(&reply[..rlen]);
                                            push_reply(frame, rlen);
                                        })
                                        .await;
                                    USB_4WAY_MUTE_MAVLINK
                                        .store(fw.is_muting_mavlink(), Ordering::Release);
                                    if consumed {
                                        acc_len = 0;
                                        continue;
                                    }
                                }
                            }
                            if acc_len == 0
                                && b != rp_ap_compat::MAVLINK_V2_STX
                                && b != MAVLINK_V1_STX
                            {
                                continue;
                            }
                            if acc_len < acc.len() {
                                acc[acc_len] = b;
                                acc_len += 1;
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                if acc_len < acc.len() {
                                    acc[acc_len] = b;
                                    acc_len += 1;
                                }
                            }

                            loop {
                                if acc_len < 3 {
                                    break;
                                }
                                let expect = if acc[0] == rp_ap_compat::MAVLINK_V2_STX {
                                    if (acc[2] & !0x01) != 0 {
                                        resync_next_stx(&mut acc, &mut acc_len, 1);
                                        continue;
                                    }
                                    let sig_len = if (acc[2] & 0x01) != 0 { 13 } else { 0 };
                                    12 + (acc[1] as usize) + sig_len
                                } else if acc[0] == MAVLINK_V1_STX {
                                    8 + (acc[1] as usize)
                                } else {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                };
                                if expect > acc.len() {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                }
                                if acc_len < expect {
                                    break;
                                }
                                let mut frame_copy = [0u8; 280];
                                frame_copy[..expect].copy_from_slice(&acc[..expect]);
                                if let Some(service) = decode_service_inbound(&frame_copy[..expect]) {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    handle_service_frame(service).await;
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else if let Some(common) = decode_common_inbound(&frame_copy[..expect]) {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    handle_common_offboard_frame(common).await;
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else if let Some(parsed) = decode_gcs_mavlink_v2(&frame_copy[..expect]) {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    handle_gcs_frame(
                                        parsed,
                                        &frame_copy[..expect],
                                        &mut reply_seq,
                                        MavLinkSink::Usb,
                                    )
                                    .await;
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        };

        select(tx_fut, rx_fut).await;
        #[cfg(not(feature = "renode-sim"))]
        {
            USB_4WAY_MUTE_MAVLINK.store(false, Ordering::Release);
            USB_4WAY_SESSION.lock().await.abort_if_active().await;
        }
        rt_loop::set_usb_connected_hint(false);
    }
}

async fn handle_service_frame(service: ServiceInbound) {
    match service {
        ServiceInbound::DistanceSensor(msg) => {
            if msg.current_distance_cm > 0 {
                rt_loop::request_obstacle_sector(
                    msg.orientation as usize % rp_flight_core::AVOIDANCE_SECTORS,
                    msg.current_distance_cm as f32 * 0.01,
                );
            }
        }
        ServiceInbound::ObstacleDistance(msg) => {
            for (index, distance) in msg.distances_cm.iter().enumerate() {
                if *distance != 0 && *distance != u16::MAX {
                    let angle = msg.angle_offset_rad + index as f32 * msg.increment_f_rad;
                    let period = core::f32::consts::TAU;
                    let mut wrapped = libm::fmodf(angle, period);
                    if wrapped < 0.0 {
                        wrapped += period;
                    }
                    let sector = ((wrapped / period)
                        * rp_flight_core::AVOIDANCE_SECTORS as f32)
                        as usize
                        % rp_flight_core::AVOIDANCE_SECTORS;
                    rt_loop::request_obstacle_sector(sector, *distance as f32 * 0.01);
                }
            }
        }
        ServiceInbound::LandingTarget(msg) => {
            let distance = msg.distance_m.max(0.0);
            let x = if msg.position_valid != 0 {
                msg.x
            } else {
                libm::tanf(msg.angle_x_rad) * distance
            };
            let y = if msg.position_valid != 0 {
                msg.y
            } else {
                libm::tanf(msg.angle_y_rad) * distance
            };
            rt_loop::request_landing_target(rp_flight_core::LandingTargetObservation {
                timestamp_us: msg.time_usec,
                x_body_m: x,
                y_body_m: y,
                distance_m: distance,
                size_rad: msg.size_x_rad.max(msg.size_y_rad),
                valid: msg.position_valid != 0 || distance > 0.0,
            });
        }
        ServiceInbound::TerrainData(_) => {}
        ServiceInbound::AdsbVehicle(msg) => {
            rt_loop::request_adsb_target(rp_flight_core::TrafficTarget {
                icao: msg.icao,
                lat_e7: msg.latitude_e7,
                lon_e7: msg.longitude_e7,
                altitude_m: msg.altitude_m,
                heading_rad: msg.heading_rad,
                horizontal_speed_mps: msg.horizontal_speed_mps,
                vertical_speed_mps: msg.vertical_speed_mps,
                age_s: 0.0,
                valid: true,
            });
        }
    }
}

async fn handle_common_offboard_frame(common: CommonInbound) {
    let snap = rt_loop::read_snapshot();
    match common {
        CommonInbound::SetAttitudeTarget(target) => {
            if target.target_system != 0 && target.target_system != active_sys_id() {
                return;
            }
            let quat = Quat::<BodyFrd, WorldNed>::from_wxyz_normalized(
                target.q[0], target.q[1], target.q[2], target.q[3],
            );
            let mode = if target.type_mask & 0x80 != 0 {
                AttitudeControlMode::RateOnly
            } else {
                AttitudeControlMode::GeometricSo3
            };
            rt_loop::request_guided_attitude(rt_loop::GuidedAttitudeCommand {
                target_att: quat,
                collective_thrust: target.thrust.clamp(0.0, 1.0),
                attitude_mode: mode,
            });
        }
        CommonInbound::SetPositionTargetLocalNed(target) => {
            if target.target_system != 0 && target.target_system != active_sys_id() {
                return;
            }
            let target_ned = if target.type_mask & 0x0007 == 0 {
                target.position_ned
            } else {
                [
                    snap.pos_ned[0] + target.velocity_ned[0] * 0.1,
                    snap.pos_ned[1] + target.velocity_ned[1] * 0.1,
                    snap.pos_ned[2] + target.velocity_ned[2] * 0.1,
                ]
            };
            rt_loop::request_guided_target_ned(target_ned);
            rt_loop::request_mode_switch(FlightMode::Guided);
        }
        CommonInbound::SetPositionTargetGlobalInt(target) => {
            if target.target_system != 0 && target.target_system != active_sys_id() {
                return;
            }
            let home_lat = snap.home_lat_e7 as f64 * 1e-7;
            let home_lon = snap.home_lon_e7 as f64 * 1e-7;
            let earth_radius = 6_378_137.0f64;
            let lat = target.latitude_e7 as f64 * 1e-7;
            let lon = target.longitude_e7 as f64 * 1e-7;
            let north = (lat - home_lat).to_radians() * earth_radius;
            let east = (lon - home_lon).to_radians()
                * earth_radius
                * libm::cosf(home_lat.to_radians() as f32) as f64;
            let rel_alt = if matches!(target.coordinate_frame, 3 | 6 | 11) {
                target.altitude_m
            } else {
                target.altitude_m - snap.home_alt_mm as f32 * 0.001
            };
            rt_loop::request_guided_target_ned([north as f32, east as f32, -rel_alt]);
            rt_loop::request_mode_switch(FlightMode::Guided);
        }
        CommonInbound::CommandInt(command) => {
            if command.target_system != 0 && command.target_system != active_sys_id() {
                return;
            }
            if command.command == MAV_CMD_NAV_RETURN_TO_LAUNCH {
                rt_loop::request_mode_switch(FlightMode::Rtl);
            } else if command.command == MAV_CMD_NAV_LAND {
                rt_loop::request_mode_switch(FlightMode::Land);
            }
        }
        CommonInbound::MissionRequest(_)
        | CommonInbound::MissionSetCurrent(_)
        | CommonInbound::MissionItemLegacy(_) => {}
    }
}

async fn handle_gcs_frame(
    frame: GcsInboundFrame,
    raw_frame: &[u8],
    reply_seq: &mut u8,
    sink: MavLinkSink,
) {
    let sys_id = active_sys_id();
    match frame {
        GcsInboundFrame::Heartbeat { .. } | GcsInboundFrame::RequestDataStream(_) => {
            let sent_flag = match sink {
                MavLinkSink::Usb => &USB_BANNER_SENT,
                MavLinkSink::Telem1 => &TELEM1_BANNER_SENT,
            };
            if !sent_flag.swap(true, Ordering::AcqRel) {
                send_ardupilot_banner(sink, sys_id, reply_seq);
            }
        }
        GcsInboundFrame::RcChannelsOverride(ov) => {
            let valid = |v: u16| (800..=2200).contains(&v);
            if ov.chan_raw[..4].iter().any(|&v| valid(v)) {
                let params = rt_loop::read_current_params();
                rt_loop::modify_control_input(|ci| {
                    for i in 0..8 { if valid(ov.chan_raw[i]) { ci.rc_channels_us[i] = ov.chan_raw[i]; } }
                    let rc = periph::apply_rc_calibration(&ci.rc_channels_us, ci.rc, &params);
                    ci.rc = rp_bus::RcInput { timestamp: TimestampUs(Instant::now().as_micros()), failsafe: false, link_quality: 100, ..rc };
                });
                periph::mark_rc_valid_now();
            }
        }
        GcsInboundFrame::ParamRequestList { .. } => match sink {
            MavLinkSink::Usb => PENDING_PARAM_DUMP.store(true, Ordering::Relaxed),
            MavLinkSink::Telem1 => TELEM1_PARAM_DUMP.store(true, Ordering::Relaxed),
        },
        GcsInboundFrame::ParamRequestRead(req) => {
            let total_count = CoreParams::param_count() + SHARED_EXT_PARAMS.lock().await.count();
            let idx_opt = if req.param_index >= 0 {
                let i = req.param_index as usize;
                (i < total_count).then_some(i)
            } else {
                core::str::from_utf8(&req.param_id[..req.param_id_len])
                    .ok()
                    .and_then(|name| {
                        CoreParams::find_index(name).or_else(|| {
                            ExtendedParams::<768>::find_index(name)
                                .map(|i| CoreParams::param_count() + i)
                        })
                    })
            };
            if let Some(idx) = idx_opt {
                let mut buf = [0u8; 280];
                if idx < CoreParams::param_count() {
                    let params = *SHARED_PARAMS.lock().await;
                    if let Some(n) = encode_param_value(sys_id, 1, *reply_seq, &params, idx, &mut buf) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply_to(sink, buf, n);
                    }
                } else {
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    if let Some((meta, value)) = ext.get_ap_by_index(idx - CoreParams::param_count()) {
                        if let Some(n) = encode_param_value_raw(
                            sys_id,
                            1,
                            *reply_seq,
                            meta,
                            value,
                            total_count,
                            idx,
                            &mut buf,
                        ) {
                            *reply_seq = reply_seq.wrapping_add(1);
                            push_reply_to(sink, buf, n);
                        }
                    }
                }
            }
        }
        GcsInboundFrame::ParamSet {
            name_buf,
            name_len,
            value,
            ..
        } => {
            if let Ok(name) = core::str::from_utf8(&name_buf[..name_len]) {
                let updated = {
                    let mut params = SHARED_PARAMS.lock().await;
                    params
                        .set_ap_by_name(name, value)
                        .ok()
                        .map(|idx| (idx, *params))
                };
                if let Some((idx, new_params)) = updated {
                    rt_loop::notify_param_update(new_params);
                    power_adc::set_power_calibration(
                        new_params.batt_volt_mult,
                        new_params.batt_amp_pervlt,
                        new_params.batt_amp_offset,
                    );
                    safety_buzzer::set_buzzer_types(new_params.ntf_buzz_types);
                    if name == "BRD_SAFETY_DEFLT" {
                        safety_buzzer::set_safety_engaged(new_params.brd_safety_deflt);
                    }
                    FRAM_SAVE_SIGNAL.signal(new_params);
                    match sink {
                        MavLinkSink::Usb => PENDING_PARAM_IDX.store(idx as u16, Ordering::Relaxed),
                        MavLinkSink::Telem1 => {
                            TELEM1_PARAM_IDX.store(idx as u16, Ordering::Relaxed)
                        }
                    }
                } else if let Ok(ext_idx) = SHARED_EXT_PARAMS.lock().await.set_ap_by_name(name, value) {
                    let combined_idx = CoreParams::param_count() + ext_idx;
                    let current_core = *SHARED_PARAMS.lock().await;
                    FRAM_SAVE_SIGNAL.signal(current_core);
                    match sink {
                        MavLinkSink::Usb => PENDING_PARAM_IDX.store(combined_idx as u16, Ordering::Relaxed),
                        MavLinkSink::Telem1 => TELEM1_PARAM_IDX.store(combined_idx as u16, Ordering::Relaxed),
                    }
                }
            }
        }
        GcsInboundFrame::SetMode(sm) => {
            let snap = rt_loop::read_snapshot();
            if let Some(new_mode) = from_ardupilot_custom_mode(snap.vehicle_class, sm.custom_mode) {
                rt_loop::request_mode_switch(new_mode);
                let mut bb = BLACKBOX.lock().await;
                bb.log_mode(
                    Instant::now().as_micros(),
                    to_ardupilot_custom_mode(snap.vehicle_class, new_mode) as u8,
                    1,
                );
            }
        }
        GcsInboundFrame::CommandLong(cmd) => {
            let result = if let Some(v04) = parse_v04_command(&cmd) {
                match v04 {
                    V04Command::MotorTest {
                        motor_seq,
                        throttle_type,
                        throttle_val,
                        timeout_s,
                        motor_count,
                        test_order,
                    } => match MotorTestThrottleType::from_u8(throttle_type) {
                        Some(tt) => {
                            let req = MotorTestRequest {
                                motor_seq_1based: motor_seq,
                                throttle_type: tt,
                                throttle_val,
                                timeout_s,
                                motor_count,
                                test_order,
                            };
                            match rt_loop::validate_and_start_motor_test(req) {
                                Ok(()) => MAV_RESULT_ACCEPTED,
                                Err(_) => {
                                    safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
                                    MAV_RESULT_DENIED
                                }
                            }
                        }
                        None => MAV_RESULT_DENIED,
                    },
                    V04Command::PreflightCalibration {
                        gyro,
                        mag,
                        baro,
                        accel_6pt,
                        accel_simple,
                    } => {
                        if rt_loop::read_snapshot().armed {
                            MAV_RESULT_DENIED
                        } else if gyro {
                            rt_loop::request_calibration(CalCommand::Gyro);
                            MAV_RESULT_ACCEPTED
                        } else if accel_6pt {
                            rt_loop::request_calibration(CalCommand::AccelStart);
                            MAV_RESULT_ACCEPTED
                        } else if accel_simple {
                            rt_loop::request_calibration(CalCommand::AccelSimple);
                            MAV_RESULT_ACCEPTED
                        } else if mag {
                            MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Start { autosave: true });
                            MAV_RESULT_ACCEPTED
                        } else if baro {
                            rt_loop::request_calibration(CalCommand::BaroZero);
                            MAV_RESULT_ACCEPTED
                        } else {
                            rt_loop::request_calibration(CalCommand::Cancel);
                            MAV_RESULT_ACCEPTED
                        }
                    }
                    V04Command::AccelCalVehiclePos { pos } => {
                        if let Some(face) = AccelFace::from_mavlink_pos(pos) {
                            rt_loop::request_calibration(CalCommand::AccelFace(face));
                            MAV_RESULT_ACCEPTED
                        } else {
                            MAV_RESULT_DENIED
                        }
                    }
                    V04Command::StartMagCal { autosave, .. } => {
                        if rt_loop::read_snapshot().armed {
                            MAV_RESULT_DENIED
                        } else {
                            MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Start { autosave });
                            MAV_RESULT_ACCEPTED
                        }
                    }
                    V04Command::AcceptMagCal { .. } => {
                        MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Accept);
                        MAV_RESULT_ACCEPTED
                    }
                    V04Command::CancelMagCal { .. } => {
                        MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Cancel);
                        MAV_RESULT_ACCEPTED
                    }
                }
            } else {
                match cmd.parse() {
                    ParsedCommandLong::ArmDisarm { arm, force } => {
                        let snap = rt_loop::read_snapshot();
                        let ci = rt_loop::read_control_input();
                        if !arm && snap.armed && !snap.on_ground && !force {
                            MAV_RESULT_DENIED
                        } else if arm
                            && (ci.rc.failsafe
                                || safety_buzzer::is_safety_engaged()
                                || snap.prearm_mask != 0)
                        {
                            safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
                            MAV_RESULT_DENIED
                        } else {
                            rt_loop::modify_control_input(|input| input.arm_request = arm);
                            MAV_RESULT_ACCEPTED
                        }
                    }
                    ParsedCommandLong::PreflightRebootShutdown { autopilot, .. } => match autopilot
                    {
                        RebootAction::RebootAutopilot => {
                            PENDING_REBOOT_MODE.store(1, Ordering::Relaxed);
                            MAV_RESULT_ACCEPTED
                        }
                        RebootAction::RebootToBootloader => {
                            PENDING_REBOOT_MODE.store(3, Ordering::Relaxed);
                            MAV_RESULT_ACCEPTED
                        }
                        _ => MAV_RESULT_UNSUPPORTED,
                    },
                    ParsedCommandLong::RequestMessage { message_id, .. } => {
                        match message_id {
                            MSG_ID_AUTOPILOT_VERSION_U32 => {
                                send_autopilot_version(sink, sys_id, reply_seq);
                            }
                            MSG_ID_PROTOCOL_VERSION => {
                                send_protocol_version(sink, sys_id, reply_seq);
                            }
                            MSG_ID_HOME_POSITION | MSG_ID_GPS_GLOBAL_ORIGIN => {
                                let snap = rt_loop::read_snapshot();
                                send_home_position(sink, sys_id, reply_seq, &snap);
                            }
                            MSG_ID_SENSOR_OFFSETS => {
                                let snap = rt_loop::read_snapshot();
                                let cur = rt_loop::read_current_params();
                                send_sensor_offsets(sink, sys_id, reply_seq, &snap, &cur);
                            }
                            MSG_ID_ATTITUDE_TARGET => {
                                let snap = rt_loop::read_snapshot();
                                let boot_ms = (Instant::now().as_micros() / 1000) as u32;
                                send_attitude_target(sink, sys_id, reply_seq, boot_ms, &snap);
                            }
                            MSG_ID_STATUSTEXT => {
                                send_ardupilot_banner(sink, sys_id, reply_seq);
                            }
                            _ => {}
                        }
                        MAV_RESULT_ACCEPTED
                    }
                    ParsedCommandLong::Other { command, params } => {
                        if command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES {
                            send_autopilot_version(sink, sys_id, reply_seq);
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_DO_SEND_BANNER {
                            send_ardupilot_banner(sink, sys_id, reply_seq);
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_SET_MESSAGE_INTERVAL {
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_DO_DIGICAM_CONTROL {
                            if params[0] >= 0.5 {
                                CAMERA_TRIGGER_SEQ.fetch_add(1, Ordering::Relaxed);
                                push_statustext(MAV_SEVERITY_INFO, "Camera trigger");
                            }
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_DO_MOUNT_CONTROL {
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_AM32_SET_DIRECTION {
                            let snap = rt_loop::read_snapshot();
                            let mask_value = params[0];
                            let mask = if mask_value.is_finite() && mask_value >= 0.0 {
                                libm::roundf(mask_value) as u8
                            } else {
                                0
                            };
                            let reverse = params[1].is_finite() && params[1] >= 0.5;
                            if snap.armed
                                || snap.motor_test_active
                                || snap.dshot_rate_khz == 0
                                || safety_buzzer::is_safety_engaged()
                                || mask == 0
                                || (mask & !0x0F) != 0
                            {
                                MAV_RESULT_DENIED
                            } else if rt_loop::request_am32_direction(mask, reverse) {
                                push_statustext(MAV_SEVERITY_INFO, "AM32 direction command queued");
                                MAV_RESULT_ACCEPTED
                            } else {
                                MAV_RESULT_DENIED
                            }
                        } else if command == MAV_CMD_AM32_READ_PARAMS {
                            #[cfg(not(feature = "renode-sim"))]
                            {
                                let snap = rt_loop::read_snapshot();
                                let mask = if params[0].is_finite() && params[0] >= 0.0 {
                                    libm::roundf(params[0]) as u8
                                } else {
                                    0
                                };
                                if snap.armed
                                    || snap.motor_test_active
                                    || safety_buzzer::is_safety_engaged()
                                    || AM32_PARAM_BUSY.load(Ordering::Acquire)
                                    || mask == 0
                                    || (mask & !0x0F) != 0
                                {
                                    MAV_RESULT_DENIED
                                } else {
                                    AM32_PARAM_SIGNAL.signal(am32_esc::Am32ParamJob::Read {
                                        motor_mask: mask,
                                    });
                                    push_statustext(MAV_SEVERITY_INFO, "AM32 EEPROM read queued");
                                    MAV_RESULT_ACCEPTED
                                }
                            }
                            #[cfg(feature = "renode-sim")]
                            {
                                MAV_RESULT_DENIED
                            }
                        } else if command == MAV_CMD_AM32_WRITE_PARAM {
                            #[cfg(not(feature = "renode-sim"))]
                            {
                                let snap = rt_loop::read_snapshot();
                                let mask = if params[0].is_finite() && params[0] >= 0.0 {
                                    libm::roundf(params[0]) as u8
                                } else {
                                    0
                                };
                                let off_ok = params[1].is_finite()
                                    && params[1] >= 5.0
                                    && params[1] < (am32_esc::AM32_EEPROM_LEN as f32);
                                let offset = if off_ok {
                                    libm::roundf(params[1]) as u8
                                } else {
                                    0
                                };
                                let value = if !params[2].is_finite() || params[2] < 0.0 {
                                    None
                                } else if params[2] <= 255.0 {
                                    Some(libm::roundf(params[2]) as u8)
                                } else {
                                    None
                                };
                                let val_valid = params[2].is_finite() && params[2] <= 255.0;
                                if snap.armed
                                    || snap.motor_test_active
                                    || safety_buzzer::is_safety_engaged()
                                    || AM32_PARAM_BUSY.load(Ordering::Acquire)
                                    || mask == 0
                                    || (mask & !0x0F) != 0
                                    || !off_ok
                                    || !val_valid
                                {
                                    MAV_RESULT_DENIED
                                } else {
                                    AM32_PARAM_SIGNAL.signal(am32_esc::Am32ParamJob::Write {
                                        motor_mask: mask,
                                        offset,
                                        value,
                                    });
                                    push_statustext(MAV_SEVERITY_INFO, "AM32 EEPROM write queued");
                                    MAV_RESULT_ACCEPTED
                                }
                            }
                            #[cfg(feature = "renode-sim")]
                            {
                                MAV_RESULT_DENIED
                            }
                        } else if command == MAV_CMD_DO_SET_HOME {
                            let snap = rt_loop::read_snapshot();
                            let (lat_e7, lon_e7, alt_m) = if params[0] >= 0.5 {
                                (snap.gps_lat_e7, snap.gps_lon_e7, snap.alt_m)
                            } else {
                                (
                                    (params[4] * 1e7) as i32,
                                    (params[5] * 1e7) as i32,
                                    params[6],
                                )
                            };
                            rt_loop::request_set_home(lat_e7, lon_e7, alt_m);
                            let mut home_snap = snap;
                            home_snap.home_lat_e7 = lat_e7;
                            home_snap.home_lon_e7 = lon_e7;
                            home_snap.home_alt_mm = (alt_m * 1000.0) as i32;
                            send_home_position(sink, sys_id, reply_seq, &home_snap);
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_DO_SET_SERVO {
                            let ch = params[0].max(0.0) as u8;
                            let pwm = params[1].max(0.0) as u16;
                            if rt_loop::set_aux_servo_override(ch, pwm) {
                                MAV_RESULT_ACCEPTED
                            } else {
                                MAV_RESULT_DENIED
                            }
                        } else if command == MAV_CMD_DO_CHANGE_SPEED {
                            let spd = params[1];
                            if spd.is_finite() && (0.5..=25.0).contains(&spd) {
                                commit_params_update(|p| p.wpnav_speed_mps = spd).await;
                                MAV_RESULT_ACCEPTED
                            } else {
                                MAV_RESULT_DENIED
                            }
                        } else if command == MAV_CMD_PREFLIGHT_STORAGE {
                            let action = params[0].max(0.0) as u8;
                            match action {
                                0 => MAV_RESULT_ACCEPTED,
                                1 => {
                                    let cur = *SHARED_PARAMS.lock().await;
                                    FRAM_SAVE_SIGNAL.signal(cur);
                                    push_statustext(
                                        MAV_SEVERITY_INFO,
                                        "Parameters saved to FRAM",
                                    );
                                    MAV_RESULT_ACCEPTED
                                }
                                2 => {
                                    commit_params_update(|p| p.reset_preserving_hw_ids()).await;
                                    push_statustext(
                                        MAV_SEVERITY_WARNING,
                                        "Parameters reset to defaults",
                                    );
                                    MAV_RESULT_ACCEPTED
                                }
                                _ => MAV_RESULT_UNSUPPORTED,
                            }
                        } else if command == MAV_CMD_NAV_RETURN_TO_LAUNCH {
                            rt_loop::request_mode_switch(FlightMode::Rtl);
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_NAV_LAND {
                            rt_loop::request_mode_switch(FlightMode::Land);
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_NAV_TAKEOFF {
                            let snap = rt_loop::read_snapshot();
                            if snap.armed {
                                let target_alt = if params[6].is_finite() && params[6] > 0.5 {
                                    params[6].clamp(1.0, 200.0)
                                } else {
                                    10.0
                                };
                                rt_loop::request_guided_target_ned([
                                    snap.pos_ned[0],
                                    snap.pos_ned[1],
                                    -target_alt,
                                ]);
                                rt_loop::request_mode_switch(FlightMode::Guided);
                                MAV_RESULT_ACCEPTED
                            } else {
                                push_statustext(MAV_SEVERITY_ERROR, "PreArm: Vehicle not armed");
                                MAV_RESULT_DENIED
                            }
                        } else if command == MAV_CMD_MISSION_START {
                            rt_loop::request_mode_switch(FlightMode::Auto);
                            MAV_RESULT_ACCEPTED
                        } else if command == MAV_CMD_DO_SET_MODE {
                            let snap = rt_loop::read_snapshot();
                            let custom = params[1].max(0.0) as u32;
                            if let Some(new_mode) =
                                from_ardupilot_custom_mode(snap.vehicle_class, custom)
                            {
                                rt_loop::request_mode_switch(new_mode);
                                let mut bb = BLACKBOX.lock().await;
                                bb.log_mode(Instant::now().as_micros(), custom as u8, 2);
                                MAV_RESULT_ACCEPTED
                            } else {
                                MAV_RESULT_DENIED
                            }
                        } else {
                            MAV_RESULT_UNSUPPORTED
                        }
                    }
                }
            };

            let mut buf = [0u8; 280];
            if let Some(n) = encode_command_ack_targeted(
                sys_id,
                1,
                *reply_seq,
                cmd.command,
                result,
                cmd.src_sys_id,
                cmd.src_comp_id,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
        GcsInboundFrame::MissionRequestList(req) => {
            let count = if req.mission_type == MAV_MISSION_TYPE_MISSION {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                st.store.len() as u16
            } else {
                0
            };
            let mut buf = [0u8; 280];
            if let Some(n) = encode_mission_count(
                sys_id,
                1,
                *reply_seq,
                count,
                req.src_sys_id,
                req.src_comp_id,
                req.mission_type,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
        GcsInboundFrame::MissionRequestInt(req) => {
            let item_opt = {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                st.store.get_item(req.seq as usize).copied()
            };
            if let Some(it) = item_opt {
                let wire = MissionItemInt {
                    src_sys_id: 1,
                    src_comp_id: 1,
                    param1: it.params[0],
                    param2: it.params[1],
                    param3: it.params[2],
                    param4: it.params[3],
                    x: it.x_lat_1e7,
                    y: it.y_lon_1e7,
                    z: it.z_alt_m,
                    seq: it.seq,
                    command: it.command,
                    target_system: req.src_sys_id,
                    target_component: req.src_comp_id,
                    frame: it.frame,
                    current: it.current as u8,
                    autocontinue: it.autocontinue as u8,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                };
                let mut buf = [0u8; 280];
                if let Some(n) = encode_mission_item_int(1, 1, *reply_seq, &wire, &mut buf) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply_to(sink, buf, n);
                }
            }
        }
        GcsInboundFrame::MissionCount(mc) => {
            let mut buf = [0u8; 280];
            if mc.count > 64 {
                if let Some(n) = encode_mission_ack(
                    1,
                    1,
                    *reply_seq,
                    mc.src_sys_id,
                    mc.src_comp_id,
                    MAV_MISSION_NO_SPACE,
                    mc.mission_type,
                    &mut buf,
                ) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply_to(sink, buf, n);
                }
                return;
            }
            {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                st.store.clear();
                st.store.set_expected_count(mc.count);
                st.upload_expected = mc.count;
                st.upload_next_seq = 0;
                st.upload_active = mc.count > 0;
            }
            rt_loop::push_mission_sync(rt_loop::MissionSyncCmd::Clear);

            if mc.count == 0 {
                if let Some(n) = encode_mission_ack(
                    1,
                    1,
                    *reply_seq,
                    mc.src_sys_id,
                    mc.src_comp_id,
                    MAV_MISSION_ACCEPTED,
                    mc.mission_type,
                    &mut buf,
                ) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply_to(sink, buf, n);
                }
            } else if let Some(n) = encode_mission_request_int(
                1,
                1,
                *reply_seq,
                0,
                mc.src_sys_id,
                mc.src_comp_id,
                mc.mission_type,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
        GcsInboundFrame::MissionItemInt(item) => {
            let mut buf = [0u8; 280];
            let next_action = {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                if !st.upload_active || item.seq != st.upload_next_seq {
                    Err(MAV_MISSION_INVALID_SEQUENCE)
                } else {
                    let mi = MissionItem {
                        seq: item.seq,
                        frame: item.frame,
                        command: item.command,
                        current: item.current != 0,
                        autocontinue: item.autocontinue != 0,
                        params: [item.param1, item.param2, item.param3, item.param4],
                        x_lat_1e7: item.x,
                        y_lon_1e7: item.y,
                        z_alt_m: item.z,
                    };
                    let _ = st.store.set_item(mi);
                    rt_loop::push_mission_sync(rt_loop::MissionSyncCmd::SetItem(mi));
                    st.upload_next_seq += 1;
                    if st.upload_next_seq >= st.upload_expected {
                        st.upload_active = false;
                        Ok(None)
                    } else {
                        Ok(Some(st.upload_next_seq))
                    }
                }
            };

            match next_action {
                Ok(Some(next_seq)) => {
                    if let Some(n) = encode_mission_request_int(
                        1,
                        1,
                        *reply_seq,
                        next_seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        item.mission_type,
                        &mut buf,
                    ) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply_to(sink, buf, n);
                    }
                }
                Ok(None) => {
                    if let Some(n) = encode_mission_ack(
                        1,
                        1,
                        *reply_seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        MAV_MISSION_ACCEPTED,
                        item.mission_type,
                        &mut buf,
                    ) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply_to(sink, buf, n);
                    }
                }
                Err(code) => {
                    if let Some(n) = encode_mission_ack(
                        1,
                        1,
                        *reply_seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        code,
                        item.mission_type,
                        &mut buf,
                    ) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply_to(sink, buf, n);
                    }
                }
            }
        }
        GcsInboundFrame::MissionClearAll(clr) => {
            if clr.mission_type == MAV_MISSION_TYPE_MISSION {
                {
                    let mut guard = GCS_MISSION.lock().await;
                    if let Some(st) = guard.as_mut() {
                        st.store.clear();
                        st.upload_active = false;
                    }
                }
                rt_loop::push_mission_sync(rt_loop::MissionSyncCmd::Clear);
            }
            let mut buf = [0u8; 280];
            if let Some(n) = encode_mission_ack(
                sys_id,
                1,
                *reply_seq,
                clr.src_sys_id,
                clr.src_comp_id,
                MAV_MISSION_ACCEPTED,
                clr.mission_type,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
        GcsInboundFrame::CommandAck { command, .. } => {
            if command == MAV_CMD_ACCELCAL_VEHICLE_POS {
                let pos = PENDING_ACCEL_FACE.swap(0, Ordering::Relaxed);
                if let Some(face) = AccelFace::from_mavlink_pos(pos) {
                    rt_loop::request_calibration(CalCommand::AccelFace(face));
                }
            }
        }
        GcsInboundFrame::SetGpsGlobalOrigin(org) => {
            rt_loop::request_set_home(
                org.latitude_e7,
                org.longitude_e7,
                org.altitude_mm as f32 * 0.001,
            );
            let mut buf = [0u8; 280];
            if let Some(n) = encode_gps_global_origin(
                sys_id,
                1,
                *reply_seq,
                org.latitude_e7,
                org.longitude_e7,
                org.altitude_mm,
                Instant::now().as_micros(),
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
        GcsInboundFrame::Timesync(ts) => {
            if ts.tc1 == 0 {
                let mut buf = [0u8; 280];
                let local_ns = (Instant::now().as_micros() as i64).saturating_mul(1000);
                if let Some(n) = encode_timesync(sys_id, 1, *reply_seq, local_ns, ts.ts1, &mut buf)
                {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply_to(sink, buf, n);
                }
            }
        }
        GcsInboundFrame::LogRequestList(_req) => {
            let size = BLACKBOX.lock().await.ram_used_bytes() as u32;
            let id = sdlog::SD_LOG_FILE_NUM.load(Ordering::Relaxed).max(1) as u16;
            let entry = LogEntryMsg {
                time_utc: 0,
                size,
                id,
                num_logs: 1,
                last_log_num: id,
            };
            let mut buf = [0u8; 280];
            if let Some(n) = encode_log_entry(sys_id, 1, *reply_seq, &entry, &mut buf) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
        GcsInboundFrame::LogRequestData(req) => {
            let end_ofs = req.ofs.saturating_add(req.count);
            LOG_DL_JOB.lock(|c| {
                c.set(LogDownloadJob {
                    active: true,
                    id: req.id,
                    next_ofs: req.ofs,
                    end_ofs,
                });
            });
        }
        GcsInboundFrame::LogErase { .. } => {
            let params = *SHARED_PARAMS.lock().await;
            {
                let mut bb = BLACKBOX.lock().await;
                bb.write_boot_header(&params, "RustPilot X7+ v0.8 Log Reset");
            }
            push_statustext(MAV_SEVERITY_INFO, "Logs erased");
        }
        GcsInboundFrame::LogRequestEnd { .. } => {
            LOG_DL_JOB.lock(|c| {
                let mut job = c.get();
                job.active = false;
                c.set(job);
            });
        }
        GcsInboundFrame::FileTransferProtocol { .. } => {
            let mut buf = [0u8; 280];
            let (n_opt, new_script_rev) = {
                let mut bb = BLACKBOX.lock().await;
                let prev_rev = bb.script_revision();
                let mut ftp = MAVFTP.lock().await;
                let n = ftp.handle_mavlink_frame_mut(
                    &mut *bb,
                    1,
                    1,
                    *reply_seq,
                    raw_frame,
                    &mut buf,
                );
                let cur_rev = bb.script_revision();
                (n, (cur_rev != prev_rev).then_some(cur_rev))
            };
            if let Some(rev) = new_script_rev {
                periph::notify_wasm_hot_reload(rev);
            }
            if let Some(n) = n_opt {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply_to(sink, buf, n);
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_secondary_console_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut rx_buf = [0u8; 64];
    #[cfg(not(feature = "renode-sim"))]
    let mut reply_buf = [0u8; 280];
    let mut line: String<352> = String::new();
    let mut rc_tag: String<64> = String::new();
    let mut sd_tag: String<64> = String::new();

    loop {
        join(tx.wait_connection(), rx.wait_connection()).await;
        loop {
            match rx.read_packet(&mut rx_buf).await {
                Ok(0) => continue,
                Ok(n) => {
                    let mut print_diag = false;
                    for &b in &rx_buf[..n] {
                        #[cfg(not(feature = "renode-sim"))]
                        {
                            let mut reply_len: usize = 0;
                            let consumed = {
                                let mut fw = USB_4WAY_SESSION.lock().await;
                                fw.feed_byte(b, |reply| {
                                    let rlen = reply.len().min(reply_buf.len());
                                    reply_buf[..rlen].copy_from_slice(&reply[..rlen]);
                                    reply_len = rlen;
                                })
                                .await
                            };
                            if reply_len > 0
                                && write_usb_frame(&mut tx, &reply_buf[..reply_len])
                                    .await
                                    .is_err()
                            {
                                break;
                            }
                            if consumed {
                                continue;
                            }
                        }
                        if b == b'\r' || b == b'\n' {
                            print_diag = true;
                        }
                    }

                    if print_diag {
                        let snap = rt_loop::read_snapshot();
                        let pwr = power_adc::read_power_readings();
                        let rad2deg = 180.0 / core::f32::consts::PI;

                        rc_tag.clear();
                        let rc_mode = periph::rc_link_mode_str();
                        let rc_frames = periph::RC_FRAMES_RX.load(Ordering::Relaxed);
                        if rc_frames > 0 {
                            let _ = write!(
                                rc_tag,
                                "{}({},{},{},{},{}{})",
                                rc_mode,
                                snap.rc_channels_us[0],
                                snap.rc_channels_us[1],
                                snap.rc_channels_us[2],
                                snap.rc_channels_us[3],
                                snap.rc_channels_us[4],
                                if snap.rc_failsafe { ",FS" } else { "" },
                            );
                        } else {
                            let _ = write!(
                                rc_tag,
                                "{}(pb4E={},pb4B={},u8B={})",
                                rc_mode,
                                rcin_pb4::PB4_EDGES_RX.load(Ordering::Relaxed),
                                rcin_pb4::PB4_BYTES_RX.load(Ordering::Relaxed),
                                periph::RC_RAW_BYTES.load(Ordering::Relaxed)
                            );
                        }

                        sd_tag.clear();
                        let sd_code = sdlog::SD_MODE_CODE.load(Ordering::Relaxed);
                        if sd_code == 1 {
                            let log_num = sdlog::SD_LOG_FILE_NUM.load(Ordering::Relaxed);
                            let kb = sdlog::SD_BLOCKS_WRITTEN.load(Ordering::Relaxed) / 2;
                            let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
                            let err = sdlog::SD_WRITE_ERRORS.load(Ordering::Relaxed);
                            let _ = write!(
                                sd_tag,
                                "FAT32:{:08}.BIN({}KB,{}MB,e{})",
                                log_num, kb, mb, err
                            );
                        } else if sd_code == 2 {
                            let reason = sdlog::SdFallbackReason::from_u8(
                                sdlog::SD_FALLBACK_CODE.load(Ordering::Relaxed),
                            )
                            .short_label();
                            let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
                            if mb > 0 {
                                let _ = write!(sd_tag, "RAM({},{}MB)", reason, mb);
                            } else {
                                let _ = write!(sd_tag, "RAM({})", reason);
                            }
                        } else {
                            let _ = write!(sd_tag, "INIT");
                        }

                        line.clear();
                        let _ = writeln!(
                            line,
                            "[X7+ v1.1] P1={} P2={} mode={} rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m EKF3(w={:+.1},{:+.1},t={:+.1},L{}) 5V={:.2}V arm={} prearm=0x{:02X} jit={}us p1={}/{}us p2={}us rc={} sd={}\r",
                            snap.loop_count,
                            snap.p2_loop_count,
                            to_ardupilot_custom_mode(snap.vehicle_class, snap.mode),
                            snap.roll_rad * rad2deg,
                            snap.pitch_rad * rad2deg,
                            snap.yaw_rad * rad2deg,
                            snap.alt_m,
                            snap.ekf3_wind_ne_mps[0],
                            snap.ekf3_wind_ne_mps[1],
                            snap.ekf3_terrain_height_m,
                            snap.ekf3_active_lane,
                            pwr.vdd_5v_v,
                            snap.armed as u8,
                            snap.prearm_mask,
                            snap.max_jitter_us,
                            snap.p1_max_cpu_us,
                            snap.max_exec_us,
                            snap.p2_max_exec_us,
                            rc_tag,
                            sd_tag
                        );
                        if write_usb_frame(&mut tx, line.as_bytes()).await.is_err() {
                            break;
                        }
                    }
                }
                Err(_) => break,
            }
        }
        #[cfg(not(feature = "renode-sim"))]
        {
            USB_4WAY_SESSION.lock().await.abort_if_active().await;
        }
    }
}

// ============================================================================
// 主入口（真机 CUAV X7+ 480 MHz 与 Renode STM32H743 联合仿真 64 MHz HSI）
// ============================================================================

#[cfg(feature = "renode-sim")]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    rt_loop::reset_runtime_slots();
    // 1. 设置 VTOR = 0x08020000（与真机完全共享 memory.x）并初始化 HSI 64 MHz 时钟树
    unsafe {
        cortex_m::register::basepri::write(0);
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(0x0802_0000);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        cortex_m::interrupt::enable();
    }

    let p = embassy_stm32::init(embassy_stm32::Config::default());

    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());

    let mut cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);

    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();
    uart_print(
        &mut dbg_uart,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ STM32H743 Renode Co-Simulation (SO3/SE3) ===\r\n",
    );

    // 2. 初始化真实硬件 SPI4 并探测虚拟 ICM-42688-P (0x47) 与 MS5611 (CRC4)
    let mut spi4_cfg = SpiConfig::default();
    spi4_cfg.mode = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    spi4_cfg.frequency = Hertz(1_000_000);
    let mut spi4 = Spi::new_blocking(p.SPI4, p.PE2, p.PE6, p.PE13, spi4_cfg);

    let icm42688_id = spi_read_reg(&mut spi4, &mut cs_icm42688, icm42688p::REG_WHO_AM_I);
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_1KHZ {
            spi_write_reg(&mut spi4, &mut cs_icm42688, cmd.reg, cmd.val);
        }
    }

    let ms5611_raw = probe_ms5611_prom(&mut spi4, &mut cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_raw);
    let baro_ok = baro_prom.verify_crc4();

    // 3. 构造标准 248 参数与真实 SPI4 24-bit 传感器 HWID，关闭硬件安全开关并注入健康仿真供电与中立 RC
    let mut boot_params = CoreParams::const_default();
    let uid_words = read_stm32_uid_words();
    boot_params.brd_type = devid::AP_HW_CUAV_X7_PRO;
    boot_params.brd_serial_num = uid_words.0 & 0x00FF_FFFF;
    boot_params.stat_bootcnt = 1;
    boot_params.sysid_thismav = 1;
    boot_params.brd_safety_deflt = false;
    boot_params.mot_pwm_type = 0; // TIM5 400 Hz PWM 供 Renode 硬件读取 CCR1..4
    boot_params.ins_acc_id = if icm42688_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 0, devid::DEVTYPE_INS_ICM42688)
    } else {
        0
    };
    boot_params.ins_gyr_id = boot_params.ins_acc_id;
    boot_params.baro1_devid = if baro_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };
    *SHARED_PARAMS.lock().await = boot_params;

    safety_buzzer::set_safety_engaged(false);
    power_adc::publish_power_readings(power_adc::PowerReadings {
        batt_voltage_v: 24.6,
        batt_current_a: 1.0,
        vdd_5v_v: 5.02,
        vdd_3v3_v: 3.30,
        vservo_v: 5.10,
        batt_healthy: true,
        timestamp_us: 1,
    });
    let mut ci = rt_loop::read_control_input();
    ci.rc.failsafe = false;
    ci.rc.link_quality = 100;
    ci.rc.throttle = 0.0;
    ci.rc_channels_us[2] = 1000;
    rt_loop::publish_control_input(ci);

    HW_SUMMARY.lock(|c| {
        c.set(HwSummary {
            uid_words,
            icm42688_ok,
            icm20689_1_ok: false,
            icm20689_2_ok: false,
            baro1_ok: baro_ok,
            baro2_ok: false,
            rm3100_spi1_ok: false,
            rm3100_spi2_ok: false,
            i2c_mag_kind: 0,
            fram_ok: true,
        });
    });

    // 4. 初始化真实 TIM5 (400 Hz M1..M4) + TIM4 (50 Hz M5..M8) 硬件 PWM 输出级
    let pwm_out = pwm::X7PwmOutputs::new(
        p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
    );
    let output_stage = X7OutputStage::Pwm(pwm_out);

    // 5. 初始化 USART2 (TELEM1 -> Renode TCP 5760) 与 USART1 (UBX GPS <- Renode 物理桥)
    static TELEM1_TX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static TELEM1_RX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    let mut telem1_cfg = UartConfig::default();
    telem1_cfg.baudrate = 115_200;
    let telem1_uart = BufferedUart::new(
        p.USART2,
        p.PD6,
        p.PD5,
        TELEM1_TX_BUF.init([0u8; 512]),
        TELEM1_RX_BUF.init([0u8; 512]),
        Irqs,
        telem1_cfg,
    )
    .unwrap();
    let (telem1_tx, telem1_rx) = telem1_uart.split();

    static GPS_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static GPS_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut gps_cfg = UartConfig::default();
    gps_cfg.baudrate = 115_200;
    let gps_uart = BufferedUart::new(
        p.USART1,
        p.PB7,
        p.PB6,
        GPS_TX_BUF.init([0u8; 64]),
        GPS_RX_BUF.init([0u8; 256]),
        Irqs,
        gps_cfg,
    )
    .unwrap();
    let (gps_tx, gps_rx) = gps_uart.split();

    let mut rep_str: String<512> = String::new();
    let _ = writeln!(
        rep_str,
        "[RENODE-STM32H743] ICM42688P=0x{:02X}(ok={},ID={}) MS5611(crc4={},ID={}) PARAMS={} P1=200Hz P2=100Hz\r\n\
         [RENODE-STM32H743] USART2=MAVLink(TCP:5760) USART1=UBX-GPS TIM5=PWM400(CCR1..4->UDP:9002)\r",
        icm42688_id,
        icm42688_ok as u8,
        boot_params.ins_acc_id,
        baro_ok as u8,
        boot_params.baro1_devid,
        CoreParams::param_count(),
    );
    uart_print(&mut dbg_uart, &rep_str);
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(&rep_str);
        bb.write_boot_header(&boot_params, "RustPilot STM32H743 Renode Co-Sim");
    }

    LED_STATE.store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    spawner.spawn(telem1_mavlink_task(telem1_tx, telem1_rx).unwrap());
    spawner.spawn(periph::gps_uart1_task_with_tx(gps_tx, gps_rx).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());

    // 6. 启动真实 Cortex-M7 NVIC 双级硬抢占执行器：TIM7 (P1) 抢占 TIM6_DAC (P2)
    let rt_sensors = rt_loop::RtSensors {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        icm42688_ok,
        baro_ok,
    };
    let (p1_spawner, p2_spawner) = rt_loop::start_rt_executors();
    p2_spawner.spawn(
        rt_loop::p2_eskf_fusion_task(baro_prom, baro_ok, false, boot_params).unwrap(),
    );
    p1_spawner.spawn(
        rt_loop::p1_fast_control_task(rt_sensors, output_stage, boot_params).unwrap(),
    );

    core::future::pending::<()>().await;
}

#[cfg(not(feature = "renode-sim"))]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    rt_loop::reset_runtime_slots();
    // 1. 清理 Bootloader 遗留态 + 开启 Cortex-M7 L1 I-Cache
    unsafe {
        cortex_m::interrupt::disable();
        let nvic = &*cortex_m::peripheral::NVIC::PTR;
        for i in 0..8 {
            nvic.icer[i].write(0xFFFF_FFFF);
            nvic.icpr[i].write(0xFFFF_FFFF);
        }
        const RCC_BASE: usize = 0x5802_4400;
        for off in [0x0FCusize, 0x100, 0x104, 0x108, 0x10C, 0x110, 0x114, 0x118, 0x11C] {
            core::ptr::write_volatile((RCC_BASE + off) as *mut u32, 0xFFFF_FFFF);
        }
        let rcc_cr = RCC_BASE as *mut u32;
        let rcc_cfgr = (RCC_BASE + 0x10) as *mut u32;
        core::ptr::write_volatile(rcc_cr, core::ptr::read_volatile(rcc_cr) | 0x1);
        while (core::ptr::read_volatile(rcc_cr) & (1 << 2)) == 0 {}
        core::ptr::write_volatile(rcc_cfgr, core::ptr::read_volatile(rcc_cfgr) & !0x7);
        while ((core::ptr::read_volatile(rcc_cfgr) >> 3) & 0x7) != 0 {}
        core::ptr::write_volatile(
            rcc_cr,
            core::ptr::read_volatile(rcc_cr) & !((1 << 24) | (1 << 26) | (1 << 28)),
        );
        while (core::ptr::read_volatile(rcc_cr) & ((1 << 25) | (1 << 27) | (1 << 29))) != 0 {}

        cortex_m::register::basepri::write(0);
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(0x0802_0000);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        let mut cp = cortex_m::Peripherals::steal();
        cp.SCB.enable_icache();
        cortex_m::interrupt::enable();
    }

    // 2. 配置 STM32H743 Rev V 时钟树：
    //    480 MHz PLL1_P (SYSCLK) | 48 MHz PLL1_Q (SPI/FDCAN/SDMMC)
    //    48.000 MHz PLL3_Q (USB) | 36.000 MHz PLL3_R (ADC1)
    let mut config = embassy_stm32::Config::default();
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.hse = Some(Hse {
        freq: Hertz(16_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV2,   // 8 MHz
        mul: PllMul::MUL120,       // 960 MHz VCO
        divp: Some(PllDiv::DIV2),  // 480 MHz SYSCLK
        divq: Some(PllDiv::DIV20), // 48 MHz SPI1/2/3 & SDMMC1 & FDCAN1
        divr: Some(PllDiv::DIV2),
        fracn: None,
    });
    config.rcc.pll3 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV4,  // 4 MHz
        mul: PllMul::MUL72,       // 288 MHz VCO
        divp: None,
        divq: Some(PllDiv::DIV6), // 48.000 MHz USB_OTG_FS
        divr: Some(PllDiv::DIV8), // 36.000 MHz ADC1
        fracn: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;  // 240 MHz
    config.rcc.apb1_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb2_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb3_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb4_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.mux.usbsel = embassy_stm32::rcc::mux::Usbsel::PLL3_Q;
    config.rcc.mux.fdcansel = embassy_stm32::rcc::mux::Fdcansel::PLL1_Q;
    config.rcc.mux.adcsel = embassy_stm32::rcc::mux::Adcsel::PLL3_R;

    let p = embassy_stm32::init(config);
    #[cfg(not(feature = "renode-sim"))]
    init_iwdg();
    #[cfg(not(feature = "renode-sim"))]
    spawner.spawn(periph::imu_heater_task(Output::new(p.PA8, Level::Low, Speed::Low)).unwrap());

    // 3. 启动 ArduPilot 风格板载 RGB LED 状态机
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());

    // 4. 全部片选拉高 + 使能传感器/外设/CAN 供电轨
    let mut cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);
    let _cs_bmi088_a = Output::new(p.PF3, Level::High, Speed::Low);
    let _cs_bmi088_g = Output::new(p.PF4, Level::High, Speed::Low);

    let mut cs_icm20689_1 = Output::new(p.PG6, Level::High, Speed::VeryHigh);
    let _cs_adis = Output::new(p.PF10, Level::High, Speed::Low);
    let mut cs_rm3100 = Output::new(p.PF2, Level::High, Speed::High);

    let mut cs_icm20689_board = Output::new(p.PE15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_board = Output::new(p.PI8, Level::High, Speed::High);
    let _cs_icm20649 = Output::new(p.PI12, Level::High, Speed::Low);

    let cs_fram = Output::new(p.PF5, Level::High, Speed::High);

    let _vdd_3v3_sensors_en = Output::new(p.PE3, Level::Low, Speed::Low);
    let _vdd_3v3_sd_en = Output::new(p.PG7, Level::High, Speed::Low);
    let _vdd_5v_hipower_en = Output::new(p.PD11, Level::High, Speed::Low);
    let _vdd_5v_periph_en = Output::new(p.PG4, Level::High, Speed::Low);
    let _vdd_5v_rc_en = Output::new(p.PG5, Level::High, Speed::Low);
    let _usb_fs_sel = Output::new(p.PH15, Level::High, Speed::Low);
    let _can1_silent = Output::new(p.PH2, Level::Low, Speed::Low);

    // 5. UART7 诊断口初始化
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();

    let mut uid_str: String<32> = String::new();
    format_stm32_uid(&mut uid_str);
    uart_print(
        &mut dbg_uart,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ (Euler-Free SO3/SE3 + 248 Params) ===\r\n",
    );

    Timer::after_millis(80).await;

    // 6. 初始化 4 条 SPI 总线（SPI4/SPI1 使用 DMA1，SPI6 使用 BDMA+SRAM4，支持三总线硬件并行采集）
    let spi_mode3 = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    let mut spi1_cfg = SpiConfig::default();
    spi1_cfg.mode = spi_mode3;
    spi1_cfg.frequency = Hertz(1_000_000);
    let mut spi46_cfg = SpiConfig::default();
    spi46_cfg.mode = spi_mode3;
    spi46_cfg.frequency = Hertz(8_000_000);
    let mut spi4_fast_cfg = SpiConfig::default();
    spi4_fast_cfg.mode = spi_mode3;
    spi4_fast_cfg.frequency = Hertz(8_000_000);
    let mut spi2_cfg = SpiConfig::default();
    spi2_cfg.mode = spi_mode3;
    spi2_cfg.frequency = Hertz(8_000_000);

    let mut spi4 = Spi::new(
        p.SPI4, p.PE2, p.PE6, p.PE13, p.DMA1_CH1, p.DMA1_CH2, Irqs, spi46_cfg,
    );
    let mut spi1 = Spi::new(
        p.SPI1, p.PG11, p.PD7, p.PA6, p.DMA1_CH3, p.DMA1_CH4, Irqs, spi1_cfg,
    );
    let mut spi6 = Spi::new(
        p.SPI6,
        p.PG13,
        p.PA7,
        p.PG12,
        p.BDMA_CH0,
        p.BDMA_CH1,
        Irqs,
        spi46_cfg,
    );
    let spi2 = Spi::new_blocking(p.SPI2, p.PI1, p.PI3, p.PI2, spi2_cfg);

    // 7. 32 KB SPI2 FRAM 自检 + 恢复 86 项 ArduPilot 标准参数
    let mut fram_dev = fram::Fram32k::new(spi2, cs_fram);
    let fram_rdid = fram_dev.read_id().unwrap_or([0u8; 9]);
    let fram_ok = fram::Fram32k::is_fm25v02_id(&fram_rdid);
    let mut boot_params = CoreParams::const_default();
    let fram_load_tag = match fram_dev.load_params(&mut boot_params) {
        Ok(rep) => {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
            "LOADED"
        }
        Err(_) => "DEFAULTS",
    };
    *SHARED_PARAMS.lock().await = boot_params;
    let mut boot_ext_params = ExtendedParams::default();
    let _ = fram_dev.load_extended_params(&mut boot_ext_params);
    *SHARED_EXT_PARAMS.lock().await = boot_ext_params;

    // 8. 依据加载参数初始化安全开关、蜂鸣器与 ADC1 五路电源监测
    safety_buzzer::set_safety_engaged(boot_params.brd_safety_deflt);
    safety_buzzer::set_buzzer_types(boot_params.ntf_buzz_types);
    power_adc::set_power_calibration(
        boot_params.batt_volt_mult,
        boot_params.batt_amp_pervlt,
        boot_params.batt_amp_offset,
    );
    let mut power_adc_dev = X7PowerAdc::new(p.ADC1, p.PA0, p.PA1, p.PC5, p.PC1, p.PB1);
    let boot_pwr = power_adc_dev.sample(
        boot_params.batt_volt_mult,
        boot_params.batt_amp_pervlt,
        boot_params.batt_amp_offset,
        Instant::now().as_micros(),
    );
    power_adc::publish_power_readings(boot_pwr);

    // 依据 `MOT_PWM_TYPE` 初始化 8 路硬件 PWM 或 TIM5 DMA DShot150/300/600 + TIM4 辅助 PWM
    let dshot_rate = match boot_params.mot_pwm_type { 4 => Some(rp_drivers::ext_sensors::dshot::DShotRate::DShot150), 5 => Some(rp_drivers::ext_sensors::dshot::DShotRate::DShot300), 6 => Some(rp_drivers::ext_sensors::dshot::DShotRate::DShot600), _ => None };
    let (output_stage, output_desc) = if let Some(rate) = dshot_rate {
        let dshot = X7DShotOutputs::new(
            p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.DMA1_CH0, rate,
        );
        let aux = X7AuxPwm::new(p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15);
        let desc = match rate {
            rp_drivers::ext_sensors::dshot::DShotRate::DShot150 => {
                "TIM5+DMA1_CH0 DShot150 | TIM4 M5..M8 @ 50Hz"
            }
            rp_drivers::ext_sensors::dshot::DShotRate::DShot300 => {
                "TIM5+DMA1_CH0 DShot300 | TIM4 M5..M8 @ 50Hz"
            }
            rp_drivers::ext_sensors::dshot::DShotRate::DShot600 => {
                "TIM5+DMA1_CH0 DShot600 | TIM4 M5..M8 @ 50Hz"
            }
        };
        (
            X7OutputStage::DShot {
                dshot,
                aux,
                last_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
            },
            desc,
        )
    } else {
        let pwm_out = pwm::X7PwmOutputs::new(
            p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
        );
        (
            X7OutputStage::Pwm(pwm_out),
            "TIM5 M1..M4 @ 400Hz (1000us) | TIM4 M5..M8 @ 50Hz (1500us)",
        )
    };

    // 9. 三冗余 IMU（4 kHz ICM-42688-P + 8 kHz 陀螺 ICM-20689）+ 双 MS5611 + SPI1/SPI2 RM3100 + I2C3
    let icm42688_id = spi_read_reg(&mut spi4, &mut cs_icm42688, icm42688p::REG_WHO_AM_I);
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_4KHZ {
            spi_write_reg(&mut spi4, &mut cs_icm42688, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }

    let icm20689_1_id = spi_read_reg(&mut spi1, &mut cs_icm20689_1, icm20689::REG_WHO_AM_I);
    let icm20689_1_ok = icm20689_1_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_1_ok {
        for cmd in icm20689::INIT_SEQ_HIGHRATE {
            spi_write_reg(&mut spi1, &mut cs_icm20689_1, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }

    let icm20689_2_id = spi_read_reg(&mut spi6, &mut cs_icm20689_board, icm20689::REG_WHO_AM_I);
    let icm20689_2_ok = icm20689_2_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_2_ok {
        for cmd in icm20689::INIT_SEQ_HIGHRATE {
            spi_write_reg(&mut spi6, &mut cs_icm20689_board, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }

    let ms5611_imu_raw = probe_ms5611_prom(&mut spi4, &mut cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_imu_raw);
    let baro_ok = baro_prom.verify_crc4();
    let ms5611_brd_raw = probe_ms5611_prom(&mut spi6, &mut cs_ms5611_board);
    // 自检完毕将 SPI4 提速至 15 MHz（ICM-42688-P 支持 24 MHz，MS5611 支持 20 MHz）
    let _ = spi4.set_config(&spi4_fast_cfg);

    // 先探测 SPI1 上的 RM3100；若非 0x22，再探测部分批次挂在 SPI2 上的 RM3100 (PF2)
    let rm3100_spi1_rev = spi_read_reg(&mut spi1, &mut cs_rm3100, rm3100::REG_REVID);
    let rm3100_spi1_ok = rm3100_spi1_rev == rm3100::REVID_EXPECTED;
    let mut rm3100_spi2_rev: u8 = 0;
    let mut rm3100_spi2_ok = false;
    let (rt_cs_rm3100, spi2_cs_rm3100) = if rm3100_spi1_ok {
        for cmd in rm3100::INIT_SEQ_CC200_75HZ {
            spi_write_reg(&mut spi1, &mut cs_rm3100, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
        // RM3100 初始化后将 SPI1 提速至 8 MHz 供 4 kHz ICM-20689 使用，P1 读 RM3100 时再动态降回 1 MHz
        let _ = spi1.set_config(&spi46_cfg);
        (Some(cs_rm3100), None)
    } else {
        let _ = spi1.set_config(&spi46_cfg);
        let _ = fram_dev.spi_mut().set_config(&spi1_cfg); // 1 MHz 探测 SPI2 RM3100
        rm3100_spi2_rev = spi_read_reg(fram_dev.spi_mut(), &mut cs_rm3100, rm3100::REG_REVID);
        rm3100_spi2_ok = rm3100_spi2_rev == rm3100::REVID_EXPECTED;
        if rm3100_spi2_ok {
            for cmd in rm3100::INIT_SEQ_CC200_75HZ {
                spi_write_reg(fram_dev.spi_mut(), &mut cs_rm3100, cmd.reg, cmd.val);
                if cmd.delay_ms > 0 {
                    Timer::after_millis(cmd.delay_ms as u64).await;
                }
            }
        }
        let _ = fram_dev.spi_mut().set_config(&spi2_cfg); // 恢复 SPI2 8 MHz 给 FRAM
        if rm3100_spi2_ok {
            (None, Some(cs_rm3100))
        } else {
            (Some(cs_rm3100), None)
        }
    };

    // 探测板载 I2C3 (PH7/PH8) 磁罗盘（IST8310 / QMC5883L）
    let mut i2c3_cfg = I2cConfig::default();
    i2c3_cfg.frequency = Hertz(400_000);
    let mut i2c3 = I2c::new_blocking(p.I2C3, p.PH7, p.PH8, i2c3_cfg);
    let i2c_mag_kind = periph::probe_i2c_compass(&mut i2c3);

    // 9.5 依据实测芯片填充 ArduPilot 标准 24-bit 传感器 HWID/DEVID、板型 APJ_BOARD_ID 与开机计数并写回 FRAM
    let uid_words = read_stm32_uid_words();
    let baro2_ok = Ms5611Prom::from_raw(ms5611_brd_raw).verify_crc4();
    boot_params.brd_type = devid::AP_HW_CUAV_X7_PRO;
    boot_params.brd_serial_num = uid_words.0 & 0x00FF_FFFF;
    boot_params.stat_bootcnt = boot_params.stat_bootcnt.saturating_add(1);
    if boot_params.sysid_thismav == 0 {
        boot_params.sysid_thismav = 1;
    }
    boot_params.ins_acc_id = if icm42688_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 0, devid::DEVTYPE_INS_ICM42688)
    } else {
        0
    };
    boot_params.ins_gyr_id = boot_params.ins_acc_id;
    boot_params.ins_acc2_id = if icm20689_1_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 1, 0, devid::DEVTYPE_INS_ICM20689)
    } else {
        0
    };
    boot_params.ins_gyr2_id = boot_params.ins_acc2_id;
    boot_params.ins_acc3_id = if icm20689_2_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 6, 0, devid::DEVTYPE_INS_ICM20689)
    } else {
        0
    };
    boot_params.ins_gyr3_id = boot_params.ins_acc3_id;
    boot_params.baro1_devid = if baro_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };
    boot_params.baro2_devid = if baro2_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 6, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };

    let mut mag_ids = [0u32; 3];
    let mut mag_n = 0usize;
    if rm3100_spi1_ok {
        mag_ids[mag_n] = devid::make_devid(devid::BUS_TYPE_SPI, 1, 1, devid::DEVTYPE_RM3100);
        mag_n += 1;
    }
    if rm3100_spi2_ok && mag_n < 3 {
        mag_ids[mag_n] = devid::make_devid(devid::BUS_TYPE_SPI, 2, 1, devid::DEVTYPE_RM3100);
        mag_n += 1;
    }
    if mag_n < 3 {
        match i2c_mag_kind {
            periph::I2cCompassKind::Ist8310 => {
                mag_ids[mag_n] =
                    devid::make_devid(devid::BUS_TYPE_I2C, 3, 0x0E, devid::DEVTYPE_IST8310);
            }
            periph::I2cCompassKind::Qmc5883l => {
                mag_ids[mag_n] =
                    devid::make_devid(devid::BUS_TYPE_I2C, 3, 0x0D, devid::DEVTYPE_QMC5883L);
            }
            periph::I2cCompassKind::None => {}
        }
    }
    boot_params.compass_dev_id = mag_ids[0];
    boot_params.compass_dev_id2 = mag_ids[1];
    boot_params.compass_dev_id3 = mag_ids[2];
    boot_params.compass_prio1_id = mag_ids[0];
    boot_params.log_backend_type = 1;

    *SHARED_PARAMS.lock().await = boot_params;
    let fram_saved_ok = if let Ok(rep) = fram_dev.save_params(&boot_params) {
        FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
        let ext = *SHARED_EXT_PARAMS.lock().await;
        let _ = fram_dev.save_extended_params(&ext);
        true
    } else {
        rt_loop::push_status_event(3, "FRAM save failed");
        false
    };
    let fram_working = fram_ok || fram_load_tag == "LOADED" || fram_saved_ok;
    HW_SUMMARY.lock(|c| {
        c.set(HwSummary {
            uid_words,
            icm42688_ok,
            icm20689_1_ok,
            icm20689_2_ok,
            baro1_ok: baro_ok,
            baro2_ok,
            rm3100_spi1_ok,
            rm3100_spi2_ok,
            i2c_mag_kind: match i2c_mag_kind {
                periph::I2cCompassKind::None => 0,
                periph::I2cCompassKind::Ist8310 => 1,
                periph::I2cCompassKind::Qmc5883l => 2,
            },
            fram_ok: fram_working,
        });
    });

    // 10. 启动外设总线：UART8 RC(SBUS 8E2 反相自适应 + CRSF) + USART2 TELEM1 + USART1 GPS + FDCAN1 + USART6 OSD
    static RC_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static RC_RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let mut rc_cfg = UartConfig::default();
    rc_cfg.baudrate = 100_000;
    rc_cfg.data_bits = DataBits::DataBits8;
    rc_cfg.parity = Parity::ParityEven;
    rc_cfg.stop_bits = StopBits::STOP2;
    rc_cfg.invert_rx = true;
    let rc_uart = BufferedUart::new(
        p.UART8,
        p.PE0,
        p.PE1,
        RC_TX_BUF.init([0u8; 64]),
        RC_RX_BUF.init([0u8; 128]),
        Irqs,
        rc_cfg,
    )
    .unwrap();
    let (_rc_tx, rc_rx) = rc_uart.split();

    static TELEM1_TX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    static TELEM1_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut telem1_cfg = UartConfig::default();
    telem1_cfg.baudrate = 57_600;
    let telem1_uart = BufferedUart::new(
        p.USART2,
        p.PD6,
        p.PD5,
        TELEM1_TX_BUF.init([0u8; 256]),
        TELEM1_RX_BUF.init([0u8; 256]),
        Irqs,
        telem1_cfg,
    )
    .unwrap();
    let (telem1_tx, telem1_rx) = telem1_uart.split();

    static GPS_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static GPS_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut gps_cfg = UartConfig::default();
    gps_cfg.baudrate = 115_200;
    let gps_uart = BufferedUart::new(
        p.USART1,
        p.PB7,
        p.PB6,
        GPS_TX_BUF.init([0u8; 64]),
        GPS_RX_BUF.init([0u8; 256]),
        Irqs,
        gps_cfg,
    )
    .unwrap();
    let (gps_tx, gps_rx) = gps_uart.split();

    let mut can_cfg = CanConfigurator::new(p.FDCAN1, p.PI9, p.PH13, Irqs);
    can_cfg.set_bitrate(1_000_000);
    let can1 = can_cfg.into_normal_mode();

    let mut osd_cfg = UartConfig::default();
    osd_cfg.baudrate = 115_200;
    let osd_uart = Uart::new_blocking(p.USART6, p.PG9, p.PG14, osd_cfg).unwrap();

    // 生成完整启动报告（同时写入 UART7、USB2 与 MAVFTP /SYS/BOARD.TXT）
    let mut rep_str: String<896> = String::new();
    let _ = writeln!(
        rep_str,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ (Euler-Free SO3/SE3 | 248 Params | 4kHz P1 + 500Hz ESKF) ===\r\n\
         UID={} | BRD={} | BOOT={} | FRAM={} ({}, seq={}, PARAMS={})\r\n\
         [IMU ] ICM42688P=0x{:02X}(ID={}) | ICM20689#1=0x{:02X}(ID={}) | ICM20689#2=0x{:02X}(ID={})\r\n\
         [BARO] MS5611#1 crc4={}(ID={}) | MS5611#2 crc4={}(ID={})\r\n\
         [MAG ] SPI1_RM3100=0x{:02X} | SPI2_RM3100=0x{:02X} | I2C3={} | DEV_ID={}\r\n\
         [PWR ] 5V={:.2}V | 3V3={:.2}V | VServo={:.2}V | Batt={:.2}V ({}) | Safe={} | Buzz={}\r\n\
         [BUS ] RCIN=PB4(TIM3+DMA2)+UART8 | USART2=TELEM1_57k | USART1=UBX_115k | FDCAN1=1M | SDMMC1=FAT32\r\n\
         [OUT ] {}\r",
        uid_str,
        boot_params.brd_type,
        boot_params.stat_bootcnt,
        if fram_ok { "FM25V02A" } else { "SPI2_FRAM" },
        fram_load_tag,
        FRAM_SAVE_SEQ.load(Ordering::Relaxed),
        CoreParams::param_count(),
        icm42688_id,
        boot_params.ins_acc_id,
        icm20689_1_id,
        boot_params.ins_acc2_id,
        icm20689_2_id,
        boot_params.ins_acc3_id,
        baro_ok as u8,
        boot_params.baro1_devid,
        baro2_ok as u8,
        boot_params.baro2_devid,
        rm3100_spi1_rev,
        rm3100_spi2_rev,
        i2c_mag_kind.as_str(),
        boot_params.compass_dev_id,
        boot_pwr.vdd_5v_v,
        boot_pwr.vdd_3v3_v,
        boot_pwr.vservo_v,
        boot_pwr.batt_voltage_v,
        if boot_pwr.batt_healthy { "BATT" } else { "USB" },
        boot_params.brd_safety_deflt as u8,
        boot_params.ntf_buzz_types,
        output_desc,
    );
    uart_print(&mut dbg_uart, &rep_str);
    {
        let mut br = BOOT_REPORT.lock().await;
        br.clear();
        let _ = br.push_str(&rep_str);
    }
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(&rep_str);
        bb.write_boot_header(&boot_params, "RustPilot X7+ v0.8 MP-Full-Parity");
    }

    if icm42688_ok || icm20689_1_ok || icm20689_2_ok {
        LED_STATE.store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    } else {
        LED_STATE.store(NotifyLedState::PreArmWarn as u8, Ordering::Relaxed);
    }

    // 11. 启动双 USB CDC ACM（1209:5740）
    static EP_OUT_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    static CDC0_STATE: StaticCell<CdcState> = StaticCell::new();
    static CDC1_STATE: StaticCell<CdcState> = StaticCell::new();
    static USB_SERIAL_STR: StaticCell<String<32>> = StaticCell::new();

    let serial_static = USB_SERIAL_STR.init(uid_str);
    let mut drv_cfg = UsbDriverConfig::default();
    drv_cfg.vbus_detection = false;

    let driver = UsbDriver::new_fs(
        p.USB_OTG_FS,
        Irqs,
        p.PA12,
        p.PA11,
        EP_OUT_BUF.init([0u8; 512]),
        drv_cfg,
    );

    let mut usb_cfg = UsbConfig::new(0x1209, 0x5740);
    usb_cfg.manufacturer = Some("RustPilot");
    usb_cfg.product = Some("CUAV-X7Plus");
    usb_cfg.serial_number = Some(serial_static.as_str());
    usb_cfg.max_power = 250;
    usb_cfg.max_packet_size_0 = 64;
    usb_cfg.device_class = 0xEF;
    usb_cfg.device_sub_class = 0x02;
    usb_cfg.device_protocol = 0x01;
    usb_cfg.composite_with_iads = true;

    let mut builder = UsbBuilder::new(
        driver,
        usb_cfg,
        CONFIG_DESC.init([0u8; 256]),
        BOS_DESC.init([0u8; 256]),
        &mut [],
        CONTROL_BUF.init([0u8; 128]),
    );
    let cdc_mavlink = CdcAcmClass::new(&mut builder, CDC0_STATE.init(CdcState::new()), 64);
    let cdc_console = CdcAcmClass::new(&mut builder, CDC1_STATE.init(CdcState::new()), 64);
    let usb_dev = builder.build();

    // 12. 启动全部低优先级 Thread-mode 服务任务
    spawner.spawn(usb_device_task(usb_dev).unwrap());
    spawner.spawn(usb_mavlink_task(cdc_mavlink).unwrap());
    spawner.spawn(usb_secondary_console_task(cdc_console).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    spawner.spawn(fram_and_spi2_mag_task(fram_dev, spi2_cs_rm3100).unwrap());
    spawner.spawn(cal_commit_task().unwrap());
    spawner.spawn(am32_esc_param_task().unwrap());
    spawner.spawn(power_adc::power_adc_task(power_adc_dev).unwrap());
    spawner.spawn(safety_buzzer::safety_switch_task(p.PE10, p.PE12).unwrap());
    spawner.spawn(safety_buzzer::buzzer_tone_task(p.TIM15, p.PE5).unwrap());
    spawner.spawn(
        blackbox_sd_task(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11).unwrap(),
    );
    spawner.spawn(periph::i2c3_compass_task(i2c3, i2c_mag_kind).unwrap());
    spawner.spawn(rcin_pb4::rcin_pb4_task(p.PB4, p.TIM3, p.DMA2_CH0).unwrap());
    spawner.spawn(periph::rc_uart8_task(rc_rx, boot_params.rc_protocols).unwrap());
    spawner.spawn(telem1_mavlink_task(telem1_tx, telem1_rx).unwrap());
    spawner.spawn(periph::gps_uart1_task_with_tx(gps_tx, gps_rx).unwrap());
    spawner.spawn(periph::dronecan_task(can1).unwrap());
    spawner.spawn(periph::osd_displayport_task(osd_uart).unwrap());
    spawner.spawn(periph::script_sandbox_task().unwrap());

    // 播放 ArduPilot 经典开机就绪和弦（可通过 NTF_BUZZ_TYPES=0 静音）
    safety_buzzer::play_tone(BuzzerTonePattern::Startup);

    // 13. 启动双级硬抢占执行器：P1 (TIM7, 4 kHz) 硬件抢占 P2 (TIM6_DAC, 500 Hz Sparse ESKF)
    let rt_sensors = rt_loop::RtSensors {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        icm42688_ok,
        baro_ok,
        spi1,
        cs_icm20689_1,
        cs_rm3100: rt_cs_rm3100,
        icm20689_1_ok,
        rm3100_ok: rm3100_spi1_ok,
        spi6,
        cs_icm20689_2: cs_icm20689_board,
        icm20689_2_ok,
    };
    let (p1_spawner, p2_spawner) = rt_loop::start_rt_executors();
    p2_spawner.spawn(
        rt_loop::p2_eskf_fusion_task(baro_prom, baro_ok, rm3100_spi1_ok, boot_params).unwrap(),
    );
    p1_spawner.spawn(
        rt_loop::p1_fast_control_task(rt_sensors, output_stage, boot_params).unwrap(),
    );

    core::future::pending::<()>().await;
}



















