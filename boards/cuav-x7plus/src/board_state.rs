use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use heapless::String;
use rp_ap_compat::mavftp::MavFtpServer;
use rp_ap_compat::mavlink_ext::encode_statustext;
use rp_ap_compat::telemetry::{self, TelemetrySnapshotInput};
use rp_logger::BlackboxStore;
use rp_params::{CoreParams, ExtendedParams};
use rp_runtime::state::BoardHwSummary;

#[cfg(not(feature = "renode-sim"))]
use crate::{am32_esc, esc_4way_task};
use crate::{rt_loop, sdlog};

pub(crate) use crate::gcs_host::X7GcsHost;

#[repr(u8)]
#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) enum NotifyLedState {
    Initializing = 0,
    PreArmWarn = 1,
    DisarmedReadyNoGps = 2,
    Armed = 3,
    Fault = 4,
}

pub(crate) const MAV_CMD_DO_SET_MODE: u16 = 176;
pub(crate) const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
pub(crate) const MSG_ID_AUTOPILOT_VERSION_U32: u32 = 148;
pub(crate) const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
pub(crate) const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;
/// RustPilot AM32 方向命令，p1 为电机位掩码，p2 为 1=反转 / 0=正转。
pub(crate) const MAV_CMD_AM32_SET_DIRECTION: u16 = 42430;
/// RustPilot AM32 Bootloader 直读 EEPROM 参数，p1 为电机位掩码 (1..=15)。
pub(crate) const MAV_CMD_AM32_READ_PARAMS: u16 = 42431;
/// RustPilot AM32 Bootloader 直写 EEPROM 参数，p1=电机掩码，p2=EEPROM 偏移 (5..=191)，p3=新值 (0..=255 或 <0 翻转)。
pub(crate) const MAV_CMD_AM32_WRITE_PARAM: u16 = 42432;

pub(crate) static LED_STATE: AtomicU8 = AtomicU8::new(NotifyLedState::Initializing as u8);
pub(crate) static FRAM_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);
pub(crate) static SD_MODE_CARD: AtomicBool = AtomicBool::new(false);
pub(crate) static PENDING_PARAM_DUMP: AtomicBool = AtomicBool::new(false);
pub(crate) static PENDING_PARAM_IDX: AtomicU16 = AtomicU16::new(u16::MAX);
pub(crate) static TELEM1_PARAM_DUMP: AtomicBool = AtomicBool::new(false);
pub(crate) static TELEM1_PARAM_IDX: AtomicU16 = AtomicU16::new(u16::MAX);
pub(crate) static MAG_CAL_ACTIVE: AtomicBool = AtomicBool::new(false);
pub(crate) static PENDING_ACCEL_FACE: AtomicU8 = AtomicU8::new(0);
pub(crate) static CAMERA_TRIGGER_SEQ: AtomicU32 = AtomicU32::new(0);

pub(crate) static LOG_DL_JOB: CriticalSectionMutex<Cell<rp_runtime::state::LogDownloadJob>> =
    CriticalSectionMutex::new(Cell::new(rp_runtime::state::LogDownloadJob {
        active: false,
        id: 1,
        next_ofs: 0,
        end_ofs: 0,
    }));
pub(crate) static TELEM1_RX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub(crate) static PENDING_REBOOT_MODE: AtomicU8 = AtomicU8::new(0);
pub(crate) static USB_RX_BYTES: AtomicU32 = AtomicU32::new(0);
pub(crate) static USB_RX_FRAMES: AtomicU32 = AtomicU32::new(0);

pub(crate) static SHARED_PARAMS: Mutex<CriticalSectionRawMutex, CoreParams> =
    Mutex::new(CoreParams::const_default());
pub(crate) static SHARED_EXT_PARAMS: Mutex<CriticalSectionRawMutex, ExtendedParams> =
    Mutex::new(ExtendedParams::const_default());
pub(crate) static FRAM_SAVE_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
pub(crate) static BOOT_REPORT: Mutex<CriticalSectionRawMutex, String<896>> =
    Mutex::new(String::new());
pub(crate) static BLACKBOX: Mutex<CriticalSectionRawMutex, BlackboxStore<32768>> =
    Mutex::new(BlackboxStore::new());
pub(crate) static MAVFTP: Mutex<CriticalSectionRawMutex, MavFtpServer<4>> =
    Mutex::new(MavFtpServer::new());

/// Thread-Mode 3D 磁罗盘标定指令（将 96 点 `MagCalibrator` 与 `f64` LM 求解完全隔离于 1 kHz 实时环之外）
#[derive(Copy, Clone)]
pub(crate) enum MagCalCmd {
    Start { autosave: bool },
    Accept,
    Cancel,
}

pub(crate) static MAG_CAL_CMD_SIGNAL: Signal<CriticalSectionRawMutex, MagCalCmd> = Signal::new();

#[cfg(not(feature = "renode-sim"))]
pub(crate) static AM32_PARAM_SIGNAL: Signal<CriticalSectionRawMutex, am32_esc::Am32ParamJob> =
    Signal::new();
#[cfg(not(feature = "renode-sim"))]
pub(crate) static AM32_PARAM_BUSY: AtomicBool = AtomicBool::new(false);
#[cfg(not(feature = "renode-sim"))]
pub(crate) static USB_4WAY_MUTE_MAVLINK: AtomicBool = AtomicBool::new(false);
#[cfg(not(feature = "renode-sim"))]
pub(crate) static USB_4WAY_SESSION: Mutex<
    CriticalSectionRawMutex,
    esc_4way_task::X7Esc4WaySession,
> = Mutex::new(esc_4way_task::X7Esc4WaySession::new());

pub(crate) static GCS_MISSION: Mutex<
    CriticalSectionRawMutex,
    Option<rp_runtime::state::GcsMissionState>,
> = Mutex::new(None);

#[derive(Copy, Clone)]
pub(crate) struct MavReplyFrame {
    pub(crate) buf: [u8; 280],
    pub(crate) len: usize,
}

pub(crate) use rp_runtime::gcs::MavLinkSink;

pub(crate) static MAV_REPLY_CH: Channel<CriticalSectionRawMutex, MavReplyFrame, 32> =
    Channel::new();
pub(crate) static TELEM1_REPLY_CH: Channel<CriticalSectionRawMutex, MavReplyFrame, 16> =
    Channel::new();
pub(crate) static REPLY_SEQ_COUNTER: AtomicU8 = AtomicU8::new(192);
pub(crate) static USB_BANNER_SENT: AtomicBool = AtomicBool::new(false);
pub(crate) static TELEM1_BANNER_SENT: AtomicBool = AtomicBool::new(false);

/// 启动探测到的板载硬件摘要（供 ArduPilot 标准 `STATUSTEXT` 横幅与 `SCALED_PRESSURE2` 使用）
pub(crate) type HwSummary = BoardHwSummary;

pub(crate) static HW_SUMMARY: CriticalSectionMutex<Cell<HwSummary>> =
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
pub(crate) fn read_hw_summary() -> HwSummary {
    HW_SUMMARY.lock(|c| c.get())
}

#[inline]
pub(crate) fn active_sys_id() -> u8 {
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

pub(crate) fn next_async_reply_seq() -> u8 {
    REPLY_SEQ_COUNTER.fetch_add(1, Ordering::Relaxed)
}

pub(crate) fn push_reply(buf: [u8; 280], len: usize) {
    let _ = MAV_REPLY_CH.try_send(MavReplyFrame { buf, len });
}

pub(crate) fn push_reply_to(sink: MavLinkSink, buf: [u8; 280], len: usize) {
    match sink {
        MavLinkSink::Usb => {
            let _ = MAV_REPLY_CH.try_send(MavReplyFrame { buf, len });
        }
        MavLinkSink::Telem1 => {
            let _ = TELEM1_REPLY_CH.try_send(MavReplyFrame { buf, len });
        }
    }
}

pub(crate) fn push_statustext(severity: u8, text: &str) {
    let sys_id = active_sys_id();
    let mut buf = [0u8; 280];
    if let Some(n) = encode_statustext(sys_id, 1, next_async_reply_seq(), severity, text, &mut buf)
    {
        push_reply(buf, n);
        let _ = TELEM1_REPLY_CH.try_send(MavReplyFrame { buf, len: n });
    }
}

pub(crate) fn push_statustext_to(
    sink: MavLinkSink,
    sys_id: u8,
    seq: &mut u8,
    severity: u8,
    text: &str,
) {
    let mut buf = [0u8; 280];
    if let Some(n) = encode_statustext(sys_id, 1, *seq, severity, text, &mut buf) {
        *seq = seq.wrapping_add(1);
        push_reply_to(sink, buf, n);
    }
}

pub(crate) trait TelemetrySnapshotExt {
    fn to_telemetry_input(
        &self,
        power: &rp_runtime::state::PowerReadings,
        usb_connected: bool,
        rc_rssi: u8,
        cpu_load_permille: u16,
        free_mem_bytes: u32,
    ) -> TelemetrySnapshotInput;
}
impl TelemetrySnapshotExt for rt_loop::RtSnapshot {
    fn to_telemetry_input(
        &self,
        p: &rp_runtime::state::PowerReadings,
        usb: bool,
        rc_rssi: u8,
        cpu: u16,
        free: u32,
    ) -> TelemetrySnapshotInput {
        TelemetrySnapshotInput {
            timestamp_us: self.timestamp_us,
            roll_rad: self.roll_rad,
            pitch_rad: self.pitch_rad,
            yaw_rad: self.yaw_rad,
            alt_m: self.alt_m,
            pos_ned: self.pos_ned,
            vel_ned: self.vel_ned,
            pressure_pa: self.pressure_pa,
            baro_temp_c: self.baro_temp_c,
            baro2_pressure_pa: None,
            baro2_temp_c: self.baro_temp_c,
            gyro_rad_s: self.gyro_rad_s,
            accel_mps2: self.accel_mps2,
            temp_c: self.temp_c,
            imu2_gyro_rad_s: self.imu2_gyro_rad_s,
            imu2_accel_mps2: self.imu2_accel_mps2,
            imu2_ok: self.imu_healthy_mask & 2 != 0,
            imu3_gyro_rad_s: self.imu3_gyro_rad_s,
            imu3_accel_mps2: self.imu3_accel_mps2,
            imu3_ok: self.imu_healthy_mask & 4 != 0,
            mag_mgauss: self.mag_mgauss,
            mag_ok: self.mag_ok,
            pwm_us: {
                let mut x = [1000u16; 16];
                x[..8].copy_from_slice(&self.pwm_us);
                x
            },
            rc_channels_us: self.rc_channels_us,
            rc_rssi,
            rc_failsafe: self.rc_failsafe,
            armed: self.armed,
            safety_engaged: self.safety_engaged,
            prearm_mask: self.prearm_mask,
            cal_active: self.cal_active,
            imu_healthy: self.imu_healthy,
            attitude_healthy: self.imu_healthy,
            position_healthy: self.ekf_gnss_ok,
            baro_ok: self.baro_ok,
            ekf_ok: self.ekf_baro_ok || self.ekf_gnss_ok,
            vehicle_class: self.vehicle_class,
            mode: self.mode,
            batt_voltage_v: p.batt_voltage_v,
            batt_current_a: p.batt_current_a,
            batt_remaining_pct: -1,
            batt_healthy: p.batt_healthy,
            vdd_5v_v: p.vdd_5v_v,
            vservo_v: p.vservo_v,
            usb_connected: usb,
            gps_fix_type: self.gps_fix_type,
            gps_sats: self.gps_sats,
            gps_lat_e7: self.gps_lat_e7,
            gps_lon_e7: self.gps_lon_e7,
            gps_alt_mm: self.gps_alt_mm,
            gps_eph: (self.gps_pdop * 100.0).clamp(0.0, u16::MAX as f32) as u16,
            gps_epv: u16::MAX,
            gps_vel_cms: (self.gps_groundspeed_mps * 100.0).clamp(0.0, u16::MAX as f32) as u16,
            gps_cog_cdeg: u16::MAX,
            gps_has_origin: self.home_valid,
            home_lat_e7: self.home_lat_e7,
            home_lon_e7: self.home_lon_e7,
            home_alt_mm: self.home_alt_mm,
            home_valid: self.home_valid,
            target_att_q: self.target_att_wxyz,
            target_rates_rad_s: self.gyro_rad_s,
            target_thrust: self.target_thrust,
            ekf_variances: self.ekf_variances,
            ekf_flags: 0,
            vibe_mps2: self.vibe_mps2,
            vibe_clips: [self.clip_count, 0, 0],
            cpu_load_permille: cpu,
            free_mem_bytes: free,
            throttle_pct: if self.armed {
                self.pwm_us[0].saturating_sub(1000) / 10
            } else {
                0
            },
        }
    }
}

pub(crate) const FW_BANNER: &str = "ArduCopter V4.6.0-RustPilot (v1.0.0)";
pub(crate) const PLATFORM_BANNER: &str = "ChibiOS-compat: RustPilot STM32H743 RevV 480MHz";
pub(crate) const BOARD_NAME: &str = "CUAV-X7Plus";

pub(crate) fn build_telemetry_board_info() -> rp_ap_compat::telemetry::TelemetryBoardInfo {
    let sd_ready = sdlog::SD_MODE_CODE.load(Ordering::Relaxed) == 1;
    read_hw_summary().to_telemetry_board_info(
        FW_BANNER,
        if cfg!(feature = "renode-sim") {
            "ChibiOS-compat: RustPilot STM32H743 Renode Co-Sim"
        } else {
            PLATFORM_BANNER
        },
        BOARD_NAME,
        sd_ready,
        cfg!(feature = "renode-sim"),
    )
}

pub(crate) fn build_telemetry_input(
    snap: &rt_loop::RtSnapshot,
    usb_connected: bool,
) -> rp_ap_compat::telemetry::TelemetrySnapshotInput {
    snap.to_telemetry_input(
        &rt_loop::to_runtime_power(rp_hal_stm32::power_adc::read_power_readings()),
        usb_connected,
        snap.rc_rssi,
        120,
        380_000,
    )
}

pub(crate) fn push_reply_slice(sink: MavLinkSink, frame: &[u8]) {
    let mut buf = [0u8; 280];
    let len = frame.len().min(buf.len());
    buf[..len].copy_from_slice(&frame[..len]);
    push_reply_to(sink, buf, len);
}

pub(crate) fn send_ardupilot_banner(sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    let params = rt_loop::read_current_params();
    let board = build_telemetry_board_info();
    telemetry::emit_ardupilot_banner(&board, &params, sys_id, seq, |f| push_reply_slice(sink, f));
}
pub(crate) fn send_autopilot_version(sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    telemetry::emit_autopilot_version(sys_id, seq, rp_hal_stm32::boot::stm32_uid_u64(), |f| {
        push_reply_slice(sink, f)
    });
}
pub(crate) fn send_protocol_version(sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    telemetry::emit_protocol_version(sys_id, seq, |f| push_reply_slice(sink, f));
}
pub(crate) fn send_home_position(
    sink: MavLinkSink,
    sys_id: u8,
    seq: &mut u8,
    snap: &rt_loop::RtSnapshot,
    usb_connected: bool,
) {
    let input = build_telemetry_input(snap, usb_connected);
    telemetry::emit_home_position(sys_id, seq, &input, |f| push_reply_slice(sink, f));
}
pub(crate) fn send_sensor_offsets(
    sink: MavLinkSink,
    sys_id: u8,
    seq: &mut u8,
    snap: &rt_loop::RtSnapshot,
    params: &CoreParams,
    usb_connected: bool,
) {
    let input = build_telemetry_input(snap, usb_connected);
    telemetry::emit_sensor_offsets(sys_id, seq, &input, params, |f| push_reply_slice(sink, f));
}
pub(crate) fn send_attitude_target(
    sink: MavLinkSink,
    sys_id: u8,
    seq: &mut u8,
    boot_ms: u32,
    snap: &rt_loop::RtSnapshot,
    usb_connected: bool,
) {
    let input = build_telemetry_input(snap, usb_connected);
    telemetry::emit_attitude_target(sys_id, seq, boot_ms, &input, |f| push_reply_slice(sink, f));
}
