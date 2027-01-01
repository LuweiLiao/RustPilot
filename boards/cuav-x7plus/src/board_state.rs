use core::cell::RefCell;
use core::sync::atomic::Ordering;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::mutex::Mutex;
use heapless::String;
use rp_ap_compat::mavftp::MavFtpServer;
use rp_ap_compat::mavlink_ext::encode_statustext;
use rp_ap_compat::mavlink_signing::{MavlinkSigner, MavlinkSigningConfig, UnsignedPolicy};
use rp_ap_compat::telemetry::{self, TelemetrySnapshotInput};
use rp_logger::BlackboxStore;
use rp_params::CoreParams;
use rp_runtime::gcs::SigningRejectCounters;
use rp_runtime::state::BoardHwSummary;

pub(crate) use crate::board_flags::*;
use crate::{rt_loop, sdlog};

pub(crate) use crate::gcs_host::X7GcsHost;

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

pub(crate) static BOOT_REPORT: Mutex<CriticalSectionRawMutex, String<896>> =
    Mutex::new(String::new());
pub(crate) static BLACKBOX: Mutex<CriticalSectionRawMutex, BlackboxStore<32768>> =
    Mutex::new(BlackboxStore::new());
pub(crate) static MAVFTP: Mutex<CriticalSectionRawMutex, MavFtpServer<4>> =
    Mutex::new(MavFtpServer::new());
pub(crate) static GCS_MISSION: Mutex<
    CriticalSectionRawMutex,
    Option<rp_runtime::state::GcsMissionState>,
> = Mutex::new(None);

pub(crate) use rp_runtime::gcs::MavLinkSink;

/// MAVLink v2 签名：默认关闭（Mission Planner / Renode 照常通信），配置密钥后
/// `X7GcsHost::verify_inbound_signature` 对 USB 与 TELEM1 的每一帧入站数据验签。
pub(crate) struct SigningGate {
    pub(crate) signer: MavlinkSigner<8>,
    pub(crate) rejects: SigningRejectCounters,
}
pub(crate) static SIGNING: BlockingMutex<CriticalSectionRawMutex, RefCell<SigningGate>> =
    BlockingMutex::new(RefCell::new(SigningGate {
        signer: MavlinkSigner::new(MavlinkSigningConfig {
            enabled: false,
            secret_key: [0; 32],
            accept_unsigned_policy: UnsignedPolicy::AllowNonCritical,
        }),
        rejects: SigningRejectCounters {
            invalid_length: 0,
            invalid_signature: 0,
            replay: 0,
            timestamp_skew: 0,
            unsigned_rejected: 0,
        },
    }));

/// 启用签名并装入密钥（配置入口，例如 `SETUP_SIGNING` 或 FRAM 中保存的密钥）。
#[allow(dead_code)]
pub(crate) fn configure_signing(key: [u8; 32], policy: UnsignedPolicy) {
    SIGNING.lock(|g| {
        g.borrow_mut().signer = MavlinkSigner::new(MavlinkSigningConfig {
            enabled: true,
            secret_key: key,
            accept_unsigned_policy: policy,
        })
    });
}

/// 被签名门禁丢弃的入站帧计数。
#[allow(dead_code)]
pub(crate) fn signing_rejects() -> SigningRejectCounters {
    SIGNING.lock(|g| g.borrow().rejects)
}

/// 启动探测到的板载硬件摘要（供 ArduPilot 标准 `STATUSTEXT` 横幅与 `SCALED_PRESSURE2` 使用）
pub(crate) type HwSummary = BoardHwSummary;

#[inline]
pub(crate) fn read_hw_summary() -> HwSummary {
    STATUS.hw_summary.lock(|c| c.get())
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
    TELEMETRY.reply_seq.fetch_add(1, Ordering::Relaxed)
}

pub(crate) fn push_reply(buf: [u8; 280], len: usize) {
    let _ = REPLY.usb.try_send(MavReplyFrame { buf, len });
}

pub(crate) fn push_reply_to(sink: MavLinkSink, buf: [u8; 280], len: usize) {
    match sink {
        MavLinkSink::Usb => {
            let _ = REPLY.usb.try_send(MavReplyFrame { buf, len });
        }
        MavLinkSink::Telem1 => {
            let _ = REPLY.telem1.try_send(MavReplyFrame { buf, len });
        }
    }
}

pub(crate) fn push_statustext(severity: u8, text: &str) {
    let sys_id = active_sys_id();
    let mut buf = [0u8; 280];
    if let Some(n) = encode_statustext(sys_id, 1, next_async_reply_seq(), severity, text, &mut buf)
    {
        push_reply(buf, n);
        let _ = REPLY.telem1.try_send(MavReplyFrame { buf, len: n });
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

pub(crate) const FW_BANNER: &str = "ArduCopter V4.6.0-RustPilot (v1.0.0)";
pub(crate) const PLATFORM_BANNER: &str = "ChibiOS-compat: RustPilot STM32H743 RevV 480MHz";
pub(crate) use crate::board_generated::BOARD_NAME;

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
) -> TelemetrySnapshotInput {
    let power = rt_loop::to_runtime_power(rp_hal_stm32::power_adc::read_power_readings());
    let cpu = rt_loop::p1_cpu_load_permille();
    let mut input = snap.to_telemetry_input(&power, usb_connected, snap.rc_rssi, cpu, 380_000);
    // 周期遥测的剩余电量一直按未知上报。
    input.batt_remaining_pct = -1;
    input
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
