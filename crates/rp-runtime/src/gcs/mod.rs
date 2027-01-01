//! Board independent MAVLink command router.
//!
//! This module contains only protocol decisions.  Hardware access is supplied by
//! [`GcsHost`], which keeps the router usable by boards and by the simulator.

#![forbid(unsafe_code)]

mod command_am32;
mod command_messages;
mod command_vehicle;
mod commands;
mod host;
#[cfg(test)]
mod inbound_gate_tests;
mod mission;
#[cfg(test)]
mod mock_host;
mod offboard;
mod params_logs;
mod service;
mod signing;
#[cfg(test)]
mod signing_tests;
#[cfg(test)]
mod tests;

pub use host::GcsHost;
pub use offboard::handle_common_offboard_frame;
pub use service::handle_service_frame;
pub use signing::{
    dispatch_inbound_frame, handle_signed_gcs_frame, InboundOutcome, SigningRejectCounters,
};

use crate::state::CalCommand;
use commands::command_long;
use rp_ap_compat::mavlink_gcs::*;
use rp_ap_compat::telemetry::emit_ardupilot_banner;
use rp_estimator::AccelFace;

pub const MAV_CMD_DO_SET_MODE: u16 = 176;
pub const MAV_CMD_DO_SET_HOME: u16 = 179;
pub const MAV_CMD_DO_SET_SERVO: u16 = 183;
pub const MAV_CMD_DO_CHANGE_SPEED: u16 = 178;
pub const MAV_CMD_PREFLIGHT_STORAGE: u16 = 245;
pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;
pub const MAV_CMD_NAV_LAND: u16 = 21;
pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;
pub const MAV_CMD_MISSION_START: u16 = 30001;
pub const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
pub const MSG_ID_AUTOPILOT_VERSION_U32: u32 = 148;
pub const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
pub const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;
pub const MAV_CMD_AM32_SET_DIRECTION: u16 = 42430;
pub const MAV_CMD_AM32_READ_PARAMS: u16 = 42431;
pub const MAV_CMD_AM32_WRITE_PARAM: u16 = 42432;
pub const AM32_EEPROM_LEN: usize = 192;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MavLinkSink {
    Usb,
    Telem1,
}

pub async fn handle_gcs_frame<H: GcsHost>(
    h: &mut H,
    frame: GcsInboundFrame,
    raw: &[u8],
    seq: &mut u8,
    sink: MavLinkSink,
) {
    match frame {
        GcsInboundFrame::Heartbeat { .. } | GcsInboundFrame::RequestDataStream(_) => {
            if !h.mark_banner_sent(sink) {
                let p = h.get_core_params().await;
                let b = h.board_info();
                emit_ardupilot_banner(&b, &p, h.sys_id(), seq, |x| h.send_reply(sink, x));
            }
        }
        GcsInboundFrame::ParamRequestList { .. } => h.schedule_param_dump(sink),
        GcsInboundFrame::ParamRequestRead(r) => params_logs::param_read(h, r, seq, sink).await,
        GcsInboundFrame::ParamSet {
            name_buf,
            name_len,
            value,
            ..
        } => params_logs::param_set(h, &name_buf[..name_len], value, sink).await,
        GcsInboundFrame::RcChannelsOverride(o) => {
            if o.chan_raw[..4].iter().any(|&v| (800..=2200).contains(&v)) {
                let mut c = [u16::MAX; 18];
                c[..8].copy_from_slice(&o.chan_raw);
                h.apply_rc_override(c)
            }
        }
        GcsInboundFrame::SetMode(m) => {
            if m.target_system == 0 || m.target_system == h.sys_id() {
                let snap = h.read_snapshot();
                if let Some(mode) =
                    rp_vehicles::from_ardupilot_custom_mode(snap.vehicle_class, m.custom_mode)
                {
                    h.request_mode_switch(mode);
                    h.log_mode_change(
                        rp_vehicles::to_ardupilot_custom_mode(snap.vehicle_class, mode) as u8,
                        1,
                    )
                    .await;
                }
            }
        }
        GcsInboundFrame::CommandLong(c) => command_long(h, c, seq, sink).await,
        GcsInboundFrame::MissionRequestList(r) => mission::request_list(h, r, seq, sink).await,
        GcsInboundFrame::MissionRequestInt(r) => mission::request_int(h, r, seq, sink).await,
        GcsInboundFrame::MissionCount(m) => mission::count(h, m, seq, sink).await,
        GcsInboundFrame::MissionItemInt(i) => mission::item_int(h, i, seq, sink).await,
        GcsInboundFrame::MissionClearAll(c) => mission::clear_all(h, c, seq, sink).await,
        GcsInboundFrame::CommandAck { command, .. } if command == MAV_CMD_ACCELCAL_VEHICLE_POS => {
            if let Some(face) = AccelFace::from_mavlink_pos(h.take_pending_accel_face()) {
                h.request_calibration(CalCommand::AccelFace(face));
            }
        }
        GcsInboundFrame::Timesync(t) if t.tc1 == 0 => params_logs::timesync(h, t, seq, sink),
        GcsInboundFrame::LogRequestList(_r) => params_logs::log_list(h, seq, sink).await,
        GcsInboundFrame::LogRequestData(r) => params_logs::log_data(h, r),
        GcsInboundFrame::SetGpsGlobalOrigin(o) => params_logs::set_global_origin(h, o, seq, sink),
        GcsInboundFrame::LogRequestEnd { .. } => h.stop_log_download_job(),
        GcsInboundFrame::LogErase { .. } => h.erase_logs().await,
        GcsInboundFrame::FileTransferProtocol { msg: _, .. } => {
            params_logs::mavftp(h, raw, seq, sink).await
        }
        GcsInboundFrame::CommandAck { .. } | GcsInboundFrame::Timesync(_) => {}
    }
}
