//! `MAV_CMD_REQUEST_MESSAGE`: emits the single message the ground station asked for.

use super::{GcsHost, MavLinkSink, MSG_ID_AUTOPILOT_VERSION_U32};
use rp_ap_compat::mavlink_ardupilot::{
    MSG_ID_ATTITUDE_TARGET, MSG_ID_GPS_GLOBAL_ORIGIN, MSG_ID_HOME_POSITION,
    MSG_ID_PROTOCOL_VERSION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::mavlink_ext::*;
use rp_ap_compat::telemetry::{
    emit_ardupilot_banner, emit_attitude_target, emit_autopilot_version, emit_home_position,
    emit_protocol_version, emit_sensor_offsets,
};

pub(super) async fn request_message<H: GcsHost>(
    h: &mut H,
    message_id: u32,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    match message_id {
        MSG_ID_AUTOPILOT_VERSION_U32 => {
            emit_autopilot_version(h.sys_id(), seq, h.uid_u64(), |x| h.send_reply(sink, x))
        }
        MSG_ID_PROTOCOL_VERSION => {
            emit_protocol_version(h.sys_id(), seq, |x| h.send_reply(sink, x))
        }
        MSG_ID_HOME_POSITION | MSG_ID_GPS_GLOBAL_ORIGIN => {
            let s = h.read_snapshot().to_telemetry_input(
                &h.read_power(),
                h.usb_connected(),
                h.rc_rssi(),
                h.cpu_load_permille(),
                h.free_mem_bytes(),
            );
            emit_home_position(h.sys_id(), seq, &s, |x| h.send_reply(sink, x));
        }
        MSG_ID_SENSOR_OFFSETS => {
            let s = h.read_snapshot().to_telemetry_input(
                &h.read_power(),
                h.usb_connected(),
                h.rc_rssi(),
                h.cpu_load_permille(),
                h.free_mem_bytes(),
            );
            emit_sensor_offsets(h.sys_id(), seq, &s, &h.read_current_params(), |x| {
                h.send_reply(sink, x)
            });
        }
        MSG_ID_ATTITUDE_TARGET => {
            let s = h.read_snapshot().to_telemetry_input(
                &h.read_power(),
                h.usb_connected(),
                h.rc_rssi(),
                h.cpu_load_permille(),
                h.free_mem_bytes(),
            );
            emit_attitude_target(h.sys_id(), seq, (h.now_us() / 1000) as u32, &s, |x| {
                h.send_reply(sink, x)
            });
        }
        MSG_ID_STATUSTEXT => {
            let p = h.get_core_params().await;
            let b = h.board_info();
            emit_ardupilot_banner(&b, &p, h.sys_id(), seq, |x| h.send_reply(sink, x));
        }
        _ => {}
    }
}
