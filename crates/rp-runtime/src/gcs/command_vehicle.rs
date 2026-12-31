//! Vehicle level `COMMAND_LONG` ids: camera, home, servo, speed, storage and navigation.

use super::{command_am32, GcsHost, MavLinkSink};
use super::{
    MAV_CMD_AM32_READ_PARAMS, MAV_CMD_AM32_SET_DIRECTION, MAV_CMD_AM32_WRITE_PARAM,
    MAV_CMD_DO_CHANGE_SPEED, MAV_CMD_DO_DIGICAM_CONTROL, MAV_CMD_DO_MOUNT_CONTROL,
    MAV_CMD_DO_SET_HOME, MAV_CMD_DO_SET_MODE, MAV_CMD_DO_SET_SERVO, MAV_CMD_MISSION_START,
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_PREFLIGHT_STORAGE,
    MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES,
};
use rp_ap_compat::mavlink_ardupilot::{MAV_CMD_DO_SEND_BANNER, MAV_CMD_SET_MESSAGE_INTERVAL};
use rp_ap_compat::mavlink_ext::{MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_RESULT_UNSUPPORTED};
use rp_ap_compat::telemetry::{emit_ardupilot_banner, emit_autopilot_version, emit_home_position};
use rp_vehicles::FlightMode;

pub(super) async fn vehicle_command<H: GcsHost>(
    h: &mut H,
    command: u16,
    params: [f32; 7],
    seq: &mut u8,
    sink: MavLinkSink,
) -> u8 {
    match command {
        MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES => {
            emit_autopilot_version(h.sys_id(), seq, h.uid_u64(), |x| h.send_reply(sink, x));
            MAV_RESULT_ACCEPTED
        }
        MAV_CMD_DO_SEND_BANNER => {
            let p = h.get_core_params().await;
            let b = h.board_info();
            emit_ardupilot_banner(&b, &p, h.sys_id(), seq, |x| h.send_reply(sink, x));
            MAV_RESULT_ACCEPTED
        }
        MAV_CMD_SET_MESSAGE_INTERVAL => MAV_RESULT_ACCEPTED,
        MAV_CMD_DO_DIGICAM_CONTROL => {
            if params[0] >= 0.5 {
                h.trigger_camera();
                h.broadcast_statustext(6, "Camera trigger");
            }
            MAV_RESULT_ACCEPTED
        }
        MAV_CMD_DO_MOUNT_CONTROL => MAV_RESULT_ACCEPTED,
        MAV_CMD_AM32_SET_DIRECTION => command_am32::set_direction(h, params),
        MAV_CMD_AM32_READ_PARAMS => command_am32::read_params(h, params),
        MAV_CMD_AM32_WRITE_PARAM => command_am32::write_param(h, params),
        MAV_CMD_DO_SET_HOME => set_home(h, params, seq, sink),
        MAV_CMD_DO_SET_SERVO => {
            if h.set_aux_servo_override(params[0].max(0.0) as u8, params[1].max(0.0) as u16) {
                MAV_RESULT_ACCEPTED
            } else {
                MAV_RESULT_DENIED
            }
        }
        MAV_CMD_DO_CHANGE_SPEED => {
            if params[1].is_finite() && (0.5..=25.0).contains(&params[1]) {
                // `MAV_CMD_DO_CHANGE_SPEED` param2 is in m/s; `WPNAV_SPEED` is in ArduPilot cm/s.
                let _ = h.set_core_param("WPNAV_SPEED", params[1] * 100.0).await;
                MAV_RESULT_ACCEPTED
            } else {
                MAV_RESULT_DENIED
            }
        }
        MAV_CMD_PREFLIGHT_STORAGE => match params[0].max(0.0) as u8 {
            0 => MAV_RESULT_ACCEPTED,
            1 => {
                h.save_params_to_nv().await;
                h.broadcast_statustext(6, "Parameters saved to FRAM");
                MAV_RESULT_ACCEPTED
            }
            2 => {
                h.reset_params_to_defaults().await;
                h.broadcast_statustext(4, "Parameters reset to defaults");
                MAV_RESULT_ACCEPTED
            }
            _ => MAV_RESULT_UNSUPPORTED,
        },
        MAV_CMD_NAV_RETURN_TO_LAUNCH => {
            h.request_mode_switch(FlightMode::Rtl);
            MAV_RESULT_ACCEPTED
        }
        MAV_CMD_NAV_LAND => {
            h.request_mode_switch(FlightMode::Land);
            MAV_RESULT_ACCEPTED
        }
        MAV_CMD_NAV_TAKEOFF => takeoff(h, params),
        MAV_CMD_MISSION_START => {
            h.request_mode_switch(FlightMode::Auto);
            MAV_RESULT_ACCEPTED
        }
        MAV_CMD_DO_SET_MODE => {
            let s = h.read_snapshot();
            let custom = params[1].max(0.0) as u32;
            if let Some(mode) = rp_vehicles::from_ardupilot_custom_mode(s.vehicle_class, custom) {
                h.request_mode_switch(mode);
                h.log_mode_change(custom as u8, 2).await;
                MAV_RESULT_ACCEPTED
            } else {
                MAV_RESULT_DENIED
            }
        }
        _ => MAV_RESULT_UNSUPPORTED,
    }
}

fn set_home<H: GcsHost>(h: &mut H, params: [f32; 7], seq: &mut u8, sink: MavLinkSink) -> u8 {
    let s = h.read_snapshot();
    let (lat, lon, alt) = if params[0] >= 0.5 {
        (s.gps_lat_e7, s.gps_lon_e7, s.alt_m)
    } else {
        (
            (params[4] * 1e7) as i32,
            (params[5] * 1e7) as i32,
            params[6],
        )
    };
    h.request_set_home(lat, lon, alt);
    let mut hs = s;
    hs.home_lat_e7 = lat;
    hs.home_lon_e7 = lon;
    hs.home_alt_mm = (alt * 1000.0) as i32;
    let ti = hs.to_telemetry_input(
        &h.read_power(),
        h.usb_connected(),
        h.rc_rssi(),
        h.cpu_load_permille(),
        h.free_mem_bytes(),
    );
    emit_home_position(h.sys_id(), seq, &ti, |x| h.send_reply(sink, x));
    MAV_RESULT_ACCEPTED
}

fn takeoff<H: GcsHost>(h: &mut H, params: [f32; 7]) -> u8 {
    let s = h.read_snapshot();
    if !s.armed {
        h.broadcast_statustext(3, "PreArm: Vehicle not armed");
        MAV_RESULT_DENIED
    } else {
        h.request_guided_target_ned([
            s.pos_ned[0],
            s.pos_ned[1],
            -if params[6].is_finite() && params[6] > 0.5 {
                params[6].clamp(1.0, 200.0)
            } else {
                10.0
            },
        ]);
        h.request_mode_switch(FlightMode::Guided);
        MAV_RESULT_ACCEPTED
    }
}
