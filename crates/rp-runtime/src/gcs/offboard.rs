//! Routing of offboard attitude and position target messages.

use super::GcsHost;
use crate::state::GuidedAttitudeCommand;
use rp_ap_compat::mavlink_common::CommonInbound;
use rp_math::{BodyFrd, Quat, WorldNed};
use rp_vehicles::FlightMode;

pub fn handle_common_offboard_frame<H: GcsHost>(h: &mut H, common: CommonInbound) {
    match common {
        CommonInbound::SetAttitudeTarget(t) => {
            if t.target_system != 0 && t.target_system != h.sys_id() {
                return;
            }
            let q = Quat::<BodyFrd, WorldNed>::from_wxyz_normalized(t.q[0], t.q[1], t.q[2], t.q[3]);
            h.request_guided_attitude(GuidedAttitudeCommand {
                target_att: q,
                collective_thrust: t.thrust.clamp(0.0, 1.0),
                attitude_mode: if t.type_mask & 0x80 != 0 {
                    rp_control::AttitudeControlMode::RateOnly
                } else {
                    rp_control::AttitudeControlMode::GeometricSo3
                },
            });
        }
        CommonInbound::SetPositionTargetLocalNed(t) => {
            if t.target_system != 0 && t.target_system != h.sys_id() {
                return;
            }
            let s = h.read_snapshot();
            let p = if t.type_mask & 7 == 0 {
                t.position_ned
            } else {
                [
                    s.pos_ned[0] + t.velocity_ned[0] * 0.1,
                    s.pos_ned[1] + t.velocity_ned[1] * 0.1,
                    s.pos_ned[2] + t.velocity_ned[2] * 0.1,
                ]
            };
            h.request_guided_target_ned(p);
        }
        CommonInbound::SetPositionTargetGlobalInt(t) => {
            if t.target_system != 0 && t.target_system != h.sys_id() {
                return;
            }
            let s = h.read_snapshot();
            let relative_alt = matches!(t.coordinate_frame, 3 | 6 | 11);
            let (lat0, lon0, alt0) = if s.home_valid {
                (s.home_lat_e7, s.home_lon_e7, s.home_alt_mm as f32 * 0.001)
            } else {
                (s.gps_lat_e7, s.gps_lon_e7, s.gps_alt_mm as f32 * 0.001)
            };
            let lat_rad = (lat0 as f32) * 1.0e-7 * core::f32::consts::PI / 180.0;
            let north_m = (t.latitude_e7 - lat0) as f32 * 1.0e-7 * 111_319.5;
            let east_m = (t.longitude_e7 - lon0) as f32 * 1.0e-7 * 111_319.5 * libm::cosf(lat_rad);
            let altitude_m = if relative_alt {
                alt0 + t.altitude_m
            } else {
                t.altitude_m
            };
            h.request_guided_target_ned([north_m, east_m, -(altitude_m - alt0)])
        }
        CommonInbound::CommandInt(c)
            if c.command == 21 && (c.target_system == 0 || c.target_system == h.sys_id()) =>
        {
            h.request_mode_switch(FlightMode::Land);
        }
        CommonInbound::CommandInt(c)
            if c.command == 20 && (c.target_system == 0 || c.target_system == h.sys_id()) =>
        {
            h.request_mode_switch(FlightMode::Rtl);
        }
        _ => {}
    }
}
