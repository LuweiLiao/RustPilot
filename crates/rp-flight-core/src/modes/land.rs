//! Landing mode controller and landing detector integration.

use super::*;

impl FlightModeManager {
    pub(super) fn update_land(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        if vehicle_class == VehicleClass::FixedWing {
            // 固定翼进近滑降
            let cur_alt = -state.pos_ned.z();
            let runway_distance =
                horiz_dist([state.pos_ned.x(), state.pos_ned.y()], self.target_pos_ne);
            let landing = self.fixed_wing_landing.update(
                dt,
                cur_alt,
                effective_airspeed(state),
                runway_distance,
            );
            let bearing = heading_ne_to_bearing_rad(self.target_heading_ne);
            let roll = self
                .l1
                .update_heading_hold(bearing, [state.vel_ned.x(), state.vel_ned.y()]);
            let tecs = self.tecs.update(
                dt,
                landing.target_altitude_m,
                landing.target_airspeed_mps,
                cur_alt,
                -state.vel_ned.z(),
                effective_airspeed(state),
            );
            let flare = matches!(
                landing.phase,
                FixedWingLandingPhase::Flare
                    | FixedWingLandingPhase::Rollout
                    | FixedWingLandingPhase::Complete
            );
            return AttitudeRateSetpoint {
                target_att: quat_from_heading_and_bank_pitch(
                    self.target_heading_ne,
                    roll,
                    if flare {
                        landing.pitch_rad
                    } else {
                        tecs.pitch_rad
                    },
                ),
                target_rate_ff: [0.0; 3],
                attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
                yaw_weight: 1.0,
                collective_thrust: 0.0,
                forward_thrust: if landing.complete || cur_alt < 1.0 {
                    0.0
                } else if flare {
                    landing.throttle.min(tecs.throttle)
                } else {
                    tecs.throttle
                },
                force_body_ff: [0.0; 3],
                tilt_angle_rad: 0.0,
            };
        }

        let vtol_aux = if is_vtol(vehicle_class) {
            self.vtol.request_multicopter();
            let b = self.vtol.update(dt, state.airspeed_mps);
            vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad)
        } else {
            0.0
        };

        let mut target_att = if state.position_healthy {
            self.mc_nav.update_horizontal_pos_quat(
                dt,
                self.target_pos_ne,
                [state.pos_ned.x(), state.pos_ned.y()],
                [state.vel_ned.x(), state.vel_ned.y()],
                self.target_heading_ne,
                params.wpnav_speed_mps.min(3.0),
            )
        } else {
            quat_from_heading_and_stick_tilt(
                self.target_heading_ne,
                clamp_f32(rc.roll, -1.0, 1.0) * 0.25,
                clamp_f32(rc.pitch, -1.0, 1.0) * 0.25,
            )
        };

        let landing_cmd = self.precision_landing.update(dt, -state.pos_ned.z());
        if landing_cmd.target_visible {
            let body_x = state.att_b2n.body_x_in_to();
            let body_y = state.att_b2n.body_y_in_to();
            self.target_pos_ne[0] += (body_x[0] * landing_cmd.lateral_velocity_body_mps[0]
                + body_y[0] * landing_cmd.lateral_velocity_body_mps[1])
                * dt;
            self.target_pos_ne[1] += (body_x[1] * landing_cmd.lateral_velocity_body_mps[0]
                + body_y[1] * landing_cmd.lateral_velocity_body_mps[1])
                * dt;
            if state.position_healthy {
                target_att = self.mc_nav.update_horizontal_pos_quat(
                    dt,
                    self.target_pos_ne,
                    [state.pos_ned.x(), state.pos_ned.y()],
                    [state.vel_ned.x(), state.vel_ned.y()],
                    self.target_heading_ne,
                    params.wpnav_speed_mps.min(3.0),
                );
            }
        }

        let tilt_cos = state.body_z_ned()[2];
        let collective =
            self.mc_nav
                .update_climb_rate(dt, -self.land_descent_mps, -state.vel_ned.z(), tilt_cos);
        let landed = self.landing_detector.update(
            dt,
            state.vel_ned.z(),
            collective,
            self.mc_nav.hover_throttle(),
        );
        if landed && self.armed {
            self.auto_disarm_request = true;
        }

        AttitudeRateSetpoint {
            target_att,
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: if landed { 0.0 } else { collective },
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: vtol_aux,
        }
    }
}
