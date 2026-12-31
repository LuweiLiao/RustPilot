//! Fixed-wing modes and navigation helpers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_fbwa(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur_h = state.att_b2n.heading_ne();
        let roll = clamp_f32(rc.roll, -1.0, 1.0) * self.l1.config.max_bank_rad;
        let pitch = clamp_f32(
            rc.pitch * self.tecs.config.max_pitch_rad,
            self.tecs.config.min_pitch_rad,
            self.tecs.config.max_pitch_rad,
        );
        let yaw_ff = clamp_f32(rc.yaw, -1.0, 1.0) * self.max_yaw_rate_rad_s;
        let thr = clamp_f32(rc.throttle, 0.0, 1.0);
        let target_att = quat_from_heading_and_bank_pitch(cur_h, roll, pitch);

        if is_vtol(vehicle_class) {
            self.vtol.request_fixed_wing();
            let blend = self.vtol.update(dt, state.airspeed_mps);
            let tilt_cos = state.body_z_ned()[2];
            let mc_lift = if blend.mc_weight > 0.02 {
                self.mc_nav.update_altitude(
                    dt,
                    self.target_alt_m,
                    -state.pos_ned.z(),
                    -state.vel_ned.z(),
                    tilt_cos,
                ) * blend.mc_weight
            } else {
                0.0
            };
            return AttitudeRateSetpoint {
                target_att,
                target_rate_ff: [0.0, 0.0, yaw_ff],
                attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
                yaw_weight: 1.0,
                collective_thrust: mc_lift,
                forward_thrust: thr.max(0.6 * (1.0 - blend.fw_weight)),
                force_body_ff: [0.0; 3],
                tilt_angle_rad: vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad),
            };
        }

        AttitudeRateSetpoint {
            target_att,
            target_rate_ff: [0.0, 0.0, yaw_ff],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: 0.0,
            forward_thrust: thr,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    pub(super) fn update_cruise(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let roll_stick = apply_deadzone(rc.roll, 0.06);
        let pitch_stick = apply_deadzone(rc.pitch, 0.06);
        self.target_heading_ne = rotate_heading_ne(self.target_heading_ne, roll_stick * 0.6 * dt);
        self.target_alt_m += pitch_stick * self.tecs.config.max_climb_mps * dt;

        let bearing = heading_ne_to_bearing_rad(self.target_heading_ne);
        let roll = self
            .l1
            .update_heading_hold(bearing, [state.vel_ned.x(), state.vel_ned.y()]);
        let tecs = self.tecs.update(
            dt,
            self.target_alt_m,
            self.tecs.config.cruise_airspeed_mps,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            effective_airspeed(state),
        );

        let (collective, aux) = if is_vtol(vehicle_class) {
            self.vtol.request_fixed_wing();
            let b = self.vtol.update(dt, state.airspeed_mps);
            let mc_lift = if b.mc_weight > 0.02 {
                self.mc_nav.update_altitude(
                    dt,
                    self.target_alt_m,
                    -state.pos_ned.z(),
                    -state.vel_ned.z(),
                    state.body_z_ned()[2],
                ) * b.mc_weight
            } else {
                0.0
            };
            (
                mc_lift,
                vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad),
            )
        } else {
            (0.0, 0.0)
        };

        AttitudeRateSetpoint {
            target_att: quat_from_heading_and_bank_pitch(
                self.target_heading_ne,
                roll,
                tecs.pitch_rad,
            ),
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: collective,
            forward_thrust: tecs.throttle,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: aux,
        }
    }

    pub(super) fn fly_mc_to_point(
        &mut self,
        dt: f32,
        target_ne: [f32; 2],
        target_alt_m: f32,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let cur_ne = [state.pos_ned.x(), state.pos_ned.y()];
        let dist = horiz_dist(cur_ne, target_ne);
        if dist > params.wpnav_radius_m.max(1.5) {
            self.target_heading_ne =
                normalize_ne([target_ne[0] - cur_ne[0], target_ne[1] - cur_ne[1]]);
        }

        let target_att = self.mc_nav.update_horizontal_pos_quat(
            dt,
            target_ne,
            cur_ne,
            [state.vel_ned.x(), state.vel_ned.y()],
            self.target_heading_ne,
            params.wpnav_speed_mps.max(1.0),
        );
        let tilt_cos = state.body_z_ned()[2];
        let collective = self.mc_nav.update_altitude(
            dt,
            target_alt_m,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            tilt_cos,
        );
        AttitudeRateSetpoint {
            target_att,
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: collective,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    pub(super) fn fly_fw_leg(
        &mut self,
        dt: f32,
        prev_ne: [f32; 2],
        next_ne: [f32; 2],
        target_alt_m: f32,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let roll = self.l1.update_waypoint(
            prev_ne,
            next_ne,
            [state.pos_ned.x(), state.pos_ned.y()],
            [state.vel_ned.x(), state.vel_ned.y()],
        );
        let tecs = self.tecs.update(
            dt,
            target_alt_m,
            self.tecs.config.cruise_airspeed_mps,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            effective_airspeed(state),
        );
        let nav_h = bearing_rad_to_heading_ne(self.l1.nav_bearing_rad());
        AttitudeRateSetpoint {
            target_att: quat_from_heading_and_bank_pitch(nav_h, roll, tecs.pitch_rad),
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: 0.0,
            forward_thrust: tecs.throttle,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    pub(super) fn fly_fw_loiter(
        &mut self,
        dt: f32,
        center_ne: [f32; 2],
        target_alt_m: f32,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let roll = self.l1.update_loiter(
            center_ne,
            self.fw_loiter_radius_m,
            true,
            [state.pos_ned.x(), state.pos_ned.y()],
            [state.vel_ned.x(), state.vel_ned.y()],
        );
        let tecs = self.tecs.update(
            dt,
            target_alt_m,
            self.tecs.config.cruise_airspeed_mps,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            effective_airspeed(state),
        );
        let nav_h = bearing_rad_to_heading_ne(self.l1.nav_bearing_rad());
        AttitudeRateSetpoint {
            target_att: quat_from_heading_and_bank_pitch(nav_h, roll, tecs.pitch_rad),
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: 0.0,
            forward_thrust: tecs.throttle,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn fly_nav_leg_for_vehicle(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        prev_ne: [f32; 2],
        next_ne: [f32; 2],
        target_alt_m: f32,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        if vehicle_class == VehicleClass::FixedWing {
            return self.fly_fw_leg(dt, prev_ne, next_ne, target_alt_m, state);
        }
        if is_vtol(vehicle_class) {
            let blend = self.vtol.update(dt, state.airspeed_mps);
            let mut sp = match blend.phase {
                VtolPhase::FixedWing => self.fly_fw_leg(dt, prev_ne, next_ne, target_alt_m, state),
                VtolPhase::Multicopter => {
                    self.fly_mc_to_point(dt, next_ne, target_alt_m, state, params)
                }
                VtolPhase::TransitionToFw | VtolPhase::TransitionToMc => {
                    let mc = self.fly_mc_to_point(dt, next_ne, target_alt_m, state, params);
                    let fw = self.fly_fw_leg(dt, prev_ne, next_ne, target_alt_m, state);
                    // 在 $SO(3)$ 流形上使用 SLERP 沿最短测地弧平滑过渡（含尾座式 ±90° 俯仰过渡无奇点）
                    AttitudeRateSetpoint {
                        target_att: mc.target_att.slerp(fw.target_att, blend.fw_weight),
                        target_rate_ff: [0.0; 3],
                        attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
                        yaw_weight: 1.0,
                        collective_thrust: mc.collective_thrust * blend.mc_weight,
                        forward_thrust: fw.forward_thrust.max(0.6 * blend.fw_weight),
                        force_body_ff: [0.0; 3],
                        tilt_angle_rad: 0.0,
                    }
                }
            };
            sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
            return sp;
        }
        self.fly_mc_to_point(dt, next_ne, target_alt_m, state, params)
    }
}
