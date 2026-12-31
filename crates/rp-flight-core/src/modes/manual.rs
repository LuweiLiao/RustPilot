//! Manual, acro, stabilize, and altitude-hold mode controllers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_manual(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur_h = state.att_b2n.heading_ne();
        let thr = clamp_f32(rc.throttle, 0.0, 1.0);
        let roll = clamp_f32(rc.roll, -1.0, 1.0) * FRAC_PI_4;
        let pitch = clamp_f32(rc.pitch, -1.0, 1.0) * 0.5;
        let yaw_ff = clamp_f32(rc.yaw, -1.0, 1.0) * self.max_yaw_rate_rad_s;

        let blend = if is_vtol(vehicle_class) {
            let b = self.vtol.update(dt, state.airspeed_mps);
            vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad)
        } else {
            0.0
        };

        let is_forward_drive = matches!(
            vehicle_class,
            VehicleClass::FixedWing | VehicleClass::Rover | VehicleClass::Boat
        );

        AttitudeRateSetpoint {
            target_att: quat_from_heading_and_stick_tilt(cur_h, roll, pitch),
            target_rate_ff: [0.0, 0.0, yaw_ff],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: if is_forward_drive { 0.0 } else { thr },
            forward_thrust: if is_forward_drive { thr } else { 0.0 },
            force_body_ff: [0.0; 3],
            tilt_angle_rad: blend,
        }
    }

    pub(super) fn update_acro(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let thr = clamp_f32(rc.throttle, 0.0, 1.0);
        let is_fw = vehicle_class == VehicleClass::FixedWing;
        let aux = if is_vtol(vehicle_class) {
            let b = self.vtol.update(dt, state.airspeed_mps);
            vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad)
        } else {
            0.0
        };

        // Acro 原生采用 RateOnly 纯机体角速率模式：支持无奇异 360° 翻滚与筋斗机动
        AttitudeRateSetpoint {
            target_att: state.att_b2n,
            target_rate_ff: [
                clamp_f32(rc.roll, -1.0, 1.0) * self.max_acro_rate_rad_s,
                clamp_f32(rc.pitch, -1.0, 1.0) * self.max_acro_rate_rad_s,
                clamp_f32(rc.yaw, -1.0, 1.0) * self.max_yaw_rate_rad_s,
            ],
            attitude_mode: AttitudeControlMode::RateOnly,
            yaw_weight: 1.0,
            collective_thrust: if is_fw { 0.0 } else { thr },
            forward_thrust: if is_fw { thr } else { 0.0 },
            force_body_ff: [0.0; 3],
            tilt_angle_rad: aux,
        }
    }

    pub(super) fn update_stabilize(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur_h = state.att_b2n.heading_ne();
        let yaw_rate = apply_deadzone(rc.yaw, 0.05) * self.max_yaw_rate_rad_s;
        if libm::fabsf(yaw_rate) > 1e-4 {
            self.target_heading_ne = rotate_heading_ne(cur_h, yaw_rate * dt);
        } else if rc.throttle < 0.05 {
            self.target_heading_ne = cur_h;
        }

        let roll_cmd = clamp_f32(rc.roll, -1.0, 1.0) * self.max_lean_rad;
        let pitch_cmd = clamp_f32(rc.pitch, -1.0, 1.0) * self.max_lean_rad;
        let thr = clamp_f32(rc.throttle, 0.0, 1.0);
        let is_fw = vehicle_class == VehicleClass::FixedWing;
        AttitudeRateSetpoint {
            target_att: quat_from_heading_and_stick_tilt(
                self.target_heading_ne,
                roll_cmd,
                pitch_cmd,
            ),
            target_rate_ff: [0.0, 0.0, yaw_rate],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: if is_fw { 0.0 } else { thr },
            forward_thrust: if is_fw { thr } else { 0.0 },
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    pub(super) fn update_alt_hold(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur_h = state.att_b2n.heading_ne();
        let yaw_rate = apply_deadzone(rc.yaw, 0.05) * self.max_yaw_rate_rad_s;
        if libm::fabsf(yaw_rate) > 1e-4 {
            self.target_heading_ne = rotate_heading_ne(cur_h, yaw_rate * dt);
        }

        // 油门中位 (0.5 ± 0.1) 保持定高；偏离中位按比例调整目标高度
        let thr_stick = apply_deadzone((rc.throttle - 0.5) * 2.0, 0.10);
        let climb_cmd = if thr_stick >= 0.0 {
            thr_stick * self.mc_nav.config.max_climb_mps
        } else {
            thr_stick * self.mc_nav.config.max_descent_mps
        };
        self.target_alt_m += climb_cmd * dt;

        let cur_alt = -state.pos_ned.z();
        let cur_climb = -state.vel_ned.z();
        let tilt_cos = state.body_z_ned()[2];
        let collective =
            self.mc_nav
                .update_altitude(dt, self.target_alt_m, cur_alt, cur_climb, tilt_cos);

        let roll_cmd = clamp_f32(rc.roll, -1.0, 1.0) * self.max_lean_rad;
        let pitch_cmd = clamp_f32(rc.pitch, -1.0, 1.0) * self.max_lean_rad;
        AttitudeRateSetpoint {
            target_att: quat_from_heading_and_stick_tilt(
                self.target_heading_ne,
                roll_cmd,
                pitch_cmd,
            ),
            target_rate_ff: [0.0, 0.0, yaw_rate],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: collective,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }
}
