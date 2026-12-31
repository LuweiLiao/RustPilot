//! Loiter-family position and braking mode controllers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_loiter(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        if vehicle_class == VehicleClass::FixedWing {
            return self.fly_fw_loiter(dt, self.target_pos_ne, self.target_alt_m, state);
        }

        let cur_h = state.att_b2n.heading_ne();
        let yaw_rate = apply_deadzone(rc.yaw, 0.05) * self.max_yaw_rate_rad_s;
        if libm::fabsf(yaw_rate) > 1e-4 {
            self.target_heading_ne = rotate_heading_ne(cur_h, yaw_rate * dt);
        }

        // 遥控器推杆偏离中位时按当前水平航向单位向量平滑平移目标点（零欧拉角）
        let stick_fwd = -apply_deadzone(rc.pitch, 0.08);
        let stick_right = apply_deadzone(rc.roll, 0.08);
        let speed = params.wpnav_speed_mps.max(1.0);
        if libm::fabsf(stick_fwd) > 1e-4 || libm::fabsf(stick_right) > 1e-4 {
            let cy = cur_h[0];
            let sy = cur_h[1];
            let vn = (cy * stick_fwd - sy * stick_right) * speed;
            let ve = (sy * stick_fwd + cy * stick_right) * speed;
            self.target_pos_ne[0] += vn * dt;
            self.target_pos_ne[1] += ve * dt;
        }

        let thr_stick = apply_deadzone((rc.throttle - 0.5) * 2.0, 0.10);
        self.target_alt_m += thr_stick * self.mc_nav.config.max_climb_mps * dt;

        let target_att = self.mc_nav.update_horizontal_pos_quat(
            dt,
            self.target_pos_ne,
            [state.pos_ned.x(), state.pos_ned.y()],
            [state.vel_ned.x(), state.vel_ned.y()],
            self.target_heading_ne,
            speed,
        );
        let tilt_cos = state.body_z_ned()[2];
        let collective = self.mc_nav.update_altitude(
            dt,
            self.target_alt_m,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            tilt_cos,
        );

        AttitudeRateSetpoint {
            target_att,
            target_rate_ff: [0.0, 0.0, yaw_rate],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: collective,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    pub(super) fn update_position_target(
        &mut self,
        dt: f32,
        state: &VehicleState,
        target_ned: [f32; 3],
        target_heading: [f32; 2],
        target_speed: f32,
    ) -> AttitudeRateSetpoint {
        let target_att = self.mc_nav.update_horizontal_pos_quat(
            dt,
            [target_ned[0], target_ned[1]],
            [state.pos_ned.x(), state.pos_ned.y()],
            [state.vel_ned.x(), state.vel_ned.y()],
            target_heading,
            target_speed.max(0.5),
        );
        let collective = self.mc_nav.update_altitude(
            dt,
            -target_ned[2],
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            state.body_z_ned()[2],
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

    pub(super) fn update_circle(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        state: &VehicleState,
        _params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let target = self.circle.update(dt);
        self.update_position_target(dt, state, target.position_ned, target.heading_ne, 8.0)
    }

    pub(super) fn update_pos_hold(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        // PosHold 允许小范围横向操纵，松杆后由位置环自动刹停。
        self.update_loiter(dt, vehicle_class, rc, state, params)
    }

    pub(super) fn update_brake(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        state: &VehicleState,
        _params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let target = self.brake.target_with_heading(
            state.pos_ned.raw,
            [state.vel_ned.x(), state.vel_ned.y(), state.vel_ned.z()],
            state.att_b2n.heading_ne(),
        );
        self.update_position_target(dt, state, target.position_ned, target.heading_ne, 4.0)
    }

    pub(super) fn update_follow(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        state: &VehicleState,
        _params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        if !self.follow_target_valid {
            return self.update_position_target(
                dt,
                state,
                [state.pos_ned.x(), state.pos_ned.y(), state.pos_ned.z()],
                state.att_b2n.heading_ne(),
                1.0,
            );
        }
        let target = self.follow.target(
            self.follow_target_pos_ned,
            self.follow_target_vel_ned,
            state.pos_ned.raw,
        );
        self.update_position_target(
            dt,
            state,
            target.position_ned,
            target.heading_ne,
            self.follow.max_speed_mps,
        )
    }

    pub(super) fn update_smart_rtl(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        state: &VehicleState,
        _params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let current = state.pos_ned.raw;
        if let Some(target) = self.smart_rtl_path.reverse_target(self.smart_rtl_index) {
            let dx = target[0] - current[0];
            let dy = target[1] - current[1];
            let dz = target[2] - current[2];
            if dx * dx + dy * dy + dz * dz < 2.25 {
                self.smart_rtl_index = self.smart_rtl_index.saturating_add(1);
            }
            if self.smart_rtl_index < self.smart_rtl_path.len() {
                let p = self
                    .smart_rtl_path
                    .reverse_target(self.smart_rtl_index)
                    .unwrap_or(self.home.ned_origin);
                let h = horizontal_heading([p[0] - current[0], p[1] - current[1]]);
                return self.update_position_target(dt, state, p, h, 6.0);
            }
        }
        self.update_rtl(dt, VehicleClass::QuadCopter, state, _params, false)
    }
}
