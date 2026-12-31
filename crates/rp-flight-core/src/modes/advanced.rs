//! Throw and system-identification mode controllers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_throw(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let throw_state = self.throw_detector.update(
            dt,
            [state.vel_ned.x(), state.vel_ned.y(), state.vel_ned.z()],
            [0.0, 0.0, 9.80665],
        );
        if throw_state == ThrowState::Detected && !self.throw_target_latched {
            self.target_alt_m = -state.pos_ned.z() + 5.0;
            self.throw_target_latched = true;
        }
        if self.throw_target_latched {
            self.update_position_target(
                dt,
                state,
                [state.pos_ned.x(), state.pos_ned.y(), -self.target_alt_m],
                state.att_b2n.heading_ne(),
                params.wpnav_speed_mps,
            )
        } else {
            let mut sp = AttitudeRateSetpoint::from_quat(state.att_b2n, 0.0);
            sp.attitude_mode = AttitudeControlMode::GeometricSo3;
            if is_vtol(vehicle_class) {
                sp.tilt_angle_rad = 0.0;
            }
            sp
        }
    }

    pub(super) fn update_system_id(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let (rates, _) = self.system_id.update(dt);
        AttitudeRateSetpoint {
            target_att: state.att_b2n,
            target_rate_ff: rates,
            attitude_mode: AttitudeControlMode::RateOnly,
            yaw_weight: 1.0,
            collective_thrust: params.mot_thst_hover,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }
}
