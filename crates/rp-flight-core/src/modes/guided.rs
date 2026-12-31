//! Guided and GuidedNoGps mode controllers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_guided(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        if let Some((target_att, thr, att_mode)) = self.guided_att_override {
            return AttitudeRateSetpoint {
                target_att,
                target_rate_ff: [0.0; 3],
                attitude_mode: att_mode,
                yaw_weight: 1.0,
                collective_thrust: thr,
                forward_thrust: 0.0,
                force_body_ff: [0.0; 3],
                tilt_angle_rad: 0.0,
            };
        }

        let target_ne = [self.guided_target_ned[0], self.guided_target_ned[1]];
        let target_alt = -self.guided_target_ned[2];
        if vehicle_class == VehicleClass::FixedWing {
            return self.fly_fw_leg(
                dt,
                [state.pos_ned.x(), state.pos_ned.y()],
                target_ne,
                target_alt,
                state,
            );
        }
        self.fly_mc_to_point(dt, target_ne, target_alt, state, params)
    }
}
