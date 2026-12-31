//! Return-to-launch mode state machine.

use super::*;

impl FlightModeManager {
    pub(super) fn update_rtl(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
        is_qrtl: bool,
    ) -> AttitudeRateSetpoint {
        let rtl_target_ned = self
            .rally
            .nearest_rtl_target(state.pos_ned.raw, self.home.ned_origin);
        let rtl_ne = [rtl_target_ned[0], rtl_target_ned[1]];
        let home_ground_alt = -self.home.ned_origin[2];
        let rtl_cruise_alt = (-rtl_target_ned[2]).max(home_ground_alt + self.rtl_altitude_m);

        let cur_ne = [state.pos_ned.x(), state.pos_ned.y()];
        let cur_alt = -state.pos_ned.z();

        // 纯固定翼 RTL：航线返航至最近 Home/Rally 上空并盘旋
        if vehicle_class == VehicleClass::FixedWing {
            let dist = horiz_dist(cur_ne, rtl_ne);
            if dist <= self.fw_loiter_radius_m * 1.5 {
                return self.fly_fw_loiter(dt, rtl_ne, rtl_cruise_alt, state);
            }
            return self.fly_fw_leg(dt, cur_ne, rtl_ne, rtl_cruise_alt, state);
        }

        // VTOL QRTL：若当前仍在固定翼前飞态且距家较远，先 FW 高速返航，临近后转悬停垂直降落
        if is_qrtl && is_vtol(vehicle_class) && self.vtol.phase() == VtolPhase::FixedWing {
            let dist = horiz_dist(cur_ne, rtl_ne);
            if dist > (params.wpnav_radius_m * 8.0).max(25.0) {
                let blend = self.vtol.update(dt, state.airspeed_mps);
                let mut sp = self.fly_fw_leg(dt, cur_ne, rtl_ne, rtl_cruise_alt, state);
                sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
                return sp;
            }
            self.vtol.request_multicopter();
            self.rtl_phase = RtlPhase::Cruise;
        }

        let vtol_aux = if is_vtol(vehicle_class) {
            self.vtol.request_multicopter();
            let b = self.vtol.update(dt, state.airspeed_mps);
            vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad)
        } else {
            0.0
        };

        let mut sp = match self.rtl_phase {
            RtlPhase::Climb => {
                if cur_alt >= rtl_cruise_alt - 1.0 {
                    self.rtl_phase = RtlPhase::Cruise;
                }
                self.fly_mc_to_point(dt, self.target_pos_ne, rtl_cruise_alt, state, params)
            }
            RtlPhase::Cruise => {
                let dist = horiz_dist(cur_ne, rtl_ne);
                if dist <= params.wpnav_radius_m.max(1.5) {
                    self.rtl_phase = RtlPhase::DescendLand;
                    self.target_pos_ne = rtl_ne;
                    self.landing_detector.reset();
                }
                self.fly_mc_to_point(dt, rtl_ne, rtl_cruise_alt, state, params)
            }
            RtlPhase::DescendLand => {
                let target_att = self.mc_nav.update_horizontal_pos_quat(
                    dt,
                    rtl_ne,
                    cur_ne,
                    [state.vel_ned.x(), state.vel_ned.y()],
                    self.target_heading_ne,
                    params.wpnav_speed_mps.min(3.0),
                );
                let tilt_cos = state.body_z_ned()[2];
                let collective = self.mc_nav.update_climb_rate(
                    dt,
                    -self.land_descent_mps,
                    -state.vel_ned.z(),
                    tilt_cos,
                );
                if self.landing_detector.update(
                    dt,
                    state.vel_ned.z(),
                    collective,
                    self.mc_nav.hover_throttle(),
                ) {
                    self.rtl_phase = RtlPhase::Complete;
                    if self.armed {
                        self.auto_disarm_request = true;
                    }
                }
                AttitudeRateSetpoint {
                    target_att,
                    target_rate_ff: [0.0; 3],
                    attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
                    yaw_weight: 1.0,
                    collective_thrust: if self.rtl_phase == RtlPhase::Complete {
                        0.0
                    } else {
                        collective
                    },
                    forward_thrust: 0.0,
                    force_body_ff: [0.0; 3],
                    tilt_angle_rad: 0.0,
                }
            }
            RtlPhase::Complete => AttitudeRateSetpoint {
                target_att: Quat::from_heading_ne(self.target_heading_ne),
                target_rate_ff: [0.0; 3],
                attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
                yaw_weight: 1.0,
                collective_thrust: 0.0,
                forward_thrust: 0.0,
                force_body_ff: [0.0; 3],
                tilt_angle_rad: 0.0,
            },
        };
        sp.tilt_angle_rad = vtol_aux;
        sp
    }
}
