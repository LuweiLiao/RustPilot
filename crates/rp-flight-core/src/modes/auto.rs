//! Mission execution and automatic navigation helpers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_auto(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let item = match self.mission.current_item() {
            Some(&it) => it,
            None => {
                // 任务全部完成：固定翼就地盘旋，多旋翼/VTOL 悬停保持
                let cur_ne = [state.pos_ned.x(), state.pos_ned.y()];
                let cur_alt = -state.pos_ned.z();
                return if vehicle_class == VehicleClass::FixedWing {
                    self.fly_fw_loiter(dt, cur_ne, cur_alt, state)
                } else {
                    self.fly_mc_to_point(dt, self.target_pos_ne, self.target_alt_m, state, params)
                };
            }
        };

        let target_ned = item.to_local_ned(self.home.lat_1e7, self.home.lon_1e7, self.home.alt_m);
        let target_ne = [target_ned[0], target_ned[1]];
        let target_alt = -target_ned[2];
        let cur_ne = [state.pos_ned.x(), state.pos_ned.y()];
        let cur_alt = -state.pos_ned.z();
        let wp_radius = if item.params[1] > 0.5 {
            item.params[1]
        } else {
            params.wpnav_radius_m.max(1.0)
        };

        match item.command {
            MAV_CMD_NAV_WAYPOINT => {
                let sp = self.fly_nav_leg_for_vehicle(
                    dt,
                    vehicle_class,
                    self.mission_prev_ne,
                    target_ne,
                    target_alt,
                    state,
                    params,
                );
                let dist = horiz_dist(cur_ne, target_ne);
                let alt_ok = libm::fabsf(target_alt - cur_alt) <= wp_radius.max(2.0);
                if dist <= wp_radius && (alt_ok || vehicle_class == VehicleClass::FixedWing) {
                    self.mission_prev_ne = target_ne;
                    self.loiter_timer_s = 0.0;
                    let _ = self.mission.advance();
                }
                sp
            }
            MAV_CMD_NAV_TAKEOFF => {
                let sp = if vehicle_class == VehicleClass::FixedWing {
                    let cur_h = state.att_b2n.heading_ne();
                    let bearing = heading_ne_to_bearing_rad(cur_h);
                    let roll = self
                        .l1
                        .update_heading_hold(bearing, [state.vel_ned.x(), state.vel_ned.y()]);
                    let tecs = self.tecs.update(
                        dt,
                        target_alt,
                        self.tecs.config.cruise_airspeed_mps,
                        cur_alt,
                        -state.vel_ned.z(),
                        effective_airspeed(state),
                    );
                    AttitudeRateSetpoint {
                        target_att: quat_from_heading_and_bank_pitch(cur_h, roll, tecs.pitch_rad),
                        target_rate_ff: [0.0; 3],
                        attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
                        yaw_weight: 1.0,
                        collective_thrust: 0.0,
                        forward_thrust: tecs.throttle,
                        force_body_ff: [0.0; 3],
                        tilt_angle_rad: 0.0,
                    }
                } else {
                    self.fly_mc_to_point(dt, self.target_pos_ne, target_alt, state, params)
                };
                if cur_alt >= target_alt - 1.0 {
                    self.mission_prev_ne = cur_ne;
                    let _ = self.mission.advance();
                }
                sp
            }
            MAV_CMD_NAV_LOITER_UNLIM => {
                if vehicle_class == VehicleClass::FixedWing {
                    self.fly_fw_loiter(dt, target_ne, target_alt, state)
                } else {
                    self.fly_mc_to_point(dt, target_ne, target_alt, state, params)
                }
            }
            MAV_CMD_NAV_LOITER_TIME | MAV_CMD_NAV_LOITER_TURNS => {
                let sp = if vehicle_class == VehicleClass::FixedWing {
                    self.fly_fw_loiter(dt, target_ne, target_alt, state)
                } else {
                    self.fly_mc_to_point(dt, target_ne, target_alt, state, params)
                };
                let duration_s = if item.command == MAV_CMD_NAV_LOITER_TIME {
                    item.params[0].max(0.0)
                } else {
                    let turns = item.params[0].max(1.0);
                    let r = if item.params[2].abs() > 5.0 {
                        item.params[2].abs()
                    } else {
                        self.fw_loiter_radius_m
                    };
                    turns * core::f32::consts::TAU * r
                        / self.tecs.config.cruise_airspeed_mps.max(5.0)
                };
                self.loiter_timer_s += dt;
                if self.loiter_timer_s >= duration_s {
                    self.mission_prev_ne = target_ne;
                    self.loiter_timer_s = 0.0;
                    let _ = self.mission.advance();
                }
                sp
            }
            MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                self.update_rtl(dt, vehicle_class, state, params, is_vtol(vehicle_class))
            }
            MAV_CMD_NAV_LAND => {
                self.update_land(dt, vehicle_class, &RcInput::default(), state, params)
            }
            MAV_CMD_DO_VTOL_TRANSITION => {
                // MAV_VTOL_STATE_FW = 4, MAV_VTOL_STATE_MC = 3
                if item.params[0] >= 3.5 {
                    self.vtol.request_fixed_wing();
                } else {
                    self.vtol.request_multicopter();
                }
                let _ = self.mission.advance();
                self.fly_mc_to_point(dt, cur_ne, cur_alt, state, params)
            }
            _ => {
                let _ = self.mission.advance();
                self.fly_mc_to_point(dt, cur_ne, cur_alt, state, params)
            }
        }
    }
}
