//! 统一多模式飞行状态管理器（纯 `no_std`，零堆分配）。
//!
//! 整合 `MissionStore`、`GeoFenceChecker`、`RallyStore`、`MulticopterNavController`、
//! `L1Controller`、`TecsController` 与 `VtolTransitionManager`，将任意 `FlightMode`
//! 统一解算为内环控制期望 `AttitudeRateSetpoint`。

use core::f32::consts::FRAC_PI_4;
use rp_bus::{RcInput, VehicleState};
use rp_control::AttitudeRateSetpoint;
use rp_math::{clamp_f32, wrap_pi, EulerRpy};
use rp_params::CoreParams;
use rp_vehicles::{FlightMode, VehicleClass};

use crate::mission::{
    FenceBreach, GeoFenceChecker, MissionStore, RallyStore, MAV_CMD_DO_VTOL_TRANSITION,
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_LOITER_TIME, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_UNLIM,
    MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT,
};
use crate::nav::{
    L1Controller, LandingDetector, MulticopterNavController, TecsController, VtolPhase,
    VtolTransitionManager,
};
use crate::FailsafeAction;

/// 返航点（Home）坐标快照
#[derive(Copy, Clone, Debug, Default)]
pub struct HomePosition {
    pub lat_1e7: i32,
    pub lon_1e7: i32,
    pub alt_m: f32,
    pub ned_origin: [f32; 3],
    pub valid: bool,
}

/// RTL 三阶段状态机
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RtlPhase {
    Climb,
    Cruise,
    DescendLand,
    Complete,
}

/// 统一全机型飞行模式管理器
#[derive(Clone, Debug)]
pub struct FlightModeManager {
    mode: FlightMode,
    pub home: HomePosition,
    pub mission: MissionStore<64>,
    pub fence: GeoFenceChecker,
    pub rally: RallyStore<8>,
    pub mc_nav: MulticopterNavController,
    pub landing_detector: LandingDetector,
    pub l1: L1Controller,
    pub tecs: TecsController,
    pub vtol: VtolTransitionManager,

    /// 最低 RTL 安全爬升高度（相对 Home，米）
    pub rtl_altitude_m: f32,
    /// 多旋翼/VTOL 悬停最大倾角（弧度）
    pub max_lean_rad: f32,
    /// Acro 模式最大滚转/俯仰角速率（rad/s）
    pub max_acro_rate_rad_s: f32,
    /// 最大偏航角速率（rad/s）
    pub max_yaw_rate_rad_s: f32,
    /// 自动降落目标下降速度（m/s，正值表示下降）
    pub land_descent_mps: f32,
    /// 固定翼盘旋默认半径（m）
    pub fw_loiter_radius_m: f32,

    target_alt_m: f32,
    target_pos_ne: [f32; 2],
    target_yaw_rad: f32,
    guided_target_ned: [f32; 3],
    rtl_phase: RtlPhase,
    mission_prev_ne: [f32; 2],
    loiter_timer_s: f32,
    last_fence_breach: FenceBreach,
}

impl Default for FlightModeManager {
    fn default() -> Self {
        Self::new(FlightMode::Stabilize)
    }
}

impl FlightModeManager {
    pub fn new(initial_mode: FlightMode) -> Self {
        Self {
            mode: initial_mode,
            home: HomePosition::default(),
            mission: MissionStore::new(),
            fence: GeoFenceChecker::default(),
            rally: RallyStore::new(),
            mc_nav: MulticopterNavController::default(),
            landing_detector: LandingDetector::default(),
            l1: L1Controller::default(),
            tecs: TecsController::default(),
            vtol: VtolTransitionManager::default(),
            rtl_altitude_m: 15.0,
            max_lean_rad: 0.52,
            max_acro_rate_rad_s: 3.5,
            max_yaw_rate_rad_s: 2.0,
            land_descent_mps: 0.8,
            fw_loiter_radius_m: 45.0,
            target_alt_m: 0.0,
            target_pos_ne: [0.0; 2],
            target_yaw_rad: 0.0,
            guided_target_ned: [0.0, 0.0, -10.0],
            rtl_phase: RtlPhase::Climb,
            mission_prev_ne: [0.0; 2],
            loiter_timer_s: 0.0,
            last_fence_breach: FenceBreach::default(),
        }
    }

    #[inline(always)]
    pub const fn mode(&self) -> FlightMode {
        self.mode
    }

    #[inline(always)]
    pub const fn rtl_phase(&self) -> RtlPhase {
        self.rtl_phase
    }

    #[inline(always)]
    pub const fn last_fence_breach(&self) -> FenceBreach {
        self.last_fence_breach
    }

    /// 设置返航点 Home
    pub fn set_home(&mut self, home: HomePosition) {
        self.home = home;
    }

    /// 从当前估计状态锁存 Home 坐标
    pub fn set_home_from_state(
        &mut self,
        state: &VehicleState,
        lat_1e7: i32,
        lon_1e7: i32,
        alt_m: f32,
    ) {
        self.home = HomePosition {
            lat_1e7,
            lon_1e7,
            alt_m,
            ned_origin: state.pos_ned.raw,
            valid: true,
        };
    }

    /// 设置 Guided 模式局部 NED 目标 `[north_m, east_m, down_m]`
    pub fn set_guided_target_ned(&mut self, target_ned: [f32; 3]) {
        self.guided_target_ned = target_ned;
    }

    /// 校验前提并切换飞行模式。
    ///
    /// - `Manual` / `Acro`：始终允许切换
    /// - `Stabilize` / `AltHold` / `Land` / `Fbwa` / `QStabilize` / `QHover`：无 GPS 也可切换（仅要求姿态健康）
    /// - `Loiter` / `Guided` / `Auto` / `Rtl` / `Cruise` / `QLoiter` / `QRtl`：要求 `state.position_healthy`
    pub fn set_mode(&mut self, new_mode: FlightMode, state: &VehicleState) -> bool {
        let requires_position = matches!(
            new_mode,
            FlightMode::Loiter
                | FlightMode::Guided
                | FlightMode::Auto
                | FlightMode::Rtl
                | FlightMode::Cruise
                | FlightMode::QLoiter
                | FlightMode::QRtl
        );
        let requires_attitude = !matches!(new_mode, FlightMode::Manual | FlightMode::Acro);

        if requires_attitude && !state.attitude_healthy {
            return false;
        }
        if requires_position && !state.position_healthy {
            return false;
        }

        self.enter_mode_unchecked(new_mode, state);
        true
    }

    fn enter_mode_unchecked(&mut self, new_mode: FlightMode, state: &VehicleState) {
        let cur_euler = state.att_b2n.to_euler();
        self.mode = new_mode;
        self.target_alt_m = -state.pos_ned.z();
        self.target_pos_ne = [state.pos_ned.x(), state.pos_ned.y()];
        self.target_yaw_rad = cur_euler.yaw;
        self.mission_prev_ne = [state.pos_ned.x(), state.pos_ned.y()];
        self.loiter_timer_s = 0.0;
        self.landing_detector.reset();

        match new_mode {
            FlightMode::Rtl | FlightMode::QRtl => {
                self.rtl_phase = RtlPhase::Climb;
            }
            FlightMode::QStabilize | FlightMode::QHover | FlightMode::QLoiter => {
                self.vtol.request_multicopter();
            }
            FlightMode::Fbwa | FlightMode::Cruise => {
                self.vtol.request_fixed_wing();
            }
            _ => {}
        }
    }

    /// 结合电子围栏与外部 Failsafe 仲裁结果，实时解算各飞行模式下的内环期望 `AttitudeRateSetpoint`
    pub fn update(
        &mut self,
        dt_s: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
        params: &CoreParams,
        failsafe_action: FailsafeAction,
    ) -> AttitudeRateSetpoint {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);

        // 1. 电子围栏实时评估并与输入 Failsafe 合并取更高严重级别
        let (breach, fence_action) = self.fence.check(state.pos_ned.raw, self.home.ned_origin);
        self.last_fence_breach = breach;
        let eff_failsafe = higher_priority_failsafe(failsafe_action, fence_action);

        // 2. 强制安全覆盖：紧急停桨 / 立即降落 / 无 GPS 降级返航
        match eff_failsafe {
            FailsafeAction::DisarmKill => {
                return AttitudeRateSetpoint::default();
            }
            FailsafeAction::LandImmediately => {
                if self.mode != FlightMode::Land {
                    self.enter_mode_unchecked(FlightMode::Land, state);
                }
            }
            FailsafeAction::ReturnToLaunch => {
                let target_rtl = if is_vtol(vehicle_class) {
                    FlightMode::QRtl
                } else {
                    FlightMode::Rtl
                };
                if state.position_healthy {
                    if self.mode != target_rtl {
                        self.enter_mode_unchecked(target_rtl, state);
                    }
                } else if self.mode != FlightMode::Land {
                    // 返航时若位置估计失效，安全降级为就地垂直降落
                    self.enter_mode_unchecked(FlightMode::Land, state);
                }
            }
            FailsafeAction::None | FailsafeAction::WarnOnly => {}
        }

        // 3. 按当前模式解算制导与姿态/推力期望
        match self.mode {
            FlightMode::Manual => self.update_manual(dt, vehicle_class, rc, state),
            FlightMode::Acro => self.update_acro(dt, vehicle_class, rc, state),
            FlightMode::Stabilize => self.update_stabilize(dt, vehicle_class, rc, state),
            FlightMode::AltHold => self.update_alt_hold(dt, vehicle_class, rc, state),
            FlightMode::Loiter => self.update_loiter(dt, vehicle_class, rc, state, params),
            FlightMode::Guided => self.update_guided(dt, vehicle_class, state, params),
            FlightMode::Auto => self.update_auto(dt, vehicle_class, state, params),
            FlightMode::Rtl => self.update_rtl(dt, vehicle_class, state, params, false),
            FlightMode::Land => self.update_land(dt, vehicle_class, rc, state, params),
            FlightMode::Fbwa => self.update_fbwa(dt, vehicle_class, rc, state),
            FlightMode::Cruise => self.update_cruise(dt, vehicle_class, rc, state),
            FlightMode::QStabilize => {
                self.vtol.request_multicopter();
                let blend = self.vtol.update(dt, state.airspeed_mps);
                let mut sp = self.update_stabilize(dt, VehicleClass::QuadCopter, rc, state);
                sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
                sp
            }
            FlightMode::QHover => {
                self.vtol.request_multicopter();
                let blend = self.vtol.update(dt, state.airspeed_mps);
                let mut sp = self.update_alt_hold(dt, VehicleClass::QuadCopter, rc, state);
                sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
                sp
            }
            FlightMode::QLoiter => {
                self.vtol.request_multicopter();
                let blend = self.vtol.update(dt, state.airspeed_mps);
                let mut sp = self.update_loiter(dt, VehicleClass::QuadCopter, rc, state, params);
                sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
                sp
            }
            FlightMode::QRtl => self.update_rtl(dt, vehicle_class, state, params, true),
        }
    }

    fn update_manual(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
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
            target_euler: EulerRpy {
                roll,
                pitch,
                yaw: cur.yaw,
            },
            target_rate_ff: [0.0, 0.0, yaw_ff],
            collective_thrust: if is_forward_drive { 0.0 } else { thr },
            forward_thrust: if is_forward_drive { thr } else { 0.0 },
            tilt_angle_rad: blend,
        }
    }

    fn update_acro(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
        let thr = clamp_f32(rc.throttle, 0.0, 1.0);
        let is_fw = vehicle_class == VehicleClass::FixedWing;
        let aux = if is_vtol(vehicle_class) {
            let b = self.vtol.update(dt, state.airspeed_mps);
            vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad)
        } else {
            0.0
        };

        AttitudeRateSetpoint {
            target_euler: cur,
            target_rate_ff: [
                clamp_f32(rc.roll, -1.0, 1.0) * self.max_acro_rate_rad_s,
                clamp_f32(rc.pitch, -1.0, 1.0) * self.max_acro_rate_rad_s,
                clamp_f32(rc.yaw, -1.0, 1.0) * self.max_yaw_rate_rad_s,
            ],
            collective_thrust: if is_fw { 0.0 } else { thr },
            forward_thrust: if is_fw { thr } else { 0.0 },
            tilt_angle_rad: aux,
        }
    }

    fn update_stabilize(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
        let yaw_rate = apply_deadzone(rc.yaw, 0.05) * self.max_yaw_rate_rad_s;
        if libm::fabsf(yaw_rate) > 1e-4 {
            self.target_yaw_rad = wrap_pi(cur.yaw + yaw_rate * dt);
        } else if rc.throttle < 0.05 {
            self.target_yaw_rad = cur.yaw;
        }

        let thr = clamp_f32(rc.throttle, 0.0, 1.0);
        let is_fw = vehicle_class == VehicleClass::FixedWing;
        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll: clamp_f32(rc.roll, -1.0, 1.0) * self.max_lean_rad,
                pitch: clamp_f32(rc.pitch, -1.0, 1.0) * self.max_lean_rad,
                yaw: self.target_yaw_rad,
            },
            target_rate_ff: [0.0, 0.0, yaw_rate],
            collective_thrust: if is_fw { 0.0 } else { thr },
            forward_thrust: if is_fw { thr } else { 0.0 },
            tilt_angle_rad: 0.0,
        }
    }

    fn update_alt_hold(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
        let yaw_rate = apply_deadzone(rc.yaw, 0.05) * self.max_yaw_rate_rad_s;
        if libm::fabsf(yaw_rate) > 1e-4 {
            self.target_yaw_rad = wrap_pi(cur.yaw + yaw_rate * dt);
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
        let tilt_cos = libm::cosf(cur.roll) * libm::cosf(cur.pitch);
        let collective = self
            .mc_nav
            .update_altitude(dt, self.target_alt_m, cur_alt, cur_climb, tilt_cos);

        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll: clamp_f32(rc.roll, -1.0, 1.0) * self.max_lean_rad,
                pitch: clamp_f32(rc.pitch, -1.0, 1.0) * self.max_lean_rad,
                yaw: self.target_yaw_rad,
            },
            target_rate_ff: [0.0, 0.0, yaw_rate],
            collective_thrust: collective,
            forward_thrust: 0.0,
            tilt_angle_rad: 0.0,
        }
    }

    fn update_loiter(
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

        let cur = state.att_b2n.to_euler();
        let yaw_rate = apply_deadzone(rc.yaw, 0.05) * self.max_yaw_rate_rad_s;
        if libm::fabsf(yaw_rate) > 1e-4 {
            self.target_yaw_rad = wrap_pi(cur.yaw + yaw_rate * dt);
        }

        // 遥控器推杆偏离中位时按机体航向平滑平移目标点
        let stick_fwd = -apply_deadzone(rc.pitch, 0.08);
        let stick_right = apply_deadzone(rc.roll, 0.08);
        let speed = params.wpnav_speed_mps.max(1.0);
        if libm::fabsf(stick_fwd) > 1e-4 || libm::fabsf(stick_right) > 1e-4 {
            let (sy, cy) = libm::sincosf(cur.yaw);
            let vn = (cy * stick_fwd - sy * stick_right) * speed;
            let ve = (sy * stick_fwd + cy * stick_right) * speed;
            self.target_pos_ne[0] += vn * dt;
            self.target_pos_ne[1] += ve * dt;
        }

        let thr_stick = apply_deadzone((rc.throttle - 0.5) * 2.0, 0.10);
        self.target_alt_m += thr_stick * self.mc_nav.config.max_climb_mps * dt;

        let (roll, pitch) = self.mc_nav.update_horizontal_pos(
            dt,
            self.target_pos_ne,
            [state.pos_ned.x(), state.pos_ned.y()],
            [state.vel_ned.x(), state.vel_ned.y()],
            cur.yaw,
            speed,
        );
        let tilt_cos = libm::cosf(cur.roll) * libm::cosf(cur.pitch);
        let collective = self.mc_nav.update_altitude(
            dt,
            self.target_alt_m,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            tilt_cos,
        );

        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch,
                yaw: self.target_yaw_rad,
            },
            target_rate_ff: [0.0, 0.0, yaw_rate],
            collective_thrust: collective,
            forward_thrust: 0.0,
            tilt_angle_rad: 0.0,
        }
    }

    fn update_guided(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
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

    fn update_auto(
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
                    let cur = state.att_b2n.to_euler();
                    let roll = self.l1.update_heading_hold(cur.yaw, [state.vel_ned.x(), state.vel_ned.y()]);
                    let tecs = self.tecs.update(
                        dt,
                        target_alt,
                        self.tecs.config.cruise_airspeed_mps,
                        cur_alt,
                        -state.vel_ned.z(),
                        effective_airspeed(state),
                    );
                    AttitudeRateSetpoint {
                        target_euler: EulerRpy {
                            roll,
                            pitch: tecs.pitch_rad,
                            yaw: cur.yaw,
                        },
                        target_rate_ff: [0.0; 3],
                        collective_thrust: 0.0,
                        forward_thrust: tecs.throttle,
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
            MAV_CMD_NAV_LAND => self.update_land(dt, vehicle_class, &RcInput::default(), state, params),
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

    fn update_rtl(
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
                let cur = state.att_b2n.to_euler();
                let (roll, pitch) = self.mc_nav.update_horizontal_pos(
                    dt,
                    rtl_ne,
                    cur_ne,
                    [state.vel_ned.x(), state.vel_ned.y()],
                    cur.yaw,
                    params.wpnav_speed_mps.min(3.0),
                );
                let tilt_cos = libm::cosf(cur.roll) * libm::cosf(cur.pitch);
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
                }
                AttitudeRateSetpoint {
                    target_euler: EulerRpy {
                        roll,
                        pitch,
                        yaw: self.target_yaw_rad,
                    },
                    target_rate_ff: [0.0; 3],
                    collective_thrust: if self.rtl_phase == RtlPhase::Complete {
                        0.0
                    } else {
                        collective
                    },
                    forward_thrust: 0.0,
                    tilt_angle_rad: 0.0,
                }
            }
            RtlPhase::Complete => AttitudeRateSetpoint {
                target_euler: EulerRpy {
                    roll: 0.0,
                    pitch: 0.0,
                    yaw: self.target_yaw_rad,
                },
                target_rate_ff: [0.0; 3],
                collective_thrust: 0.0,
                forward_thrust: 0.0,
                tilt_angle_rad: 0.0,
            },
        };
        sp.tilt_angle_rad = vtol_aux;
        sp
    }

    fn update_land(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
        if vehicle_class == VehicleClass::FixedWing {
            // 固定翼进近滑降
            let cur_alt = -state.pos_ned.z();
            let roll = self
                .l1
                .update_heading_hold(self.target_yaw_rad, [state.vel_ned.x(), state.vel_ned.y()]);
            let tecs = self.tecs.update(
                dt,
                0.0,
                self.tecs.config.min_airspeed_mps * 1.15,
                cur_alt,
                -state.vel_ned.z(),
                effective_airspeed(state),
            );
            return AttitudeRateSetpoint {
                target_euler: EulerRpy {
                    roll,
                    pitch: tecs.pitch_rad,
                    yaw: self.target_yaw_rad,
                },
                target_rate_ff: [0.0; 3],
                collective_thrust: 0.0,
                forward_thrust: if cur_alt < 1.5 { 0.0 } else { tecs.throttle },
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

        let (roll, pitch) = if state.position_healthy {
            self.mc_nav.update_horizontal_pos(
                dt,
                self.target_pos_ne,
                [state.pos_ned.x(), state.pos_ned.y()],
                [state.vel_ned.x(), state.vel_ned.y()],
                cur.yaw,
                params.wpnav_speed_mps.min(3.0),
            )
        } else {
            (
                clamp_f32(rc.roll, -1.0, 1.0) * 0.25,
                clamp_f32(rc.pitch, -1.0, 1.0) * 0.25,
            )
        };

        let tilt_cos = libm::cosf(cur.roll) * libm::cosf(cur.pitch);
        let collective = self.mc_nav.update_climb_rate(
            dt,
            -self.land_descent_mps,
            -state.vel_ned.z(),
            tilt_cos,
        );
        let landed = self.landing_detector.update(
            dt,
            state.vel_ned.z(),
            collective,
            self.mc_nav.hover_throttle(),
        );

        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch,
                yaw: self.target_yaw_rad,
            },
            target_rate_ff: [0.0; 3],
            collective_thrust: if landed { 0.0 } else { collective },
            forward_thrust: 0.0,
            tilt_angle_rad: vtol_aux,
        }
    }

    fn update_fbwa(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
        let roll = clamp_f32(rc.roll, -1.0, 1.0) * self.l1.config.max_bank_rad;
        let pitch = clamp_f32(
            rc.pitch * self.tecs.config.max_pitch_rad,
            self.tecs.config.min_pitch_rad,
            self.tecs.config.max_pitch_rad,
        );
        let yaw_ff = clamp_f32(rc.yaw, -1.0, 1.0) * self.max_yaw_rate_rad_s;
        let thr = clamp_f32(rc.throttle, 0.0, 1.0);

        if is_vtol(vehicle_class) {
            self.vtol.request_fixed_wing();
            let blend = self.vtol.update(dt, state.airspeed_mps);
            let tilt_cos = libm::cosf(cur.roll) * libm::cosf(cur.pitch);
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
                target_euler: EulerRpy {
                    roll,
                    pitch,
                    yaw: cur.yaw,
                },
                target_rate_ff: [0.0, 0.0, yaw_ff],
                collective_thrust: mc_lift,
                forward_thrust: thr.max(0.6 * (1.0 - blend.fw_weight)),
                tilt_angle_rad: vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad),
            };
        }

        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch,
                yaw: cur.yaw,
            },
            target_rate_ff: [0.0, 0.0, yaw_ff],
            collective_thrust: 0.0,
            forward_thrust: thr,
            tilt_angle_rad: 0.0,
        }
    }

    fn update_cruise(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        let roll_stick = apply_deadzone(rc.roll, 0.06);
        let pitch_stick = apply_deadzone(rc.pitch, 0.06);
        self.target_yaw_rad = wrap_pi(self.target_yaw_rad + roll_stick * 0.6 * dt);
        self.target_alt_m += pitch_stick * self.tecs.config.max_climb_mps * dt;

        let roll = self
            .l1
            .update_heading_hold(self.target_yaw_rad, [state.vel_ned.x(), state.vel_ned.y()]);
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
            let cur = state.att_b2n.to_euler();
            let mc_lift = if b.mc_weight > 0.02 {
                self.mc_nav.update_altitude(
                    dt,
                    self.target_alt_m,
                    -state.pos_ned.z(),
                    -state.vel_ned.z(),
                    libm::cosf(cur.roll) * libm::cosf(cur.pitch),
                ) * b.mc_weight
            } else {
                0.0
            };
            (mc_lift, vtol_aux_value(vehicle_class, b.fw_weight, b.tilt_rad))
        } else {
            (0.0, 0.0)
        };

        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch: tecs.pitch_rad,
                yaw: self.target_yaw_rad,
            },
            target_rate_ff: [0.0; 3],
            collective_thrust: collective,
            forward_thrust: tecs.throttle,
            tilt_angle_rad: aux,
        }
    }

    fn fly_mc_to_point(
        &mut self,
        dt: f32,
        target_ne: [f32; 2],
        target_alt_m: f32,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let cur = state.att_b2n.to_euler();
        let cur_ne = [state.pos_ned.x(), state.pos_ned.y()];
        let dist = horiz_dist(cur_ne, target_ne);
        if dist > params.wpnav_radius_m.max(1.5) {
            self.target_yaw_rad = libm::atan2f(target_ne[1] - cur_ne[1], target_ne[0] - cur_ne[0]);
        }

        let (roll, pitch) = self.mc_nav.update_horizontal_pos(
            dt,
            target_ne,
            cur_ne,
            [state.vel_ned.x(), state.vel_ned.y()],
            cur.yaw,
            params.wpnav_speed_mps.max(1.0),
        );
        let tilt_cos = libm::cosf(cur.roll) * libm::cosf(cur.pitch);
        let collective = self.mc_nav.update_altitude(
            dt,
            target_alt_m,
            -state.pos_ned.z(),
            -state.vel_ned.z(),
            tilt_cos,
        );
        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch,
                yaw: self.target_yaw_rad,
            },
            target_rate_ff: [0.0; 3],
            collective_thrust: collective,
            forward_thrust: 0.0,
            tilt_angle_rad: 0.0,
        }
    }

    fn fly_fw_leg(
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
        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch: tecs.pitch_rad,
                yaw: self.l1.nav_bearing_rad(),
            },
            target_rate_ff: [0.0; 3],
            collective_thrust: 0.0,
            forward_thrust: tecs.throttle,
            tilt_angle_rad: 0.0,
        }
    }

    fn fly_fw_loiter(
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
        AttitudeRateSetpoint {
            target_euler: EulerRpy {
                roll,
                pitch: tecs.pitch_rad,
                yaw: self.l1.nav_bearing_rad(),
            },
            target_rate_ff: [0.0; 3],
            collective_thrust: 0.0,
            forward_thrust: tecs.throttle,
            tilt_angle_rad: 0.0,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn fly_nav_leg_for_vehicle(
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
                    AttitudeRateSetpoint {
                        target_euler: EulerRpy {
                            roll: mc.target_euler.roll * blend.mc_weight
                                + fw.target_euler.roll * blend.fw_weight,
                            pitch: mc.target_euler.pitch * blend.mc_weight
                                + fw.target_euler.pitch * blend.fw_weight,
                            yaw: fw.target_euler.yaw,
                        },
                        target_rate_ff: [0.0; 3],
                        collective_thrust: mc.collective_thrust * blend.mc_weight,
                        forward_thrust: fw.forward_thrust.max(0.6 * blend.fw_weight),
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

#[inline(always)]
fn is_vtol(class: VehicleClass) -> bool {
    matches!(class, VehicleClass::VtolQuadPlane | VehicleClass::VtolTiltrotor)
}

#[inline(always)]
fn vtol_aux_value(class: VehicleClass, fw_weight: f32, tilt_rad: f32) -> f32 {
    match class {
        VehicleClass::VtolQuadPlane => fw_weight,
        VehicleClass::VtolTiltrotor => tilt_rad,
        _ => 0.0,
    }
}

#[inline(always)]
fn apply_deadzone(v: f32, dz: f32) -> f32 {
    let x = clamp_f32(v, -1.0, 1.0);
    if libm::fabsf(x) <= dz {
        0.0
    } else if x > 0.0 {
        (x - dz) / (1.0 - dz)
    } else {
        (x + dz) / (1.0 - dz)
    }
}

#[inline(always)]
fn horiz_dist(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dn = a[0] - b[0];
    let de = a[1] - b[1];
    libm::sqrtf(dn * dn + de * de)
}

#[inline(always)]
fn effective_airspeed(state: &VehicleState) -> f32 {
    if let Some(ias) = state.airspeed_mps {
        if ias.is_finite() && ias > 0.5 {
            return ias;
        }
    }
    libm::sqrtf(
        state.vel_ned.x() * state.vel_ned.x() + state.vel_ned.y() * state.vel_ned.y(),
    )
    .max(1.0)
}

const fn failsafe_rank(action: FailsafeAction) -> u8 {
    match action {
        FailsafeAction::None => 0,
        FailsafeAction::WarnOnly => 1,
        FailsafeAction::ReturnToLaunch => 2,
        FailsafeAction::LandImmediately => 3,
        FailsafeAction::DisarmKill => 4,
    }
}

const fn higher_priority_failsafe(a: FailsafeAction, b: FailsafeAction) -> FailsafeAction {
    if failsafe_rank(a) >= failsafe_rank(b) {
        a
    } else {
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::{MissionItem, RallyPoint};
    use rp_math::{Quat, Vec3};

    fn healthy_state(pos: [f32; 3], vel: [f32; 3], pos_ok: bool) -> VehicleState {
        VehicleState {
            att_b2n: Quat::identity(),
            pos_ned: Vec3::new(pos[0], pos[1], pos[2]),
            vel_ned: Vec3::new(vel[0], vel[1], vel[2]),
            airspeed_mps: Some(libm::sqrtf(vel[0] * vel[0] + vel[1] * vel[1])),
            attitude_healthy: true,
            position_healthy: pos_ok,
            ..Default::default()
        }
    }

    #[test]
    fn mode_prerequisites_guard_gps_modes_and_allow_non_gps_modes() {
        let mut mgr = FlightModeManager::new(FlightMode::Stabilize);
        let no_gps = healthy_state([0.0, 0.0, -5.0], [0.0; 3], false);
        let with_gps = healthy_state([0.0, 0.0, -5.0], [0.0; 3], true);

        // 无 GPS 时允许 AltHold / Acro / QHover，拒绝 Loiter / Auto / Rtl
        assert!(mgr.set_mode(FlightMode::AltHold, &no_gps));
        assert!(mgr.set_mode(FlightMode::QHover, &no_gps));
        assert!(!mgr.set_mode(FlightMode::Loiter, &no_gps));
        assert!(!mgr.set_mode(FlightMode::Auto, &no_gps));
        assert!(!mgr.set_mode(FlightMode::Rtl, &no_gps));

        // 位置健康后允许进入 Loiter / Auto / Rtl
        assert!(mgr.set_mode(FlightMode::Loiter, &with_gps));
        assert!(mgr.set_mode(FlightMode::Auto, &with_gps));
        assert!(mgr.set_mode(FlightMode::Rtl, &with_gps));
    }

    #[test]
    fn flight_mode_manager_covers_stabilize_althold_loiter_auto_rtl_land_fbwa_qhover() {
        let params = CoreParams::default();
        let rc_neutral = RcInput {
            throttle: 0.5,
            ..Default::default()
        };

        // 1. Stabilize
        let mut mgr = FlightModeManager::new(FlightMode::Stabilize);
        let st = healthy_state([0.0, 0.0, -10.0], [0.0; 3], true);
        let rc_roll = RcInput {
            roll: 0.5,
            pitch: -0.25,
            throttle: 0.6,
            ..Default::default()
        };
        let sp_stab = mgr.update(0.02, VehicleClass::QuadCopter, &rc_roll, &st, &params, FailsafeAction::None);
        assert!(sp_stab.target_euler.roll > 0.2);
        assert!(sp_stab.target_euler.pitch < -0.1);
        assert!((sp_stab.collective_thrust - 0.6).abs() < 1e-5);

        // 2. AltHold：载具掉高到 8m（目标 10m）-> 油门高于悬停 0.5
        assert!(mgr.set_mode(FlightMode::AltHold, &st));
        let st_low = healthy_state([0.0, 0.0, -8.0], [0.0; 3], true);
        let sp_alt = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &st_low, &params, FailsafeAction::None);
        assert!(sp_alt.collective_thrust > 0.55);

        // 3. Loiter：载具漂移至南边 -5m -> 应低头向北修正 (pitch < 0)
        assert!(mgr.set_mode(FlightMode::Loiter, &st));
        let st_drift = healthy_state([-5.0, 0.0, -10.0], [0.0; 3], true);
        let sp_loit = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &st_drift, &params, FailsafeAction::None);
        assert!(sp_loit.target_euler.pitch < -0.05);

        // 4. Auto：依次执行 WP0(20,0,15) -> WP1(20,20,15)
        let ground_home = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
        mgr.set_home_from_state(&ground_home, 300_000_000, 1_200_000_000, 0.0);
        assert!(mgr.mission.set_expected_count(2));
        assert!(mgr.mission.set_item(MissionItem::local_ned_waypoint(0, 20.0, 0.0, 15.0)));
        assert!(mgr.mission.set_item(MissionItem::local_ned_waypoint(1, 20.0, 20.0, 15.0)));
        assert!(mgr.set_mode(FlightMode::Auto, &st));
        let sp_wp0 = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &st, &params, FailsafeAction::None);
        assert!(sp_wp0.target_euler.pitch < -0.05, "should pitch forward toward WP0");
        // 到达 WP0 后自动推进至 WP1
        let at_wp0 = healthy_state([20.0, 0.0, -15.0], [0.0; 3], true);
        let _ = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &at_wp0, &params, FailsafeAction::None);
        assert_eq!(mgr.mission.current_index(), 1);

        // 5. RTL（含备降点）：先爬升至 rtl_altitude -> 巡航返航 -> 到达后降落
        mgr.rally.add(RallyPoint::from_ned(100.0, 0.0, -15.0));
        let far_state = healthy_state([95.0, 0.0, -5.0], [0.0; 3], true);
        assert!(mgr.set_mode(FlightMode::Rtl, &far_state));
        assert_eq!(mgr.rtl_phase(), RtlPhase::Climb);
        let sp_climb = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &far_state, &params, FailsafeAction::None);
        assert!(sp_climb.collective_thrust > 0.6, "RTL climb should command high thrust");
        // 爬升到位后切入 Cruise，紧接着位于备降点附近切入 DescendLand
        let high_near_rally = healthy_state([99.5, 0.0, -16.0], [0.0; 3], true);
        let _ = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &high_near_rally, &params, FailsafeAction::None);
        assert_eq!(mgr.rtl_phase(), RtlPhase::Cruise);
        let _ = mgr.update(0.02, VehicleClass::QuadCopter, &rc_neutral, &high_near_rally, &params, FailsafeAction::None);
        assert_eq!(mgr.rtl_phase(), RtlPhase::DescendLand);

        // 6. Land + Failsafe 无 GPS 降级
        let no_gps = healthy_state([0.0, 0.0, -5.0], [0.0; 3], false);
        let sp_land = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &no_gps,
            &params,
            FailsafeAction::ReturnToLaunch,
        );
        assert_eq!(mgr.mode(), FlightMode::Land);
        assert!(sp_land.collective_thrust < 0.5, "Land mode should descend below hover throttle");

        // 7. FixedWing FBWA & Cruise
        let mut fw_mgr = FlightModeManager::new(FlightMode::Fbwa);
        let fw_st = healthy_state([0.0, 0.0, -50.0], [18.0, 0.0, 0.0], true);
        let sp_fbwa = fw_mgr.update(
            0.02,
            VehicleClass::FixedWing,
            &RcInput {
                roll: 0.5,
                pitch: 0.25,
                throttle: 0.7,
                ..Default::default()
            },
            &fw_st,
            &params,
            FailsafeAction::None,
        );
        assert!(sp_fbwa.target_euler.roll > 0.3);
        assert!(sp_fbwa.forward_thrust > 0.65);
        assert!(sp_fbwa.collective_thrust.abs() < 1e-6);

        assert!(fw_mgr.set_mode(FlightMode::Cruise, &fw_st));
        let sp_cruise = fw_mgr.update(
            0.02,
            VehicleClass::FixedWing,
            &rc_neutral,
            &fw_st,
            &params,
            FailsafeAction::None,
        );
        assert!(sp_cruise.forward_thrust > 0.2);

        // 8. VTOL QHover & QLoiter & QRtl
        let mut vtol_mgr = FlightModeManager::new(FlightMode::QHover);
        let vtol_st = healthy_state([0.0, 0.0, -10.0], [0.0; 3], true);
        assert!(vtol_mgr.set_mode(FlightMode::QHover, &vtol_st));
        let sp_qhover = vtol_mgr.update(
            0.02,
            VehicleClass::VtolQuadPlane,
            &rc_neutral,
            &vtol_st,
            &params,
            FailsafeAction::None,
        );
        assert!(sp_qhover.collective_thrust > 0.3);
        assert!(sp_qhover.tilt_angle_rad < 0.05);

        assert!(vtol_mgr.set_mode(FlightMode::QLoiter, &vtol_st));
        let sp_qloiter = vtol_mgr.update(
            0.02,
            VehicleClass::VtolTiltrotor,
            &rc_neutral,
            &vtol_st,
            &params,
            FailsafeAction::None,
        );
        assert!(sp_qloiter.collective_thrust > 0.3);

        // 9. GeoFence 越界自动接管进入 RTL
        let mut fence_mgr = FlightModeManager::new(FlightMode::Stabilize);
        fence_mgr.fence.config.enabled = true;
        fence_mgr.fence.config.max_radius_m = 50.0;
        let outside = healthy_state([80.0, 0.0, -10.0], [0.0; 3], true);
        let _ = fence_mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &outside,
            &params,
            FailsafeAction::None,
        );
        assert!(fence_mgr.last_fence_breach().max_radius);
        assert_eq!(fence_mgr.mode(), FlightMode::Rtl);
    }
}
