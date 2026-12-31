//! This module provides the public flight-mode facade and shared manager state.

mod prerequisites;
use prerequisites::*;
mod advanced;
mod auto;
mod fixed_wing;
mod guided;
mod land;
mod loiter;
mod manual;
mod rtl;
mod vtol;
use vtol::{is_vtol, vtol_aux_value};

use core::f32::consts::FRAC_PI_4;
use rp_bus::{RcInput, VehicleState};
use rp_control::{AttitudeControlMode, AttitudeRateSetpoint};
use rp_math::{clamp_f32, BodyFrd, DualQuat, Quat, WorldNed};
use rp_params::CoreParams;
use rp_vehicles::{FlightMode, VehicleClass};

use crate::adsb::{AdsbTracker, TrafficTarget};
use crate::advanced_modes::{
    BrakeController, CircleController, FollowController, SmartRtlPath, SystemIdExcitation,
    ThrowDetector, ThrowState,
};
use crate::avoidance::ObstacleAvoidance;
use crate::mission::{
    FenceBreach, GeoFenceChecker, MissionStore, RallyStore, MAV_CMD_DO_VTOL_TRANSITION,
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_LOITER_TIME, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_UNLIM,
    MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT,
};
use crate::nav::{
    FixedWingLandingController, FixedWingLandingPhase, L1Controller, LandingDetector,
    MulticopterNavController, TecsController, VtolPhase, VtolTransitionManager,
};
use crate::parachute::{ParachuteController, ParachuteInputs};
use crate::precision_land::{LandingTargetObservation, PrecisionLandingController};
use crate::terrain::{TerrainFollower, TerrainGrid};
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

/// 统一全机型飞行模式管理器（全姿态无欧拉角内核）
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
    pub fixed_wing_landing: FixedWingLandingController,
    pub vtol: VtolTransitionManager,
    pub smart_rtl_path: SmartRtlPath<128>,
    pub brake: BrakeController,
    pub circle: CircleController,
    pub follow: FollowController,
    pub throw_detector: ThrowDetector,
    pub system_id: SystemIdExcitation,
    pub terrain: TerrainGrid,
    pub terrain_follower: TerrainFollower,
    pub avoidance: ObstacleAvoidance,
    pub precision_landing: PrecisionLandingController,
    pub parachute: ParachuteController,
    pub adsb: AdsbTracker,
    pub follow_target_valid: bool,
    pub follow_target_pos_ned: [f32; 3],
    pub follow_target_vel_ned: [f32; 3],
    smart_rtl_index: usize,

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
    /// 水平期望航向单位向量 `[north, east]`（无 ±π 卷绕跳变与万向节锁）
    target_heading_ne: [f32; 2],
    guided_target_ned: [f32; 3],
    /// Guided 全姿态四元数直接控制覆盖（如尾座式/机载计算机 `SET_ATTITUDE_TARGET`）
    guided_att_override: Option<(Quat<BodyFrd, WorldNed>, f32, AttitudeControlMode)>,
    /// Guided 6-DOF 对偶四元数 $SE(3)$ 期望位姿（供全驱动载具 `DualQuatSe3Controller` 使用）
    guided_pose_se3: Option<DualQuat<BodyFrd, WorldNed>>,
    rtl_phase: RtlPhase,
    mission_prev_ne: [f32; 2],
    loiter_timer_s: f32,
    last_fence_breach: FenceBreach,
    armed: bool,
    auto_disarm_request: bool,
    last_applied_failsafe: FailsafeAction,
    throw_target_latched: bool,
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
            fixed_wing_landing: FixedWingLandingController::default(),
            vtol: VtolTransitionManager::default(),
            smart_rtl_path: SmartRtlPath::default(),
            brake: BrakeController::default(),
            circle: CircleController::default(),
            follow: FollowController::default(),
            throw_detector: ThrowDetector::default(),
            system_id: SystemIdExcitation::default(),
            terrain: TerrainGrid::default(),
            terrain_follower: TerrainFollower::default(),
            avoidance: ObstacleAvoidance::default(),
            precision_landing: PrecisionLandingController::default(),
            parachute: ParachuteController::default(),
            adsb: AdsbTracker::default(),
            follow_target_valid: false,
            follow_target_pos_ned: [0.0; 3],
            follow_target_vel_ned: [0.0; 3],
            smart_rtl_index: 0,
            rtl_altitude_m: 15.0,
            max_lean_rad: 0.52,
            max_acro_rate_rad_s: 3.5,
            max_yaw_rate_rad_s: 2.0,
            land_descent_mps: 0.8,
            fw_loiter_radius_m: 45.0,
            target_alt_m: 0.0,
            target_pos_ne: [0.0; 2],
            target_heading_ne: [1.0, 0.0],
            guided_target_ned: [0.0, 0.0, -10.0],
            guided_att_override: None,
            guided_pose_se3: None,
            rtl_phase: RtlPhase::Climb,
            mission_prev_ne: [0.0; 2],
            loiter_timer_s: 0.0,
            last_fence_breach: FenceBreach::default(),
            // Legacy callers did not have an arm-state API. Treat a newly
            // constructed manager as active until set_armed(false) is called.
            armed: true,
            auto_disarm_request: false,
            last_applied_failsafe: FailsafeAction::None,
            throw_target_latched: false,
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

    pub fn set_armed(&mut self, armed: bool) {
        if armed && !self.armed {
            self.reset_for_arm_state();
        }
        self.armed = armed;
    }

    pub fn reset_for_arm(&mut self, state: &VehicleState) {
        self.target_alt_m = -state.pos_ned.z();
        self.target_pos_ne = [state.pos_ned.x(), state.pos_ned.y()];
        self.target_heading_ne = state.att_b2n.heading_ne();
        self.mc_nav.reset();
        self.last_applied_failsafe = FailsafeAction::None;
        self.throw_target_latched = false;
    }

    fn reset_for_arm_state(&mut self) {
        self.mc_nav.reset();
    }

    pub fn take_auto_disarm_request(&mut self) -> bool {
        let request = self.auto_disarm_request;
        self.auto_disarm_request = false;
        request
    }

    pub fn apply_params(&mut self, params: &CoreParams) {
        self.rtl_altitude_m = params.rtl_alt_m;
        self.max_lean_rad = params.angle_max_deg.to_radians().clamp(0.05, 1.35);
        self.max_yaw_rate_rad_s = params.pilot_y_rate_dps.to_radians().clamp(0.1, 8.0);
        self.land_descent_mps = params.land_speed_mps.max(0.1);
        self.mc_nav.config.hover_throttle_init = params.mot_thst_hover;
        self.mc_nav.config.max_tilt_rad = self.max_lean_rad;
        self.mc_nav.config.max_climb_mps = params.wpnav_speed_up_mps.max(0.1);
        self.mc_nav.config.max_descent_mps = params.wpnav_speed_dn_mps.max(0.1);
        self.mc_nav.config.pos_kp = params.psc_posxy_p.max(0.0);
        self.mc_nav.config.vel_kp = params.psc_velxy_p.max(0.0);
        self.mc_nav.config.alt_kp = params.psc_posz_p.max(0.0);
        self.mc_nav.config.climb_kp = params.psc_velz_p.max(0.0);
        self.fence.config.enabled = params.fence_enable;
        self.fence.config.max_alt_m = params.fence_alt_max_m;
        self.fence.config.max_radius_m = params.fence_radius_m;
    }

    /// Apply an arbiter decision at the mode layer. Positionless RTL requests
    /// always degrade to a local landing command.
    pub fn apply_failsafe_action(
        &mut self,
        action: FailsafeAction,
        state: &VehicleState,
        vehicle_class: VehicleClass,
    ) {
        if action == FailsafeAction::None {
            self.last_applied_failsafe = FailsafeAction::None;
            return;
        }
        let should_apply = action != self.last_applied_failsafe;
        self.last_applied_failsafe = action;
        if !should_apply {
            return;
        }
        match action {
            FailsafeAction::ReturnToLaunch if state.position_healthy => {
                let target = if is_vtol(vehicle_class) {
                    FlightMode::QRtl
                } else {
                    FlightMode::Rtl
                };
                if self.mode != target {
                    self.enter_mode_unchecked(target, state);
                }
            }
            FailsafeAction::ReturnToLaunch | FailsafeAction::LandImmediately => {
                if self.mode != FlightMode::Land {
                    self.enter_mode_unchecked(FlightMode::Land, state);
                }
            }
            FailsafeAction::DisarmKill | FailsafeAction::None | FailsafeAction::WarnOnly => {}
        }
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

    /// 设置 Guided 模式局部 NED 目标 `[north_m, east_m, down_m]`（清除直接姿态/SE3 覆盖）
    pub fn set_guided_target_ned(&mut self, target_ned: [f32; 3]) {
        self.guided_target_ned = target_ned;
        self.guided_att_override = None;
        self.guided_pose_se3 = None;
    }

    /// 设置固定翼 Land 模式的跑道端点和进近航向。这个接口供 SITL、任务上传器
    /// 和实机着陆任务共同使用，内部仍只保存水平单位航向向量。
    pub fn set_fixed_wing_landing_target(&mut self, runway_ne: [f32; 2], heading_ne: [f32; 2]) {
        let norm = libm::sqrtf(heading_ne[0] * heading_ne[0] + heading_ne[1] * heading_ne[1]);
        if norm.is_finite() && norm > 1e-5 {
            self.target_heading_ne = [heading_ne[0] / norm, heading_ne[1] / norm];
        }
        self.target_pos_ne = runway_ne;
    }

    /// 设置 Guided 全姿态 $SO(3)$ 四元数与集体推力直接指令（支持 ±90° 垂直与 180° 倒飞）
    pub fn set_guided_attitude(
        &mut self,
        target_att: Quat<BodyFrd, WorldNed>,
        collective_thrust: f32,
        attitude_mode: AttitudeControlMode,
    ) {
        self.guided_att_override = Some((
            Quat::from_wxyz_normalized(
                target_att.wxyz[0],
                target_att.wxyz[1],
                target_att.wxyz[2],
                target_att.wxyz[3],
            ),
            clamp_f32(collective_thrust, 0.0, 1.0),
            attitude_mode,
        ));
        self.guided_pose_se3 = None;
    }

    /// 设置 Guided 6-DOF 单位对偶四元数 $SE(3)$ 位姿目标
    pub fn set_guided_pose_se3(&mut self, pose: DualQuat<BodyFrd, WorldNed>) {
        let norm = pose.normalized();
        self.guided_pose_se3 = Some(norm);
        self.guided_att_override = None;
        self.guided_target_ned = norm.translation().raw;
        self.target_heading_ne = norm.rotation().heading_ne();
    }

    /// 更新 Follow 模式的目标机状态。目标数据通常来自 MAVLink FOLLOW_TARGET 或 DroneCAN。
    pub fn set_follow_target(&mut self, position_ned: [f32; 3], velocity_ned: [f32; 3]) {
        self.follow_target_pos_ned = position_ned;
        self.follow_target_vel_ned = velocity_ned;
        self.follow_target_valid = true;
    }

    pub fn clear_follow_target(&mut self) {
        self.follow_target_valid = false;
    }

    pub fn clear_smart_rtl_path(&mut self) {
        self.smart_rtl_path.clear();
    }

    pub fn set_terrain_cell(&mut self, x: usize, y: usize, altitude_m: f32) -> bool {
        self.terrain.set_cell(x, y, altitude_m)
    }

    pub fn configure_terrain(&mut self, origin_ne_m: [f32; 2], cell_size_m: f32) {
        self.terrain.configure(origin_ne_m, cell_size_m);
    }

    pub fn update_obstacle_sector(&mut self, sector: usize, distance_m: f32) -> bool {
        self.avoidance.update_sector(sector, distance_m)
    }

    pub fn update_landing_target(&mut self, observation: LandingTargetObservation) {
        self.precision_landing.update_observation(observation);
    }

    pub fn update_parachute(&mut self, dt_s: f32, input: ParachuteInputs) -> u16 {
        self.parachute.update(dt_s, input)
    }

    pub fn update_adsb_target(&mut self, target: TrafficTarget) {
        self.adsb.update(target);
    }

    /// 获取当前 Guided 6-DOF 对偶四元数目标（若未设定则由 `guided_target_ned` 与期望航向构造）
    pub fn guided_pose_se3(&self) -> DualQuat<BodyFrd, WorldNed> {
        if let Some(pose) = self.guided_pose_se3 {
            pose
        } else {
            DualQuat::from_rotation_translation(
                Quat::from_heading_ne(self.target_heading_ne),
                rp_math::Vec3::new(
                    self.guided_target_ned[0],
                    self.guided_target_ned[1],
                    self.guided_target_ned[2],
                ),
            )
        }
    }
}

#[cfg(test)]
mod tests;
