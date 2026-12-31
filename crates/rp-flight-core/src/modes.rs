//! 统一多模式飞行状态管理器（纯 `no_std`，零堆分配，全程原生 $SO(3)$ 四元数 / $SE(3)$ 对偶四元数，零欧拉角内部转换）。
//!
//! 整合 `MissionStore`、`GeoFenceChecker`、`RallyStore`、`MulticopterNavController`、
//! `L1Controller`、`TecsController` 与 `VtolTransitionManager`，将任意 `FlightMode`
//! 统一解算为无奇异的内环四元数控制期望 `AttitudeRateSetpoint`。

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
                | FlightMode::Circle
                | FlightMode::PosHold
                | FlightMode::SmartRtl
                | FlightMode::Follow
                | FlightMode::FlowHold
                | FlightMode::ZigZag
                | FlightMode::SystemId
                | FlightMode::Brake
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
        self.mode = new_mode;
        self.target_alt_m = -state.pos_ned.z();
        self.target_pos_ne = [state.pos_ned.x(), state.pos_ned.y()];
        self.target_heading_ne = state.att_b2n.heading_ne();
        self.mission_prev_ne = [state.pos_ned.x(), state.pos_ned.y()];
        self.loiter_timer_s = 0.0;
        self.landing_detector.reset();
        if matches!(
            new_mode,
            FlightMode::Land | FlightMode::Rtl | FlightMode::QRtl
        ) {
            self.fixed_wing_landing.reset();
        }

        match new_mode {
            FlightMode::Rtl | FlightMode::QRtl => {
                self.rtl_phase = RtlPhase::Climb;
            }
            FlightMode::SmartRtl => {
                self.rtl_phase = RtlPhase::Cruise;
                self.smart_rtl_index = self
                    .smart_rtl_path
                    .nearest_reverse_index(state.pos_ned.raw)
                    .unwrap_or(0);
            }
            FlightMode::Circle => {
                self.circle.reset(
                    [state.pos_ned.x(), state.pos_ned.y()],
                    -state.pos_ned.z(),
                    heading_angle(state.att_b2n.heading_ne()),
                );
            }
            FlightMode::Throw => {
                self.throw_detector.reset();
                self.throw_target_latched = false;
            }
            FlightMode::SystemId => self.system_id.reset(),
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

        if !self.armed {
            self.target_alt_m = -state.pos_ned.z();
            self.target_pos_ne = [state.pos_ned.x(), state.pos_ned.y()];
            self.target_heading_ne = state.att_b2n.heading_ne();
            self.mc_nav.reset();
        }

        self.adsb.advance_time(dt);
        if self.home.valid {
            let threat = self.adsb.nearest_threat(
                self.home.lat_1e7,
                self.home.lon_1e7,
                self.home.alt_m - state.pos_ned.z(),
            );
            if threat.valid && threat.threat_level >= 2 {
                return self.update_stabilize(dt, vehicle_class, rc, state);
            }
        }

        self.terrain.advance_time(dt);
        if self.armed && state.position_healthy {
            let current_altitude = -state.pos_ned.z();
            let terrain_query = self
                .terrain
                .query([state.pos_ned.x(), state.pos_ned.y()], current_altitude);
            if let Some(target_altitude) = self
                .terrain_follower
                .target_altitude(terrain_query, current_altitude)
            {
                self.target_alt_m = target_altitude;
            }
        }
        let avoidance = self.avoidance.choose(
            heading_angle(state.att_b2n.heading_ne()),
            params.wpnav_speed_mps,
        );
        if avoidance.emergency_stop {
            return self.update_stabilize(dt, vehicle_class, rc, state);
        }

        // 1. 电子围栏实时评估并与输入 Failsafe 合并取更高严重级别
        let (breach, fence_action) = self.fence.check(state.pos_ned.raw, self.home.ned_origin);
        self.last_fence_breach = breach;
        let eff_failsafe = higher_priority_failsafe(failsafe_action, fence_action);
        if eff_failsafe == FailsafeAction::None {
            self.last_applied_failsafe = FailsafeAction::None;
        } else {
            self.last_applied_failsafe = eff_failsafe;
        }

        // SmartRTL 记录有效位置，反向轨迹只在低频模式层使用，不进入 4 kHz 热路径。
        if state.position_healthy && self.mode != FlightMode::SmartRtl {
            self.smart_rtl_path.push(state.pos_ned.raw);
        }

        // 2. 强制安全覆盖：紧急停桨 / 立即降落 / 无 GPS 降级返航
        match eff_failsafe {
            FailsafeAction::DisarmKill => {
                return AttitudeRateSetpoint::zero();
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

        // 3. 按当前模式解算制导与全姿态四元数/推力期望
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
            FlightMode::Circle => self.update_circle(dt, vehicle_class, state, params),
            FlightMode::PosHold => self.update_pos_hold(dt, vehicle_class, rc, state, params),
            FlightMode::Brake => self.update_brake(dt, vehicle_class, state, params),
            FlightMode::Follow => self.update_follow(dt, vehicle_class, state, params),
            FlightMode::SmartRtl => self.update_smart_rtl(dt, vehicle_class, state, params),
            FlightMode::Throw => self.update_throw(dt, vehicle_class, state, params),
            FlightMode::SystemId => self.update_system_id(dt, vehicle_class, state, params),
            FlightMode::GuidedNoGps => self.update_guided(dt, vehicle_class, state, params),
            FlightMode::FlowHold => self.update_loiter(dt, vehicle_class, rc, state, params),
            FlightMode::ZigZag => self.update_loiter(dt, vehicle_class, rc, state, params),
            FlightMode::Drift | FlightMode::Sport => {
                // Dedicated Sport/Drift controllers are pending. Keep self-leveling safety.
                self.update_stabilize(dt, vehicle_class, rc, state)
            }
            FlightMode::Autorotate | FlightMode::Turtle => {
                self.update_acro(dt, vehicle_class, rc, state)
            }
            FlightMode::AutoTune => self.update_stabilize(dt, vehicle_class, rc, state),
        }
    }

    fn update_manual(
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

    fn update_acro(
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

    fn update_stabilize(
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

    fn update_alt_hold(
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

    fn update_position_target(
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

    fn update_circle(
        &mut self,
        dt: f32,
        _vehicle_class: VehicleClass,
        state: &VehicleState,
        _params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        let target = self.circle.update(dt);
        self.update_position_target(dt, state, target.position_ned, target.heading_ne, 8.0)
    }

    fn update_pos_hold(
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

    fn update_brake(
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

    fn update_follow(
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

    fn update_smart_rtl(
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

    fn update_throw(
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

    fn update_system_id(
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

    fn update_guided(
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

    fn update_land(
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

    fn update_fbwa(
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

    fn update_cruise(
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

    fn fly_mc_to_point(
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

/// 由水平航向单位向量 + 摇杆滚转/俯仰倾角在 $SO(3)$ 上直接复合构造目标四元数（各向同性倾角，零欧拉角）
#[inline]
fn quat_from_heading_and_stick_tilt(
    heading_ne: [f32; 2],
    roll_rad: f32,
    pitch_rad: f32,
) -> Quat<BodyFrd, WorldNed> {
    let q_yaw = Quat::<BodyFrd, WorldNed>::from_heading_ne(heading_ne);
    let q_tilt = Quat::<BodyFrd, BodyFrd>::exp_so3([roll_rad, pitch_rad, 0.0]);
    Quat::compose(q_yaw, q_tilt)
}

/// 由水平航向单位向量 + 固定翼气动坡度/俯仰角通过 $SO(3)$ 群乘构造目标四元数（无欧拉角反解奇异）
#[inline]
fn quat_from_heading_and_bank_pitch(
    heading_ne: [f32; 2],
    bank_rad: f32,
    pitch_rad: f32,
) -> Quat<BodyFrd, WorldNed> {
    let q_yaw = Quat::<BodyFrd, WorldNed>::from_heading_ne(heading_ne);
    let q_pitch = Quat::<BodyFrd, BodyFrd>::from_axis_angle([0.0, 1.0, 0.0], pitch_rad);
    let q_roll = Quat::<BodyFrd, BodyFrd>::from_axis_angle([1.0, 0.0, 0.0], bank_rad);
    Quat::compose(Quat::compose(q_yaw, q_pitch), q_roll)
}

#[inline]
fn normalize_ne(v: [f32; 2]) -> [f32; 2] {
    let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1]);
    if n > 1e-6 && n.is_finite() {
        [v[0] / n, v[1] / n]
    } else {
        [1.0, 0.0]
    }
}

#[inline]
fn rotate_heading_ne(h: [f32; 2], d_yaw: f32) -> [f32; 2] {
    let (s, c) = libm::sincosf(d_yaw);
    normalize_ne([c * h[0] - s * h[1], s * h[0] + c * h[1]])
}

#[inline(always)]
fn heading_ne_to_bearing_rad(h: [f32; 2]) -> f32 {
    libm::atan2f(h[1], h[0])
}

#[inline(always)]
fn bearing_rad_to_heading_ne(bearing_rad: f32) -> [f32; 2] {
    let (s, c) = libm::sincosf(bearing_rad);
    [c, s]
}

#[inline(always)]
fn heading_angle(h: [f32; 2]) -> f32 {
    libm::atan2f(h[1], h[0])
}

#[inline(always)]
fn horizontal_heading(v: [f32; 2]) -> [f32; 2] {
    normalize_ne(v)
}

#[inline(always)]
fn is_vtol(class: VehicleClass) -> bool {
    matches!(
        class,
        VehicleClass::VtolQuadPlane | VehicleClass::VtolTiltrotor
    )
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
    libm::sqrtf(state.vel_ned.x() * state.vel_ned.x() + state.vel_ned.y() * state.vel_ned.y())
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
    use core::f32::consts::{FRAC_PI_2, PI};
    use rp_math::Vec3;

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
    fn rtl_failsafe_progresses_past_climb_without_resetting() {
        let params = CoreParams::default();
        let rc = RcInput::default();
        let mut mgr = FlightModeManager::new(FlightMode::Stabilize);
        let home = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
        mgr.set_home_from_state(&home, 0, 0, 0.0);
        let far = healthy_state([40.0, 0.0, -15.0], [0.0; 3], true);
        mgr.apply_failsafe_action(
            FailsafeAction::ReturnToLaunch,
            &far,
            VehicleClass::QuadCopter,
        );
        assert_eq!(mgr.mode(), FlightMode::Rtl);
        mgr.apply_failsafe_action(
            FailsafeAction::ReturnToLaunch,
            &far,
            VehicleClass::QuadCopter,
        );
        let _ = mgr.update(
            0.002,
            VehicleClass::QuadCopter,
            &rc,
            &far,
            &params,
            FailsafeAction::ReturnToLaunch,
        );
        assert_eq!(mgr.rtl_phase(), RtlPhase::Cruise);
        let near = healthy_state([0.0, 0.0, -15.0], [0.0; 3], true);
        for _ in 0..2 {
            mgr.apply_failsafe_action(
                FailsafeAction::ReturnToLaunch,
                &near,
                VehicleClass::QuadCopter,
            );
            let _ = mgr.update(
                0.002,
                VehicleClass::QuadCopter,
                &rc,
                &near,
                &params,
                FailsafeAction::ReturnToLaunch,
            );
        }
        assert_eq!(mgr.rtl_phase(), RtlPhase::DescendLand);
        let landed = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
        for _ in 0..600 {
            mgr.apply_failsafe_action(
                FailsafeAction::ReturnToLaunch,
                &landed,
                VehicleClass::QuadCopter,
            );
            let _ = mgr.update(
                0.002,
                VehicleClass::QuadCopter,
                &rc,
                &landed,
                &params,
                FailsafeAction::ReturnToLaunch,
            );
        }
        assert!(mgr.take_auto_disarm_request());
    }

    #[test]
    fn throw_mode_latches_target_altitude_without_runaway() {
        let params = CoreParams::default();
        let rc = RcInput::default();
        let state = healthy_state([0.0, 0.0, -10.0], [4.0, 0.0, 0.0], true);
        let mut mgr = FlightModeManager::new(FlightMode::Throw);
        let _ = mgr.update(
            0.2,
            VehicleClass::QuadCopter,
            &rc,
            &state,
            &params,
            FailsafeAction::None,
        );
        let target = mgr.target_alt_m;
        assert!((target - 15.0).abs() < 1e-5);
        for _ in 0..10 {
            let _ = mgr.update(
                0.002,
                VehicleClass::QuadCopter,
                &rc,
                &state,
                &params,
                FailsafeAction::None,
            );
        }
        assert!((mgr.target_alt_m - target).abs() < 1e-5);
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
        let sp_stab = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_roll,
            &st,
            &params,
            FailsafeAction::None,
        );
        let e_stab = sp_stab.target_euler_for_telemetry();
        assert!(e_stab.roll > 0.2);
        assert!(e_stab.pitch < -0.1);
        assert!((sp_stab.collective_thrust - 0.6).abs() < 1e-5);

        // 2. AltHold：载具掉高到 8m（目标 10m）-> 油门高于悬停 0.5
        assert!(mgr.set_mode(FlightMode::AltHold, &st));
        let st_low = healthy_state([0.0, 0.0, -8.0], [0.0; 3], true);
        let sp_alt = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &st_low,
            &params,
            FailsafeAction::None,
        );
        assert!(sp_alt.collective_thrust > 0.55);

        // 3. Loiter：载具漂移至南边 -5m -> 期望推力向量 (-body_z) 应指向北偏上
        assert!(mgr.set_mode(FlightMode::Loiter, &st));
        let st_drift = healthy_state([-5.0, 0.0, -10.0], [0.0; 3], true);
        let sp_loit = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &st_drift,
            &params,
            FailsafeAction::None,
        );
        assert!(
            sp_loit.target_att.body_z_in_to()[0] < -0.05,
            "thrust should tilt North"
        );
        assert!(sp_loit.target_euler_for_telemetry().pitch < -0.05);

        // 4. Auto：依次执行 WP0(20,0,15) -> WP1(20,20,15)
        let ground_home = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
        mgr.set_home_from_state(&ground_home, 300_000_000, 1_200_000_000, 0.0);
        assert!(mgr.mission.set_expected_count(2));
        assert!(mgr
            .mission
            .set_item(MissionItem::local_ned_waypoint(0, 20.0, 0.0, 15.0)));
        assert!(mgr
            .mission
            .set_item(MissionItem::local_ned_waypoint(1, 20.0, 20.0, 15.0)));
        assert!(mgr.set_mode(FlightMode::Auto, &st));
        let sp_wp0 = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &st,
            &params,
            FailsafeAction::None,
        );
        assert!(
            sp_wp0.target_euler_for_telemetry().pitch < -0.05,
            "should pitch forward toward WP0"
        );
        // 到达 WP0 后自动推进至 WP1
        let at_wp0 = healthy_state([20.0, 0.0, -15.0], [0.0; 3], true);
        let _ = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &at_wp0,
            &params,
            FailsafeAction::None,
        );
        assert_eq!(mgr.mission.current_index(), 1);

        // 5. RTL（含备降点）：先爬升至 rtl_altitude -> 巡航返航 -> 到达后降落
        mgr.rally.add(RallyPoint::from_ned(100.0, 0.0, -15.0));
        let far_state = healthy_state([95.0, 0.0, -5.0], [0.0; 3], true);
        assert!(mgr.set_mode(FlightMode::Rtl, &far_state));
        assert_eq!(mgr.rtl_phase(), RtlPhase::Climb);
        let sp_climb = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &far_state,
            &params,
            FailsafeAction::None,
        );
        assert!(
            sp_climb.collective_thrust > 0.6,
            "RTL climb should command high thrust"
        );
        // 爬升到位后切入 Cruise，紧接着位于备降点附近切入 DescendLand
        let high_near_rally = healthy_state([99.5, 0.0, -16.0], [0.0; 3], true);
        let _ = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &high_near_rally,
            &params,
            FailsafeAction::None,
        );
        assert_eq!(mgr.rtl_phase(), RtlPhase::Cruise);
        let _ = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc_neutral,
            &high_near_rally,
            &params,
            FailsafeAction::None,
        );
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
        assert!(
            sp_land.collective_thrust < 0.5,
            "Land mode should descend below hover throttle"
        );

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
        assert!(sp_fbwa.target_euler_for_telemetry().roll > 0.3);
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

    #[test]
    fn full_attitude_modes_have_zero_singularity_at_90deg_pitch_and_180deg_inverted() {
        let params = CoreParams::default();
        let rc = RcInput {
            roll: 0.2,
            pitch: 0.1,
            throttle: 0.5,
            ..Default::default()
        };

        // +90° 垂直仰角（传统欧拉角万向节锁奇点）
        let mut st_vert = healthy_state([0.0, 0.0, -15.0], [0.0; 3], true);
        st_vert.att_b2n = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);

        // 180° 倒飞态
        let mut st_inv = healthy_state([0.0, 0.0, -15.0], [0.0; 3], true);
        st_inv.att_b2n = Quat::from_axis_angle([1.0, 0.0, 0.0], PI);

        let mut mgr = FlightModeManager::new(FlightMode::Acro);
        let sp_acro = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc,
            &st_vert,
            &params,
            FailsafeAction::None,
        );
        assert_eq!(sp_acro.attitude_mode, AttitudeControlMode::RateOnly);
        assert!(sp_acro.target_att.is_finite());

        assert!(mgr.set_mode(FlightMode::Stabilize, &st_inv));
        let sp_stab = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc,
            &st_inv,
            &params,
            FailsafeAction::None,
        );
        assert!(sp_stab.target_att.is_finite());

        assert!(mgr.set_mode(FlightMode::Guided, &st_vert));
        let q_tailsitter = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
        mgr.set_guided_attitude(q_tailsitter, 0.55, AttitudeControlMode::GeometricSo3);
        let sp_g = mgr.update(
            0.02,
            VehicleClass::QuadCopter,
            &rc,
            &st_vert,
            &params,
            FailsafeAction::None,
        );
        assert_eq!(sp_g.attitude_mode, AttitudeControlMode::GeometricSo3);
        assert!(sp_g.target_att.angle_to(q_tailsitter) < 1e-5);

        let target_pose =
            DualQuat::from_rotation_translation(q_tailsitter, Vec3::new(10.0, -4.0, -20.0));
        mgr.set_guided_pose_se3(target_pose);
        let recovered = mgr.guided_pose_se3();
        assert!(recovered.real.angle_to(q_tailsitter) < 1e-5);
        assert!((recovered.translation() - target_pose.translation()).norm() < 1e-4);
    }
}
