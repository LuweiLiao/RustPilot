//! Mode switching prerequisites and entry transitions.

use super::*;

impl FlightModeManager {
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

    pub(super) fn enter_mode_unchecked(&mut self, new_mode: FlightMode, state: &VehicleState) {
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
}

impl FlightModeManager {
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
}

/// 由水平航向单位向量 + 摇杆滚转/俯仰倾角在 $SO(3)$ 上直接复合构造目标四元数（各向同性倾角，零欧拉角）
#[inline]
pub(super) fn quat_from_heading_and_stick_tilt(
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
pub(super) fn quat_from_heading_and_bank_pitch(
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
pub(super) fn normalize_ne(v: [f32; 2]) -> [f32; 2] {
    let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1]);
    if n > 1e-6 && n.is_finite() {
        [v[0] / n, v[1] / n]
    } else {
        [1.0, 0.0]
    }
}

#[inline]
pub(super) fn rotate_heading_ne(h: [f32; 2], d_yaw: f32) -> [f32; 2] {
    let (s, c) = libm::sincosf(d_yaw);
    normalize_ne([c * h[0] - s * h[1], s * h[0] + c * h[1]])
}

#[inline(always)]
pub(super) fn heading_ne_to_bearing_rad(h: [f32; 2]) -> f32 {
    libm::atan2f(h[1], h[0])
}

#[inline(always)]
pub(super) fn bearing_rad_to_heading_ne(bearing_rad: f32) -> [f32; 2] {
    let (s, c) = libm::sincosf(bearing_rad);
    [c, s]
}

#[inline(always)]
pub(super) fn heading_angle(h: [f32; 2]) -> f32 {
    libm::atan2f(h[1], h[0])
}

#[inline(always)]
pub(super) fn horizontal_heading(v: [f32; 2]) -> [f32; 2] {
    normalize_ne(v)
}

#[inline(always)]
pub(super) fn is_vtol(class: VehicleClass) -> bool {
    matches!(
        class,
        VehicleClass::VtolQuadPlane | VehicleClass::VtolTiltrotor
    )
}

#[inline(always)]
pub(super) fn vtol_aux_value(class: VehicleClass, fw_weight: f32, tilt_rad: f32) -> f32 {
    match class {
        VehicleClass::VtolQuadPlane => fw_weight,
        VehicleClass::VtolTiltrotor => tilt_rad,
        _ => 0.0,
    }
}

#[inline(always)]
pub(super) fn apply_deadzone(v: f32, dz: f32) -> f32 {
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
pub(super) fn horiz_dist(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dn = a[0] - b[0];
    let de = a[1] - b[1];
    libm::sqrtf(dn * dn + de * de)
}

#[inline(always)]
pub(super) fn effective_airspeed(state: &VehicleState) -> f32 {
    if let Some(ias) = state.airspeed_mps {
        if ias.is_finite() && ias > 0.5 {
            return ias;
        }
    }
    libm::sqrtf(state.vel_ned.x() * state.vel_ned.x() + state.vel_ned.y() * state.vel_ned.y())
        .max(1.0)
}

pub(super) const fn failsafe_rank(action: FailsafeAction) -> u8 {
    match action {
        FailsafeAction::None => 0,
        FailsafeAction::WarnOnly => 1,
        FailsafeAction::ReturnToLaunch => 2,
        FailsafeAction::LandImmediately => 3,
        FailsafeAction::DisarmKill => 4,
    }
}

pub(super) const fn higher_priority_failsafe(
    a: FailsafeAction,
    b: FailsafeAction,
) -> FailsafeAction {
    if failsafe_rank(a) >= failsafe_rank(b) {
        a
    } else {
        b
    }
}
