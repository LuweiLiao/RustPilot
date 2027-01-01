#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 核心安全状态机：Type-State 解锁门禁、Failsafe 仲裁、控制权仲裁器、任务/围栏与全机型飞行模式管理器。

pub mod adsb;
pub mod advanced_modes;
pub mod authority;
pub mod avoidance;
pub mod camera;
pub mod failsafe;
pub mod mission;
pub mod modes;
pub mod motor_test;
pub mod nav;
pub mod parachute;
pub mod precision_land;
pub mod terrain;

pub use adsb::{AdsbThreat, AdsbTracker, TrafficTarget, ADSB_TRACKS};
pub use advanced_modes::{
    BrakeController, CircleController, FollowController, GuidanceTarget, SmartRtlPath,
    SystemIdExcitation, ThrowDetector, ThrowState,
};
pub use authority::*;
pub use avoidance::{AvoidanceDecision, ObstacleAvoidance, AVOIDANCE_SECTORS};
pub use camera::{CameraTriggerScheduler, GimbalTarget};
pub use failsafe::{
    AdvancedFailsafeArbiter, FailsafeDecision, FailsafeInputs, FailsafePolicy, FailsafeSource,
};
pub use parachute::{ParachuteConfig, ParachuteController, ParachuteInputs, ParachuteState};
pub use precision_land::{LandingCommand, LandingTargetObservation, PrecisionLandingController};
pub use terrain::{TerrainFollower, TerrainGrid, TerrainQuery, TERRAIN_GRID_CELLS};

pub use mission::{
    point_in_polygon, FenceBreach, GeoFenceChecker, GeoFenceConfig, MissionItem, MissionStore,
    RallyPoint, RallyStore, MAV_CMD_DO_JUMP, MAV_CMD_DO_SET_SERVO, MAV_CMD_DO_VTOL_TRANSITION,
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_LOITER_TIME, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_UNLIM,
    MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT, MAV_FRAME_GLOBAL,
    MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_LOCAL_NED, MAX_FENCE_VERTICES,
};
pub use modes::{FlightModeManager, HomePosition, RtlPhase};
pub use motor_test::{
    MotorTestController, MotorTestRejectReason, MotorTestRequest, MotorTestThrottleType,
    MAV_CMD_DO_MOTOR_TEST, MAX_MOTOR_CHANNELS, MOTOR_TEST_MAX_PWM_US, MOTOR_TEST_MAX_TIMEOUT_S,
    MOTOR_TEST_MIN_PWM_US, MOTOR_TEST_ORDER_BOARD, MOTOR_TEST_ORDER_DEFAULT,
    MOTOR_TEST_ORDER_SEQUENCE, MOTOR_TEST_SERVO_NEUTRAL_US,
};
pub use nav::{
    FixedWingLandingConfig, FixedWingLandingController, FixedWingLandingOutput,
    FixedWingLandingPhase, L1Config, L1Controller, LandingDetector, MulticopterNavConfig,
    MulticopterNavController, TecsConfig, TecsController, TecsOutput, VtolBlend, VtolPhase,
    VtolTransitionConfig, VtolTransitionManager,
};

use core::marker::PhantomData;
use rp_bus::{ActuatorCommand, BatteryStatus, RcInput, TimestampUs, VehicleState};
use rp_math::clamp_f32;
use rp_params::CoreParams;

/// Type-State 标记：未解锁（API 层面禁止下发推力）
#[derive(Copy, Clone, Debug)]
pub struct Disarmed;

/// Type-State 标记：已通过全部 Pre-Arm 检查并解锁
#[derive(Copy, Clone, Debug)]
pub struct Armed;

/// Pre-Arm 失败原因位掩码
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct PreArmFlags {
    pub attitude_unhealthy: bool,
    pub battery_too_low: bool,
    pub rc_failsafe: bool,
    pub throttle_not_low: bool,
    pub emergency_killed: bool,
}

/// Detailed pre-arm inputs. Integrators can populate the optional health and
/// calibration signals from their estimator and board drivers without changing
/// the legacy `try_arm` call signature.
#[derive(Copy, Clone, Debug)]
pub struct PreArmChecks {
    pub safety_switch_disengaged: bool,
    pub emergency_stop: bool,
    pub gyro_calibrated: bool,
    pub accel_calibrated: bool,
    pub imu_healthy: bool,
    pub imu_agreeing: bool,
    pub baro_healthy: bool,
    pub compass_healthy: bool,
    pub board_5v: f32,
    pub rc_present: bool,
    pub rc_calibrated: bool,
    pub position_required: bool,
    pub arming_check: u32,
}

impl Default for PreArmChecks {
    fn default() -> Self {
        Self {
            safety_switch_disengaged: true,
            emergency_stop: false,
            gyro_calibrated: true,
            accel_calibrated: true,
            imu_healthy: true,
            imu_agreeing: true,
            baro_healthy: true,
            compass_healthy: true,
            board_5v: 5.0,
            rc_present: true,
            rc_calibrated: true,
            position_required: false,
            arming_check: u32::MAX,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct PreArmFailure(pub &'static str);

impl PreArmFailure {
    pub const fn reason(self) -> &'static str {
        self.0
    }
}

pub mod prearm_bits {
    pub const ALL: u32 = 1 << 0;
    pub const BARO: u32 = 1 << 1;
    pub const COMPASS: u32 = 1 << 2;
    pub const GPS: u32 = 1 << 3;
    pub const INS: u32 = 1 << 4;
    pub const PARAMS: u32 = 1 << 5;
    pub const RC: u32 = 1 << 6;
    pub const VOLTAGE: u32 = 1 << 7;
    pub const LOGGING: u32 = 1 << 8;
    pub const SAFETY: u32 = 1 << 9;
}

impl PreArmFlags {
    pub const fn all_ok(&self) -> bool {
        !self.attitude_unhealthy
            && !self.battery_too_low
            && !self.rc_failsafe
            && !self.throttle_not_low
            && !self.emergency_killed
    }
}

/// Type-State 受保护执行器输出构建器（严格线性所有权，禁止 `Copy`/`Clone` 防止上锁后伪造 Armed 令牌）
#[derive(Debug)]
pub struct SafetyOutputStage<State> {
    _state: PhantomData<State>,
}

impl SafetyOutputStage<Disarmed> {
    pub const fn new_disarmed() -> Self {
        Self {
            _state: PhantomData,
        }
    }

    /// 未解锁状态下只允许产出安全关断/中立帧（API 层面杜绝误出力）
    pub fn safe_disarmed_frame(&self, now: TimestampUs) -> ActuatorCommand {
        ActuatorCommand {
            timestamp: now,
            armed: false,
            normalized: [0.0; 16],
            pwm_us: [1000; 16],
        }
    }

    /// 唯一合法的解锁入口：必须通过全部 Pre-Arm 安全检查
    pub fn try_arm(
        self,
        state: &VehicleState,
        battery: &BatteryStatus,
        rc: &RcInput,
        params: &CoreParams,
        emergency_killed: bool,
    ) -> Result<SafetyOutputStage<Armed>, (Self, PreArmFlags)> {
        let flags = PreArmFlags {
            attitude_unhealthy: !state.attitude_healthy,
            battery_too_low: params.batt_monitor != 0
                && (!battery.healthy
                    || battery.voltage_v < params.batt_arm_volt.max(params.batt_low_volt)),
            rc_failsafe: rc.failsafe,
            throttle_not_low: rc.throttle > 0.08,
            emergency_killed,
        };
        if flags.all_ok() {
            Ok(SafetyOutputStage {
                _state: PhantomData,
            })
        } else {
            Err((self, flags))
        }
    }

    /// Full pre-arm gate with explicit health and calibration evidence.
    pub fn try_arm_checked(
        self,
        state: &VehicleState,
        battery: &BatteryStatus,
        rc: &RcInput,
        params: &CoreParams,
        checks: &PreArmChecks,
    ) -> Result<SafetyOutputStage<Armed>, (Self, PreArmFailure)> {
        let enabled = |bit: u32| {
            checks.arming_check != 0
                && (checks.arming_check & prearm_bits::ALL != 0 || checks.arming_check & bit != 0)
        };
        let fail = |s| Err((self, PreArmFailure(s)));
        if enabled(prearm_bits::SAFETY) && !checks.safety_switch_disengaged {
            return fail("PreArm: safety switch engaged");
        }
        if checks.emergency_stop {
            return fail("PreArm: emergency stop active");
        }
        if enabled(prearm_bits::INS) {
            if !checks.gyro_calibrated
                || !checks.accel_calibrated
                || !checks.imu_healthy
                || !checks.imu_agreeing
                || !state.attitude_healthy
            {
                return fail("PreArm: IMU calibration or health failure");
            }
            let rpy = state.att_b2n.to_euler();
            let max_tilt = 20.0_f32.to_radians();
            if rpy.roll.abs() > max_tilt || rpy.pitch.abs() > max_tilt {
                return fail("PreArm: vehicle leaning");
            }
        }
        if enabled(prearm_bits::BARO) && !checks.baro_healthy {
            return fail("PreArm: barometer unhealthy");
        }
        if enabled(prearm_bits::COMPASS) && params.compass_enable && !checks.compass_healthy {
            return fail("PreArm: compass unhealthy");
        }
        if enabled(prearm_bits::VOLTAGE) && !(4.3..=5.5).contains(&checks.board_5v) {
            return fail("PreArm: board 5V rail out of range");
        }
        if enabled(prearm_bits::VOLTAGE)
            && params.batt_monitor != 0
            && (!battery.healthy
                || battery.voltage_v < params.batt_arm_volt.max(params.batt_low_volt))
        {
            return fail("PreArm: battery unhealthy or voltage low");
        }
        if enabled(prearm_bits::RC) {
            if !checks.rc_present || rc.failsafe {
                return fail("PreArm: RC not found");
            }
            if rc.throttle >= 0.08 {
                return fail("PreArm: Throttle not low");
            }
            if !checks.rc_calibrated {
                return fail("PreArm: RC not calibrated");
            }
        }
        if checks.position_required && !state.position_healthy {
            return fail("PreArm: position estimate unhealthy");
        }
        Ok(SafetyOutputStage {
            _state: PhantomData,
        })
    }
}

impl SafetyOutputStage<Armed> {
    /// 仅 Armed 状态拥有下发有效推进指令的方法
    pub fn build_armed_frame(
        &self,
        now: TimestampUs,
        normalized: &[f32; 16],
        is_bipolar_servo: &[bool; 16],
    ) -> ActuatorCommand {
        let mut pwm = [1000u16; 16];
        let mut clean = [0.0f32; 16];
        for i in 0..16 {
            if is_bipolar_servo[i] {
                let v = clamp_f32(normalized[i], -1.0, 1.0);
                clean[i] = v;
                pwm[i] = (1500.0 + v * 500.0) as u16;
            } else {
                let v = clamp_f32(normalized[i], 0.0, 1.0);
                clean[i] = v;
                pwm[i] = (1000.0 + v * 1000.0) as u16;
            }
        }
        ActuatorCommand {
            timestamp: now,
            armed: true,
            normalized: clean,
            pwm_us: pwm,
        }
    }

    pub fn disarm(self) -> SafetyOutputStage<Disarmed> {
        SafetyOutputStage {
            _state: PhantomData,
        }
    }
}

/// 统一控制输入源优先级（数值越大优先级越高）
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum ControlAuthority {
    ScriptSandbox = 1,
    OffboardOrMission = 2,
    PilotRc = 3,
    SafetyFailsafe = 4,
    EmergencyStop = 5,
}

/// Failsafe 触发动作分级
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FailsafeAction {
    None,
    WarnOnly,
    ReturnToLaunch,
    LandImmediately,
    DisarmKill,
}

/// 确定性 Failsafe 仲裁器
#[derive(Copy, Clone, Debug, Default)]
pub struct FailsafeArbiter {
    pub active_action: Option<FailsafeAction>,
    pub advanced: AdvancedFailsafeArbiter,
}

impl FailsafeArbiter {
    pub fn evaluate(
        &mut self,
        state: &VehicleState,
        battery: &BatteryStatus,
        rc: &RcInput,
        params: &CoreParams,
        emergency_stop: bool,
    ) -> FailsafeAction {
        let action = if emergency_stop {
            FailsafeAction::DisarmKill
        } else if !state.attitude_healthy
            || (battery.healthy && battery.voltage_v <= params.batt_crt_volt)
        {
            FailsafeAction::LandImmediately
        } else if rc.failsafe || (battery.healthy && battery.voltage_v <= params.batt_low_volt) {
            FailsafeAction::ReturnToLaunch
        } else {
            FailsafeAction::None
        };
        self.active_action = Some(action);
        action
    }

    /// 使用 ArduPilot 风格的多来源、带去抖和恢复滞回的失控仲裁。
    pub fn evaluate_extended(&mut self, dt_s: f32, input: FailsafeInputs) -> FailsafeDecision {
        let decision = self.advanced.evaluate(dt_s, input);
        self.active_action = Some(decision.action);
        decision
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_math::{EulerRpy, Quat};

    #[test]
    fn arming_gate_blocks_high_throttle_and_low_battery() {
        let stage = SafetyOutputStage::new_disarmed();
        let state = VehicleState {
            attitude_healthy: true,
            ..Default::default()
        };
        let battery = BatteryStatus {
            voltage_v: 19.5,
            healthy: true,
            ..Default::default()
        };
        let rc = RcInput {
            throttle: 0.3,
            ..Default::default()
        };
        let params = CoreParams::default();

        let err = stage
            .try_arm(&state, &battery, &rc, &params, false)
            .unwrap_err();
        assert!(err.1.battery_too_low);
        assert!(err.1.throttle_not_low);
        assert!(!err.1.attitude_unhealthy);
    }

    #[test]
    fn arming_gate_succeeds_and_produces_pwm() {
        let stage = SafetyOutputStage::new_disarmed();
        let state = VehicleState {
            attitude_healthy: true,
            ..Default::default()
        };
        let battery = BatteryStatus {
            voltage_v: 24.0,
            healthy: true,
            ..Default::default()
        };
        let rc = RcInput {
            throttle: 0.0,
            failsafe: false,
            ..Default::default()
        };
        let armed = stage
            .try_arm(&state, &battery, &rc, &CoreParams::default(), false)
            .expect("should arm cleanly");
        let mut norm = [0.0f32; 16];
        norm[0] = 0.5;
        norm[3] = -0.5;
        let mut bipolar = [false; 16];
        bipolar[3] = true;
        let cmd = armed.build_armed_frame(TimestampUs(1000), &norm, &bipolar);
        assert!(cmd.armed);
        assert_eq!(cmd.pwm_us[0], 1500);
        assert_eq!(cmd.pwm_us[3], 1250);
    }

    #[test]
    fn checked_prearm_rejects_lean_and_unhealthy_battery() {
        let state = VehicleState {
            attitude_healthy: true,
            att_b2n: Quat::from_euler(EulerRpy {
                roll: 25.0_f32.to_radians(),
                pitch: 0.0,
                yaw: 0.0,
            }),
            ..Default::default()
        };
        let battery = BatteryStatus {
            voltage_v: 24.0,
            healthy: true,
            ..Default::default()
        };
        let rc = RcInput::default();
        let params = CoreParams::default();
        let checks = PreArmChecks::default();
        let err = SafetyOutputStage::new_disarmed()
            .try_arm_checked(&state, &battery, &rc, &params, &checks)
            .unwrap_err();
        assert_eq!(err.1.reason(), "PreArm: vehicle leaning");

        let level = VehicleState {
            attitude_healthy: true,
            ..Default::default()
        };
        let bad_battery = BatteryStatus {
            voltage_v: 24.0,
            healthy: false,
            ..Default::default()
        };
        let err = SafetyOutputStage::new_disarmed()
            .try_arm_checked(&level, &bad_battery, &rc, &params, &checks)
            .unwrap_err();
        assert_eq!(err.1.reason(), "PreArm: battery unhealthy or voltage low");
    }

    #[test]
    fn checked_prearm_arming_check_zero_allows_bench_battery_bypass() {
        let state = VehicleState {
            attitude_healthy: true,
            ..Default::default()
        };
        let battery = BatteryStatus {
            voltage_v: 0.0,
            healthy: false,
            ..Default::default()
        };
        let rc = RcInput {
            throttle: 0.5,
            failsafe: true,
            ..Default::default()
        };
        let checks = PreArmChecks {
            arming_check: 0,
            ..PreArmChecks::default()
        };
        assert!(SafetyOutputStage::new_disarmed()
            .try_arm_checked(&state, &battery, &rc, &CoreParams::default(), &checks)
            .is_ok());
    }
}
