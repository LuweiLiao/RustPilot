#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 核心安全状态机：Type-State 解锁门禁、Failsafe 仲裁、控制权仲裁器、任务/围栏与全机型飞行模式管理器。

pub mod mission;
pub mod modes;
pub mod motor_test;
pub mod nav;
pub mod advanced_modes;
pub mod failsafe;
pub mod terrain;
pub mod avoidance;
pub mod precision_land;
pub mod parachute;
pub mod adsb;
pub mod camera;

pub use advanced_modes::{
    BrakeController, CircleController, FollowController, GuidanceTarget, SmartRtlPath,
    SystemIdExcitation, ThrowDetector, ThrowState,
};
pub use failsafe::{
    AdvancedFailsafeArbiter, FailsafeDecision, FailsafeInputs, FailsafePolicy, FailsafeSource,
};
pub use terrain::{TerrainFollower, TerrainGrid, TerrainQuery, TERRAIN_GRID_CELLS};
pub use avoidance::{AvoidanceDecision, ObstacleAvoidance, AVOIDANCE_SECTORS};
pub use precision_land::{LandingCommand, LandingTargetObservation, PrecisionLandingController};
pub use parachute::{ParachuteConfig, ParachuteController, ParachuteInputs, ParachuteState};
pub use adsb::{AdsbThreat, AdsbTracker, TrafficTarget, ADSB_TRACKS};
pub use camera::{CameraTriggerScheduler, GimbalTarget};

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

impl PreArmFlags {
    pub const fn all_ok(&self) -> bool {
        !self.attitude_unhealthy
            && !self.battery_too_low
            && !self.rc_failsafe
            && !self.throttle_not_low
            && !self.emergency_killed
    }
}

/// Type-State 受保护执行器输出构建器
#[derive(Copy, Clone, Debug)]
pub struct SafetyOutputStage<State> {
    _state: PhantomData<State>,
}

impl SafetyOutputStage<Disarmed> {
    pub const fn new_disarmed() -> Self {
        Self { _state: PhantomData }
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
            battery_too_low: battery.healthy && battery.voltage_v < params.batt_low_volt,
            rc_failsafe: rc.failsafe,
            throttle_not_low: rc.throttle > 0.08,
            emergency_killed,
        };
        if flags.all_ok() {
            Ok(SafetyOutputStage { _state: PhantomData })
        } else {
            Err((self, flags))
        }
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
        SafetyOutputStage { _state: PhantomData }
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
    pub fn evaluate_extended(
        &mut self,
        dt_s: f32,
        input: FailsafeInputs,
    ) -> FailsafeDecision {
        let decision = self.advanced.evaluate(dt_s, input);
        self.active_action = Some(decision.action);
        decision
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

        let err = stage.try_arm(&state, &battery, &rc, &params, false).unwrap_err();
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
}
