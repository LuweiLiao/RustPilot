//! ArduPilot 风格的分层 Failsafe 仲裁器。
//!
//! 这里把触发条件、去抖时间和恢复滞回集中在一个确定性状态机里，避免不同
//! 飞行模式各自实现一套互相冲突的失控逻辑。

use rp_math::clamp_f32;
use rp_params::CoreParams;

/// 触发失控的来源，按安全优先级排序。
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum FailsafeSource {
    None,
    GcsLink,
    RcLink,
    Gps,
    Terrain,
    Ekf,
    BatteryLow,
    BatteryCritical,
    Geofence,
    Crash,
    EmergencyStop,
}

/// 单次评估的所有输入，均为已经由传感器和通信层确认的状态。
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct FailsafeInputs {
    pub emergency_stop: bool,
    pub crash_detected: bool,
    pub rc_lost: bool,
    pub gcs_lost: bool,
    pub gps_unhealthy: bool,
    pub ekf_unhealthy: bool,
    pub terrain_unhealthy: bool,
    pub geofence_breached: bool,
    pub battery_voltage_v: f32,
    pub battery_remaining_pct: f32,
    pub battery_healthy: bool,
    pub landed: bool,
    pub armed: bool,
    pub position_healthy: bool,
}

/// 各类失控的动作策略。
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FailsafePolicy {
    pub rc_action: super::FailsafeAction,
    pub gcs_action: super::FailsafeAction,
    pub gps_action: super::FailsafeAction,
    pub ekf_action: super::FailsafeAction,
    pub terrain_action: super::FailsafeAction,
    pub geofence_action: super::FailsafeAction,
    pub battery_low_action: super::FailsafeAction,
    pub battery_critical_action: super::FailsafeAction,
}

impl Default for FailsafePolicy {
    fn default() -> Self {
        Self {
            rc_action: super::FailsafeAction::ReturnToLaunch,
            gcs_action: super::FailsafeAction::ReturnToLaunch,
            gps_action: super::FailsafeAction::LandImmediately,
            ekf_action: super::FailsafeAction::LandImmediately,
            terrain_action: super::FailsafeAction::LandImmediately,
            geofence_action: super::FailsafeAction::ReturnToLaunch,
            battery_low_action: super::FailsafeAction::ReturnToLaunch,
            battery_critical_action: super::FailsafeAction::LandImmediately,
        }
    }
}

/// 仲裁结果，附带来源和持续时间，便于 STATUSTEXT/DataFlash 记录。
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FailsafeDecision {
    pub action: super::FailsafeAction,
    pub source: FailsafeSource,
    pub active: bool,
    pub duration_ms: u32,
}

impl Default for FailsafeDecision {
    fn default() -> Self {
        Self {
            action: super::FailsafeAction::None,
            source: FailsafeSource::None,
            active: false,
            duration_ms: 0,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AdvancedFailsafeArbiter {
    pub policy: FailsafePolicy,
    pub low_voltage_v: f32,
    pub critical_voltage_v: f32,
    pub low_remaining_pct: f32,
    pub trigger_delay_s: f32,
    pub recover_delay_s: f32,
    active_source: FailsafeSource,
    active_action: super::FailsafeAction,
    active_time_s: f32,
    pending_source: FailsafeSource,
    pending_action: super::FailsafeAction,
    pending_time_s: f32,
    clear_time_s: f32,
}

impl Default for AdvancedFailsafeArbiter {
    fn default() -> Self {
        Self {
            policy: FailsafePolicy::default(),
            low_voltage_v: 21.6,
            critical_voltage_v: 20.4,
            low_remaining_pct: 15.0,
            trigger_delay_s: 0.5,
            recover_delay_s: 2.0,
            active_source: FailsafeSource::None,
            active_action: super::FailsafeAction::None,
            active_time_s: 0.0,
            pending_source: FailsafeSource::None,
            pending_action: super::FailsafeAction::None,
            pending_time_s: 0.0,
            clear_time_s: 0.0,
        }
    }
}

impl AdvancedFailsafeArbiter {
    pub fn apply_params(&mut self, params: &CoreParams) {
        self.low_voltage_v = params.batt_low_volt;
        self.critical_voltage_v = params.batt_crt_volt;
        self.policy.gcs_action =
            gcs_fs_action_from_param(params.fs_gcs_enable, self.policy.gcs_action);
        self.policy.ekf_action =
            ekf_fs_action_from_param(params.fs_ekf_action, self.policy.ekf_action);
        self.policy.battery_low_action =
            batt_fs_action_from_param(params.batt_fs_low_act, self.policy.battery_low_action);
        self.policy.battery_critical_action =
            batt_fs_action_from_param(params.batt_fs_crt_act, self.policy.battery_critical_action);
    }
    pub fn reset(&mut self) {
        self.active_source = FailsafeSource::None;
        self.active_action = super::FailsafeAction::None;
        self.active_time_s = 0.0;
        self.pending_source = FailsafeSource::None;
        self.pending_action = super::FailsafeAction::None;
        self.pending_time_s = 0.0;
        self.clear_time_s = 0.0;
    }

    pub fn evaluate(&mut self, dt_s: f32, input: FailsafeInputs) -> FailsafeDecision {
        let dt = clamp_f32(dt_s, 0.0, 1.0);
        let (source, action) = self.select(input);
        if source != FailsafeSource::None {
            self.clear_time_s = 0.0;
            if source == self.active_source && action == self.active_action {
                self.active_time_s += dt;
                self.pending_source = FailsafeSource::None;
                self.pending_action = super::FailsafeAction::None;
                self.pending_time_s = 0.0;
            } else {
                if source != self.pending_source || action != self.pending_action {
                    self.pending_source = source;
                    self.pending_action = action;
                    self.pending_time_s = 0.0;
                }
                self.pending_time_s += dt;
                if matches!(
                    source,
                    FailsafeSource::EmergencyStop
                        | FailsafeSource::Crash
                        | FailsafeSource::BatteryCritical
                ) || self.pending_time_s >= self.trigger_delay_s
                {
                    self.active_source = source;
                    self.active_action = action;
                    self.active_time_s = self.pending_time_s;
                    self.pending_source = FailsafeSource::None;
                    self.pending_action = super::FailsafeAction::None;
                    self.pending_time_s = 0.0;
                }
            }
        } else {
            self.pending_source = FailsafeSource::None;
            self.pending_action = super::FailsafeAction::None;
            self.pending_time_s = 0.0;
            if self.active_source != FailsafeSource::None {
                self.clear_time_s += dt;
                if self.clear_time_s >= self.recover_delay_s && !input.armed {
                    self.reset();
                }
            }
        }
        FailsafeDecision {
            action: self.active_action,
            source: self.active_source,
            active: self.active_source != FailsafeSource::None,
            duration_ms: (self.active_time_s * 1000.0).min(u32::MAX as f32) as u32,
        }
    }

    fn select(&self, input: FailsafeInputs) -> (FailsafeSource, super::FailsafeAction) {
        if input.emergency_stop {
            return (
                FailsafeSource::EmergencyStop,
                super::FailsafeAction::DisarmKill,
            );
        }
        if input.crash_detected {
            return (FailsafeSource::Crash, super::FailsafeAction::DisarmKill);
        }
        if input.battery_healthy
            && (input.battery_voltage_v <= self.critical_voltage_v
                || (input.battery_voltage_v <= self.low_voltage_v
                    && input.battery_remaining_pct <= 3.0))
            && self.policy.battery_critical_action != super::FailsafeAction::None
        {
            return (
                FailsafeSource::BatteryCritical,
                self.policy.battery_critical_action,
            );
        }
        if input.ekf_unhealthy && self.policy.ekf_action != super::FailsafeAction::None {
            return (FailsafeSource::Ekf, self.policy.ekf_action);
        }
        if input.terrain_unhealthy && self.policy.terrain_action != super::FailsafeAction::None {
            return (FailsafeSource::Terrain, self.policy.terrain_action);
        }
        if input.geofence_breached && self.policy.geofence_action != super::FailsafeAction::None {
            return (FailsafeSource::Geofence, self.policy.geofence_action);
        }
        if input.battery_healthy
            && (input.battery_voltage_v <= self.low_voltage_v
                || input.battery_remaining_pct <= self.low_remaining_pct)
            && self.policy.battery_low_action != super::FailsafeAction::None
        {
            return (FailsafeSource::BatteryLow, self.policy.battery_low_action);
        }
        if input.rc_lost && self.policy.rc_action != super::FailsafeAction::None {
            return (FailsafeSource::RcLink, self.policy.rc_action);
        }
        if input.gcs_lost && self.policy.gcs_action != super::FailsafeAction::None {
            return (FailsafeSource::GcsLink, self.policy.gcs_action);
        }
        if input.gps_unhealthy && !input.landed {
            let action = if input.position_healthy {
                self.policy.gps_action
            } else {
                super::FailsafeAction::LandImmediately
            };
            if action != super::FailsafeAction::None {
                return (FailsafeSource::Gps, action);
            }
        }
        (FailsafeSource::None, super::FailsafeAction::None)
    }
}

fn batt_fs_action_from_param(value: u8, fallback: super::FailsafeAction) -> super::FailsafeAction {
    match value {
        0 => super::FailsafeAction::None,
        1 | 4 => super::FailsafeAction::LandImmediately,
        2 | 3 => super::FailsafeAction::ReturnToLaunch,
        _ => fallback,
    }
}

fn ekf_fs_action_from_param(value: u8, fallback: super::FailsafeAction) -> super::FailsafeAction {
    match value {
        0 => super::FailsafeAction::None,
        1..=3 => super::FailsafeAction::LandImmediately,
        _ => fallback,
    }
}

fn gcs_fs_action_from_param(value: u8, fallback: super::FailsafeAction) -> super::FailsafeAction {
    match value {
        0 => super::FailsafeAction::None,
        1..=4 => super::FailsafeAction::ReturnToLaunch,
        5 => super::FailsafeAction::LandImmediately,
        _ => fallback,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn param_value_3_maps_safely_never_disarm_kill() {
        assert_eq!(
            batt_fs_action_from_param(3, super::super::FailsafeAction::DisarmKill),
            super::super::FailsafeAction::ReturnToLaunch
        );
        assert_eq!(
            ekf_fs_action_from_param(3, super::super::FailsafeAction::DisarmKill),
            super::super::FailsafeAction::LandImmediately
        );
        assert_eq!(
            gcs_fs_action_from_param(3, super::super::FailsafeAction::DisarmKill),
            super::super::FailsafeAction::ReturnToLaunch
        );
    }

    #[test]
    fn disabled_battery_failsafe_does_not_mask_rc_loss() {
        let mut arbiter = AdvancedFailsafeArbiter::default();
        arbiter.policy.battery_low_action = super::super::FailsafeAction::None;
        let input = FailsafeInputs {
            battery_healthy: true,
            battery_voltage_v: 21.5,
            battery_remaining_pct: 50.0,
            rc_lost: true,
            armed: true,
            ..Default::default()
        };
        let decision = arbiter.evaluate(0.5, input);
        assert_eq!(decision.source, FailsafeSource::RcLink);
        assert_eq!(
            decision.action,
            super::super::FailsafeAction::ReturnToLaunch
        );
    }

    #[test]
    fn full_battery_with_zero_pct_does_not_trigger_critical() {
        let mut arbiter = AdvancedFailsafeArbiter::default();
        let input = FailsafeInputs {
            battery_healthy: true,
            battery_voltage_v: 24.0,
            battery_remaining_pct: 0.0,
            armed: true,
            ..Default::default()
        };
        let decision = arbiter.evaluate(0.5, input);
        assert_ne!(decision.source, FailsafeSource::BatteryCritical);
    }

    #[test]
    fn debounces_link_loss_and_recovers_after_disarm() {
        let mut arbiter = AdvancedFailsafeArbiter::default();
        let input = FailsafeInputs {
            rc_lost: true,
            armed: true,
            ..FailsafeInputs::default()
        };
        assert!(!arbiter.evaluate(0.1, input).active);
        let d = arbiter.evaluate(0.5, input);
        assert_eq!(d.source, FailsafeSource::RcLink);
        assert_eq!(d.action, super::super::FailsafeAction::ReturnToLaunch);
        let _ = arbiter.evaluate(
            1.0,
            FailsafeInputs {
                armed: false,
                ..FailsafeInputs::default()
            },
        );
        let clear = arbiter.evaluate(
            1.0,
            FailsafeInputs {
                armed: false,
                ..FailsafeInputs::default()
            },
        );
        assert!(!clear.active, "clear={clear:?} arbiter={arbiter:?}");
    }

    #[test]
    fn emergency_and_critical_battery_bypass_delay() {
        let mut arbiter = AdvancedFailsafeArbiter::default();
        let e = arbiter.evaluate(
            0.001,
            FailsafeInputs {
                emergency_stop: true,
                ..FailsafeInputs::default()
            },
        );
        assert_eq!(e.action, super::super::FailsafeAction::DisarmKill);
        arbiter.reset();
        let b = arbiter.evaluate(
            0.001,
            FailsafeInputs {
                battery_healthy: true,
                battery_voltage_v: 18.0,
                ..FailsafeInputs::default()
            },
        );
        assert!(b.active);
    }

    #[test]
    fn high_rate_500hz_debounce_accumulates_without_resetting() {
        let mut arbiter = AdvancedFailsafeArbiter::default();
        let lost = FailsafeInputs {
            rc_lost: true,
            armed: true,
            ..FailsafeInputs::default()
        };
        let ok = FailsafeInputs {
            rc_lost: false,
            armed: true,
            ..FailsafeInputs::default()
        };
        // Brief 20 ms glitch (10 ticks @ 500 Hz) must NOT trigger failsafe.
        for _ in 0..10 {
            assert!(!arbiter.evaluate(0.002, lost).active);
        }
        assert!(!arbiter.evaluate(0.002, ok).active);
        // Sustained 500 ms loss (250+ ticks @ 500 Hz) MUST trigger RcLink failsafe.
        let mut decision = FailsafeDecision::default();
        for _ in 0..260 {
            decision = arbiter.evaluate(0.002, lost);
        }
        assert!(decision.active);
        assert_eq!(decision.source, FailsafeSource::RcLink);
        assert_eq!(
            decision.action,
            super::super::FailsafeAction::ReturnToLaunch
        );
    }
}
