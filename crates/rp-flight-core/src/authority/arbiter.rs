//! 仲裁器状态机。

use rp_bus::{RcInput, TimestampUs};
use rp_vehicles::FlightMode;

use super::{
    accepts_external_setpoints, ArbitrationDecision, AuditRing, AuthorityConfig, AuthorityEvent,
    AuthoritySnapshot, AuthoritySource, ControlLease, DenyReason, LeaseState,
};

#[derive(Clone, Debug, Default)]
pub struct ControlAuthorityArbiter {
    config: AuthorityConfig,
    mode: Option<FlightMode>,
    mode_owner: Option<AuthoritySource>,
    /// 飞手开关的物理位置（即使请求被拒也记录）
    pilot_mode: Option<FlightMode>,
    lease: Option<ControlLease>,
    lockout_until: TimestampUs,
    reentry_required: bool,
    estop: bool,
    safety: bool,
    failsafe: bool,
    sticks: bool,
    audit: AuditRing,
}

impl ControlAuthorityArbiter {
    pub fn new(config: AuthorityConfig) -> Self {
        Self {
            config,
            ..Self::default()
        }
    }

    pub const fn audit(&self) -> &AuditRing {
        &self.audit
    }

    /// roll / pitch / yaw 是否超出接管死区。RC 失控时摇杆值无效。
    pub fn pilot_sticks_active(&self, rc: &RcInput) -> bool {
        !rc.failsafe
            && [rc.roll, rc.pitch, rc.yaw]
                .iter()
                .any(|v| !v.is_finite() || v.abs() > self.config.stick_deadband)
    }

    /// 此刻仍持有有效租约的来源
    pub fn lease_holder(&self, now_us: TimestampUs) -> Option<AuthoritySource> {
        self.lease.filter(|l| l.is_active(now_us)).map(|l| l.source)
    }

    pub fn submit_mode_request(
        &mut self,
        source: AuthoritySource,
        mode: FlightMode,
        now_us: TimestampUs,
    ) -> ArbitrationDecision {
        self.expire_lease(now_us);
        if source == AuthoritySource::PilotRc {
            if self.pilot_mode == Some(mode) {
                return if self.mode == Some(mode) {
                    ArbitrationDecision::Granted
                } else {
                    self.deny(source, DenyReason::SwitchUnchanged, now_us)
                };
            }
            // 拨动开关本身就是接管，与模式切换是否获准无关
            self.pilot_mode = Some(mode);
            self.revoke_lease(AuthoritySource::PilotRc, now_us);
            self.start_lockout(now_us);
            self.reentry_required = !accepts_external_setpoints(mode);
        }
        if let Some(reason) = self.mode_block(source, mode, now_us) {
            return self.deny(source, reason, now_us);
        }

        let changed = self.mode != Some(mode);
        let holder = self.lease_holder(now_us);
        if !accepts_external_setpoints(mode) || (changed && holder != Some(source)) {
            self.revoke_lease(source, now_us);
        }
        if changed || self.mode_owner != Some(source) {
            self.audit.push(AuthorityEvent::ModeGranted {
                source,
                mode,
                at: now_us,
            });
        }
        self.mode = Some(mode);
        self.mode_owner = Some(source);
        ArbitrationDecision::Granted
    }

    /// 申请或续租外部设定值控制权。`ttl_us == 0` 使用来源默认租期。
    pub fn submit_offboard_command(
        &mut self,
        source: AuthoritySource,
        ttl_us: u64,
        now_us: TimestampUs,
    ) -> ArbitrationDecision {
        self.expire_lease(now_us);
        if let Some(reason) = self.lease_block(source, now_us) {
            return self.deny(source, reason, now_us);
        }
        let default_ttl = if source == AuthoritySource::WasmScript {
            self.config.script_lease_us
        } else {
            self.config.offboard_lease_us
        };
        let ttl = if ttl_us == 0 { default_ttl } else { ttl_us };
        let ttl = ttl.min(self.config.max_lease_us);

        match &mut self.lease {
            Some(l) if l.source == source && l.is_active(now_us) => l.renew(ttl, now_us),
            _ => {
                self.revoke_lease(source, now_us);
                let lease = ControlLease::new(source, ttl, now_us);
                self.audit.push(AuthorityEvent::LeaseGranted {
                    source,
                    at: now_us,
                    expires_at: lease.expires_at_us,
                });
                self.lease = Some(lease);
            }
        }
        ArbitrationDecision::Granted
    }

    /// 每个控制周期调用：更新安全输入、处理过期与抢占。
    pub fn poll_tick(
        &mut self,
        now_us: TimestampUs,
        pilot_stick_active: bool,
        failsafe_active: bool,
        safety_engaged: bool,
        estop: bool,
    ) -> AuthoritySnapshot {
        self.expire_lease(now_us);
        self.sticks = pilot_stick_active;
        self.failsafe = failsafe_active;
        self.safety = safety_engaged;
        self.estop = estop;

        if pilot_stick_active {
            self.start_lockout(now_us);
            self.reentry_required = true;
        }
        let preemptor = self
            .safety_source()
            .or(pilot_stick_active.then_some(AuthoritySource::PilotRc));
        if let Some(by) = preemptor {
            self.revoke_lease(by, now_us);
        }

        let locked_out = self.locked_out(now_us);
        // 需要租约的来源只有持有有效租约时才算掌权
        let owner = self.mode_owner.filter(|o| !o.requires_lease());
        AuthoritySnapshot {
            at: now_us,
            active_source: preemptor.or(self.lease_holder(now_us)).or(owner),
            mode: self.mode,
            lease: self.lease,
            automation_locked_out: locked_out,
        }
    }

    /// 当前生效的最高级安全条件
    fn safety_source(&self) -> Option<AuthoritySource> {
        if self.estop {
            Some(AuthoritySource::EmergencyStop)
        } else if self.safety {
            Some(AuthoritySource::HardwareSafety)
        } else if self.failsafe {
            Some(AuthoritySource::Failsafe)
        } else {
            None
        }
    }

    fn safety_block(&self, source: AuthoritySource) -> Option<DenyReason> {
        let active = self.safety_source().filter(|a| a.outranks(source))?;
        Some(match active {
            AuthoritySource::EmergencyStop => DenyReason::EmergencyStopActive,
            AuthoritySource::HardwareSafety => DenyReason::SafetySwitchEngaged,
            _ => DenyReason::FailsafeActive,
        })
    }

    /// 飞手侧对低优先级来源的限制
    fn pilot_block(&self, source: AuthoritySource, now_us: TimestampUs) -> Option<DenyReason> {
        if !AuthoritySource::PilotRc.outranks(source) {
            None
        } else if self.sticks {
            Some(DenyReason::PilotSticksActive)
        } else if self
            .pilot_mode
            .is_some_and(|m| !accepts_external_setpoints(m))
        {
            Some(DenyReason::PilotModeHeld)
        } else if source.requires_lease() && self.locked_out(now_us) {
            Some(DenyReason::PilotLockout)
        } else {
            None
        }
    }

    fn mode_block(
        &self,
        source: AuthoritySource,
        mode: FlightMode,
        now_us: TimestampUs,
    ) -> Option<DenyReason> {
        let outranked = self
            .lease_holder(now_us)
            .is_some_and(|h| source.requires_lease() && h.outranks(source));
        let held = source.requires_lease()
            && self.mode_owner.is_some_and(|o| o.outranks(source))
            && !self.mode.is_some_and(accepts_external_setpoints);
        self.safety_block(source)
            .or_else(|| self.pilot_block(source, now_us))
            .or(held.then_some(DenyReason::ModeHeld))
            .or(outranked.then_some(DenyReason::HigherPriorityLease))
            .or((source.requires_lease() && mode.is_manual_throttle())
                .then_some(DenyReason::ManualModeRequiresHuman))
    }

    fn lease_block(&self, source: AuthoritySource, now_us: TimestampUs) -> Option<DenyReason> {
        if !source.requires_lease() {
            return Some(DenyReason::NotLeasable);
        }
        let rejects = !self.mode.is_some_and(accepts_external_setpoints);
        let outranked = self
            .lease_holder(now_us)
            .is_some_and(|h| h.outranks(source));
        self.safety_block(source)
            .or_else(|| self.pilot_block(source, now_us))
            .or(rejects.then_some(DenyReason::ModeRejectsSetpoints))
            .or(outranked.then_some(DenyReason::HigherPriorityLease))
    }

    fn deny(
        &mut self,
        source: AuthoritySource,
        reason: DenyReason,
        now_us: TimestampUs,
    ) -> ArbitrationDecision {
        self.audit.push_denial(source, reason, now_us);
        ArbitrationDecision::Denied(reason)
    }

    fn locked_out(&self, now_us: TimestampUs) -> bool {
        self.reentry_required || now_us < self.lockout_until
    }

    fn start_lockout(&mut self, now_us: TimestampUs) {
        let until = now_us
            .0
            .saturating_add(self.config.pilot_override_lockout_us);
        self.lockout_until = TimestampUs(until);
    }

    fn expire_lease(&mut self, now_us: TimestampUs) {
        if let Some(l) = &mut self.lease {
            if l.state == LeaseState::Active && l.state_at(now_us) == LeaseState::Expired {
                l.state = LeaseState::Expired;
                self.audit.push(AuthorityEvent::LeaseExpired {
                    source: l.source,
                    at: now_us,
                });
            }
        }
    }

    fn revoke_lease(&mut self, by: AuthoritySource, now_us: TimestampUs) {
        if let Some(l) = &mut self.lease {
            if l.is_active(now_us) {
                l.state = LeaseState::Revoked;
                self.audit.push(AuthorityEvent::Preempted {
                    source: l.source,
                    by,
                    at: now_us,
                });
            }
        }
    }
}
