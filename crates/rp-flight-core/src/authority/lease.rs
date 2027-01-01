//! 限时控制租约：超过 `expires_at_us` 自动失效。

use rp_bus::TimestampUs;

use super::AuthoritySource;

/// 机载计算机姿态 / 角速率设定值的默认租期
pub const ATTITUDE_RATE_LEASE_US: u64 = 500_000;
/// 脚本与 Guided 位置设定值的默认租期
pub const POSITION_LEASE_US: u64 = 2_000_000;
/// 单次租期上限，避免用超大 TTL 绕过过期机制
pub const MAX_LEASE_US: u64 = 5_000_000;
/// 飞手接管后的默认冷却时间
pub const PILOT_OVERRIDE_LOCKOUT_US: u64 = 3_000_000;
/// 默认摇杆接管死区（归一化行程）
pub const PILOT_STICK_DEADBAND: f32 = 0.15;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LeaseState {
    Active,
    /// 超时未续租
    Expired,
    /// 被更高优先级或模式切换收回
    Revoked,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ControlLease {
    pub source: AuthoritySource,
    pub granted_at_us: TimestampUs,
    /// 最后一个仍然有效的时刻
    pub expires_at_us: TimestampUs,
    pub timeout_us: u64,
    pub state: LeaseState,
}

impl ControlLease {
    pub const fn new(source: AuthoritySource, timeout_us: u64, now_us: TimestampUs) -> Self {
        Self {
            source,
            granted_at_us: now_us,
            expires_at_us: TimestampUs(now_us.0.saturating_add(timeout_us)),
            timeout_us,
            state: LeaseState::Active,
        }
    }

    /// 考虑超时后的状态
    pub fn state_at(&self, now_us: TimestampUs) -> LeaseState {
        if self.state == LeaseState::Active && now_us > self.expires_at_us {
            LeaseState::Expired
        } else {
            self.state
        }
    }

    pub fn is_active(&self, now_us: TimestampUs) -> bool {
        self.state_at(now_us) == LeaseState::Active
    }

    /// 续租；调用方需先确认租约仍有效
    pub(super) fn renew(&mut self, timeout_us: u64, now_us: TimestampUs) {
        self.timeout_us = timeout_us;
        self.expires_at_us = TimestampUs(now_us.0.saturating_add(timeout_us));
    }
}
