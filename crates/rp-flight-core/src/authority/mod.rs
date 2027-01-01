//! 统一控制权仲裁：严格优先级、限时租约、飞手接管抢占与审计环。
//!
//! 优先级固定为 急停 > 安全开关 > Failsafe > 飞手 RC > GCS > 机载计算机 > 脚本。
//!
//! 集成约定：
//! - 每个控制周期调用 `poll_tick`；应用外部设定值前确认 `lease_holder` 仍是来源本身。
//!   租约失效后仲裁器不会清除调用方缓存的设定值。
//! - 飞手模式请求按开关位置变化触发，重复提交同一位置不产生任何动作。
//! - 选择 Guided / GuidedNoGps / Auto 表示把控制权下放给低优先级来源；
//!   高优先级来源选定的其他模式，机载计算机与脚本不能改写。
//! - 尚未设置过模式时不发放租约。

mod arbiter;
mod audit;
mod lease;

#[cfg(test)]
mod tests;

pub use arbiter::ControlAuthorityArbiter;
pub use audit::{AuditRing, AuthorityEvent, AUDIT_CAPACITY};
pub use lease::{
    ControlLease, LeaseState, ATTITUDE_RATE_LEASE_US, MAX_LEASE_US, PILOT_OVERRIDE_LOCKOUT_US,
    PILOT_STICK_DEADBAND, POSITION_LEASE_US,
};

use rp_bus::TimestampUs;
use rp_vehicles::FlightMode;

/// 控制来源。数值越小优先级越高；比较优先级请用 [`AuthoritySource::outranks`]。
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AuthoritySource {
    /// 硬件 / 遥控急停
    EmergencyStop = 1,
    /// 物理安全开关
    HardwareSafety = 2,
    /// 电池 / RC / EKF / 围栏仲裁器
    Failsafe = 3,
    /// 飞手模式开关与摇杆
    PilotRc = 4,
    /// MAVLink 地面站指令
    GcsCommand = 5,
    /// ROS 2 / MAVLink 外部设定值
    CompanionOffboard = 6,
    /// 机载沙箱脚本
    WasmScript = 7,
}

impl AuthoritySource {
    pub const fn outranks(self, other: Self) -> bool {
        (self as u8) < (other as u8)
    }

    /// 该来源的设定值是否必须持有限时租约
    pub const fn requires_lease(self) -> bool {
        matches!(self, Self::CompanionOffboard | Self::WasmScript)
    }
}

/// 请求被拒的原因
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DenyReason {
    EmergencyStopActive,
    SafetySwitchEngaged,
    FailsafeActive,
    PilotSticksActive,
    /// 飞手当前模式不接受下级控制
    PilotModeHeld,
    /// 飞手接管后的冷却期，或尚未重新切入 Guided / Auto
    PilotLockout,
    /// 更高优先级来源选定的模式不接受下级控制
    ModeHeld,
    /// 当前模式不接受外部设定值
    ModeRejectsSetpoints,
    HigherPriorityLease,
    /// 该来源不使用租约
    NotLeasable,
    /// 手动油门模式只能由人类来源选择
    ManualModeRequiresHuman,
    /// 飞手开关位置未变化
    SwitchUnchanged,
}

/// 仲裁结果
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ArbitrationDecision {
    Granted,
    Denied(DenyReason),
}

impl ArbitrationDecision {
    pub const fn is_granted(self) -> bool {
        matches!(self, Self::Granted)
    }
}

/// 模式是否接受机载计算机 / 脚本的设定值
pub const fn accepts_external_setpoints(mode: FlightMode) -> bool {
    matches!(
        mode,
        FlightMode::Guided | FlightMode::GuidedNoGps | FlightMode::Auto
    )
}

#[derive(Copy, Clone, Debug)]
pub struct AuthorityConfig {
    pub stick_deadband: f32,
    pub pilot_override_lockout_us: u64,
    pub offboard_lease_us: u64,
    pub script_lease_us: u64,
    pub max_lease_us: u64,
}

impl Default for AuthorityConfig {
    fn default() -> Self {
        Self {
            stick_deadband: PILOT_STICK_DEADBAND,
            pilot_override_lockout_us: PILOT_OVERRIDE_LOCKOUT_US,
            offboard_lease_us: ATTITUDE_RATE_LEASE_US,
            script_lease_us: POSITION_LEASE_US,
            max_lease_us: MAX_LEASE_US,
        }
    }
}

/// `poll_tick` 返回的控制权快照
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AuthoritySnapshot {
    pub at: TimestampUs,
    /// 当前掌权来源；尚无任何来源时为 `None`
    pub active_source: Option<AuthoritySource>,
    pub mode: Option<FlightMode>,
    /// 最近一份租约（含已过期 / 已收回的状态）
    pub lease: Option<ControlLease>,
    pub automation_locked_out: bool,
}
