//! 统一内部飞行模式枚举及其语义判断。

/// 统一内部飞行意图模式（通过映射表对齐各机型 ArduPilot `custom_mode` 编号）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FlightMode {
    Manual,
    Acro,
    Stabilize,
    AltHold,
    Loiter,
    Guided,
    Auto,
    Rtl,
    Land,
    Fbwa,
    Cruise,
    QStabilize,
    QHover,
    QLoiter,
    QRtl,
    /// Copter 高级模式
    Circle,
    Drift,
    Sport,
    AutoTune,
    PosHold,
    Brake,
    Throw,
    GuidedNoGps,
    SmartRtl,
    FlowHold,
    Follow,
    ZigZag,
    SystemId,
    Autorotate,
    Turtle,
}

impl FlightMode {
    /// 油门是否由飞手直接控制（与 `rp-runtime` 判断落地状态时的集合一致）
    pub const fn is_manual_throttle(self) -> bool {
        matches!(
            self,
            Self::Manual
                | Self::Acro
                | Self::Stabilize
                | Self::Sport
                | Self::Drift
                | Self::AutoTune
        )
    }

    /// 切入该模式是否要求位置估计健康（与 `rp-flight-core` 模式切换前提一致）
    pub const fn requires_position(self) -> bool {
        matches!(
            self,
            Self::Loiter
                | Self::Guided
                | Self::Auto
                | Self::Rtl
                | Self::Cruise
                | Self::QLoiter
                | Self::QRtl
                | Self::Circle
                | Self::PosHold
                | Self::SmartRtl
                | Self::Follow
                | Self::FlowHold
                | Self::ZigZag
                | Self::SystemId
                | Self::Brake
        )
    }

    /// 切入该模式是否要求姿态估计健康
    pub const fn requires_attitude(self) -> bool {
        !matches!(self, Self::Manual | Self::Acro)
    }
}
