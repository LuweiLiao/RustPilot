//! 各芯片初始化序列共用的寄存器配置项 [`RegInit`]。

/// 单条寄存器初始化配置项（供 HAL/BSP 按序下发并等待芯片稳定延时）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RegInit {
    pub reg: u8,
    pub val: u8,
    pub delay_ms: u16,
}

impl RegInit {
    pub const fn new(reg: u8, val: u8, delay_ms: u16) -> Self {
        Self { reg, val, delay_ms }
    }
}
