#![no_std]
#![forbid(unsafe_code)]

//! 自研 NXP i.MX RT 系列飞控 HAL 适配层。
//!
//! 首批覆盖双主力平台：
//! - `i.MX RT1062`（600MHz 单核 Cortex-M7，512KB FlexRAM + 512KB OCRAM）
//! - `i.MX RT1176`（1GHz Cortex-M7 + 400MHz Cortex-M4 异构双核，M7 独占硬实时环，M4 跑通信/日志/纯 Rust 脚本沙箱）

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ImxRtVariant {
    Rt1062SingleCore,
    Rt1176DualCore,
}

/// FlexRAM Bank 分配校验器（每个 Bank = 32KB，总计 16 Banks = 512KB）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FlexRamPlan {
    pub itcm_kb: u32,
    pub dtcm_kb: u32,
    pub ocram_flex_kb: u32,
}

impl FlexRamPlan {
    pub const fn validate_512kb(&self) -> bool {
        self.itcm_kb.is_multiple_of(32)
            && self.dtcm_kb.is_multiple_of(32)
            && self.ocram_flex_kb.is_multiple_of(32)
            && (self.itcm_kb + self.dtcm_kb + self.ocram_flex_kb) == 512
    }
}

pub const RT1062_DEFAULT_FLEXRAM: FlexRamPlan = FlexRamPlan {
    itcm_kb: 192,
    dtcm_kb: 256,
    ocram_flex_kb: 64,
};

pub const RT1176_M7_DEFAULT_FLEXRAM: FlexRamPlan = FlexRamPlan {
    itcm_kb: 256,
    dtcm_kb: 256,
    ocram_flex_kb: 0, // RT1176 另有独立 1.5MB+ OCRAM 专供 DMA/双核 IPC 与脚本沙箱
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_flexram_plans_sum_to_512kb() {
        assert!(RT1062_DEFAULT_FLEXRAM.validate_512kb());
        assert!(RT1176_M7_DEFAULT_FLEXRAM.validate_512kb());
    }
}
