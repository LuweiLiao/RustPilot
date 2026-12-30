#![no_std]
#![forbid(unsafe_code)]

//! GD32 系列飞控自主可控 HAL 适配层（首批锁定 `GD32H757`）。
//!
//! 策略（RFC-0001 §4.1）：
//! 不盲目套用 STM32 HAL，基于兆易创新官方 `GD32H7xx` SVD 生成 PAC，
//! 在 Phase 2 自主实现飞控必需的 9 大核心外设驱动：
//! RCU / GPIO / DMA-DMAMUX / SPI / USART / I2C / TIMER(PWM+DShot) / CANFD / SDIO。

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Gd32H757MemoryLayout {
    pub itcm_kb: u32,
    pub dtcm_kb: u32,
    pub axi_sram_kb: u32,
    pub dma_nocache_kb: u32,
    pub script_arena_kb: u32,
}

/// GD32H757 推荐飞控内存分区（总 SRAM 1024KB：可配 ITCM/DTCM + AXI SRAM）
pub const GD32H757_DEFAULT_LAYOUT: Gd32H757MemoryLayout = Gd32H757MemoryLayout {
    itcm_kb: 128,
    dtcm_kb: 256,
    axi_sram_kb: 640,
    dma_nocache_kb: 64,
    script_arena_kb: 256,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gd32h757_sram_budget_fits_1mb() {
        let total = GD32H757_DEFAULT_LAYOUT.itcm_kb
            + GD32H757_DEFAULT_LAYOUT.dtcm_kb
            + GD32H757_DEFAULT_LAYOUT.axi_sram_kb;
        assert_eq!(total, 1024);
    }
}
