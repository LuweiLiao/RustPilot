#![no_std]
#![forbid(unsafe_code)]

//! STM32 系列飞控 HAL 适配层（首批目标：STM32H743 / STM32H753，后续扩展 F7/H5/H745）。
//! Phase 2 将在此 crate 中接入 `embassy-stm32` 并实现全部 `rp-pal` 硬件契约与双向 DShot。

/// STM32H743 / H753 标准飞控内存分区基线
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Stm32H7MemoryLayout {
    pub itcm_kb: u32,
    pub dtcm_kb: u32,
    pub axi_sram_kb: u32,
    pub dma_nocache_kb: u32,
    pub script_arena_kb: u32,
}

pub const PIXHAWK6X_H753_LAYOUT: Stm32H7MemoryLayout = Stm32H7MemoryLayout {
    itcm_kb: 64,
    dtcm_kb: 128,
    axi_sram_kb: 512,
    dma_nocache_kb: 64, // MPU Non-Cacheable (2^N 对齐)
    script_arena_kb: 256,
};
