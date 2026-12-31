#![no_std]
#![cfg_attr(not(feature = "stm32h743"), forbid(unsafe_code))]

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Stm32H7MemoryLayout { pub itcm_kb:u32, pub dtcm_kb:u32, pub axi_sram_kb:u32, pub dma_nocache_kb:u32, pub script_arena_kb:u32 }
pub const PIXHAWK6X_H753_LAYOUT: Stm32H7MemoryLayout = Stm32H7MemoryLayout {itcm_kb:64,dtcm_kb:128,axi_sram_kb:512,dma_nocache_kb:64,script_arena_kb:256};
pub const CUAV_X7PLUS_H743_LAYOUT: Stm32H7MemoryLayout = Stm32H7MemoryLayout {itcm_kb:64,dtcm_kb:128,axi_sram_kb:512,dma_nocache_kb:64,script_arena_kb:256};
pub mod fram; pub mod dshot_dma; pub mod pwm; pub mod sdlog; pub mod am32_onewire; pub mod power_adc; pub mod safety_buzzer;
#[cfg(feature="stm32h743")] pub mod boot;
#[cfg(feature="stm32h743")] pub mod rcin_tim3_dma;
