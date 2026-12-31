//! 双速率调度常量、NVIC 抢占优先级与 P1/P2 两级 `InterruptExecutor`。

use embassy_executor::{InterruptExecutor, SendSpawner};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};

// ============================================================================
// 双速率实时调度常量与 NVIC 中断优先级表
// ============================================================================

/// P1 硬实时内环频率：真机 4 kHz（250 μs），Renode STM32H743 联合仿真 200 Hz（5000 μs）
#[cfg(not(feature = "renode-sim"))]
pub const P1_PERIOD_US: u64 = 250;
#[cfg(not(feature = "renode-sim"))]
pub const P1_FREQ_HZ: f32 = 4_000.0;
#[cfg(not(feature = "renode-sim"))]
pub const P1_DT_S: f32 = 0.000_25;

/// P1 → P2 抽取比：真机 `4000 Hz / 8 = 500 Hz`（2000 μs）
#[cfg(not(feature = "renode-sim"))]
pub const P2_DECIM_DIV: u8 = 8;
#[cfg(not(feature = "renode-sim"))]
pub const P2_DT_S: f32 = 0.002;
#[cfg(not(feature = "renode-sim"))]
pub const P2_FREQ_HZ: u32 = 500;

#[cfg(feature = "renode-sim")]
pub const P1_PERIOD_US: u64 = 5_000;
#[cfg(feature = "renode-sim")]
pub const P1_FREQ_HZ: f32 = 200.0;
#[cfg(feature = "renode-sim")]
pub const P1_DT_S: f32 = 0.005;

#[cfg(feature = "renode-sim")]
pub const P2_DECIM_DIV: u8 = 2;
#[cfg(feature = "renode-sim")]
pub const P2_DT_S: f32 = 0.010;
#[cfg(feature = "renode-sim")]
pub const P2_FREQ_HZ: u32 = 100;

pub const PRIO_TIME_AND_DMA: Priority = Priority::P0;
pub const PRIO_P1_FAST_LOOP: Priority = Priority::P1;
pub const PRIO_P2_ESKF_LOOP: Priority = Priority::P2;
pub const PRIO_USB_OTG: Priority = Priority::P6;
pub const PRIO_PERIPH_ASYNC: Priority = Priority::P8;

// ============================================================================
// 双级硬抢占 InterruptExecutor：P1 (`TIM7`) 抢占 P2 (`TIM6_DAC`)
// ============================================================================

pub static P1_FAST_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
pub static P2_ESKF_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
#[allow(non_snake_case)]
fn TIM7() {
    // Safety: 仅在 TIM7 中断向量中调用，且 `start_rt_executors()` 已配置好 NVIC 优先级。
    unsafe {
        P1_FAST_EXECUTOR.on_interrupt();
    }
}

#[interrupt]
#[allow(non_snake_case)]
fn TIM6_DAC() {
    // Safety: 仅在 TIM6_DAC 中断向量中调用，且 `start_rt_executors()` 已配置好 NVIC 优先级。
    unsafe {
        P2_ESKF_EXECUTOR.on_interrupt();
    }
}

pub fn configure_irq_priorities() {
    // P0: 时间基准 + 全部硬实时 SPI/DShot DMA 完成短中断
    interrupt::TIM2.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM0.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM1.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM2.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM3.set_priority(PRIO_TIME_AND_DMA);
    interrupt::DMA1_STREAM4.set_priority(PRIO_TIME_AND_DMA);
    interrupt::BDMA_CHANNEL0.set_priority(PRIO_TIME_AND_DMA);
    interrupt::BDMA_CHANNEL1.set_priority(PRIO_TIME_AND_DMA);

    // P1 > P2: 4 kHz 内环随时硬件抢占 500 Hz ESKF 环
    interrupt::TIM7.set_priority(PRIO_P1_FAST_LOOP);
    interrupt::TIM6_DAC.set_priority(PRIO_P2_ESKF_LOOP);

    // P6 / P8: USB 与低速异步外设
    interrupt::OTG_FS.set_priority(PRIO_USB_OTG);
    interrupt::SDMMC1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::FDCAN1_IT0.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::FDCAN1_IT1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::USART1.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::USART2.set_priority(PRIO_PERIPH_ASYNC);
    interrupt::UART8.set_priority(PRIO_PERIPH_ASYNC);
}

pub fn start_rt_executors() -> (SendSpawner, SendSpawner) {
    configure_irq_priorities();
    let p1 = P1_FAST_EXECUTOR.start(interrupt::TIM7);
    let p2 = P2_ESKF_EXECUTOR.start(interrupt::TIM6_DAC);
    (p1, p2)
}
