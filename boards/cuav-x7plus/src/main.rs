#![no_std]
#![no_main]
// Renode 入口只启动仿真模型支持的一部分任务，其余代码在该 feature 下闲置。
#![cfg_attr(feature = "renode-sim", allow(dead_code))]

//! RustPilot CUAV X7+ (STM32H743 Rev V @ 480 MHz) 真机固件 v0.7 (ArduPilot Full Parity)
//!
//! 100% 纯 Rust、零 C 代码、零动态堆分配（`heap = 0 B`），保留原厂 128 KB Bootloader：
//! - **P1 (`TIM7`) 4 kHz 硬实时姿态/角速率环 + P2 (`TIM6_DAC`) 500 Hz 稀疏对称 15 态 Joseph ESKF**
//! - **v0.7 ArduPilot 协议全对齐**：
//!   * 108 项 ArduPilot 标准参数（含 24-bit `DEVID`/`HWID`、`BRD_TYPE=1010`、`STAT_BOOTCNT`）与 32 KiB FRAM 掉电持久化
//!   * 28 种 ArduPilot MAVLink v2 遥测/握手消息 + MAVLink v1 (`0xFE`) 入站兼容 + `DO_SEND_BANNER (42428)`
//!   * 全量 ArduPilot `STATUSTEXT` 开机硬件摘要、EKF 对齐提示、RC 锁定/失控提示与 `PreArm:` 精确门禁提示
//!   * `ADC1` 五路电源监测、安全开关/蜂鸣器、六面加计/陀螺/3D 罗盘标定、`DO_MOTOR_TEST`、DShot600 DMA
//!   * `SDMMC1` 纯 Rust FAT32 黑匣子 + 可写 MAVFTP `/APM/SCRIPTS/MAIN.WASM` 热重载 + `PB4` DMA SBUS + `USART2` TELEM1
//!
//! 模块划分：[`bringup`] 上电流程，[`rt_loop`] 实时控制与估计，[`periph`] 外设任务，
//! [`mavlink_tasks`] 地面站链路与后台任务，[`board_state`] 共享状态，[`gcs_host`] GCS 适配。

mod board_generated;
// 部分协议常量与计数器由协议完整性要求保留，目前没有读取方。
#[allow(dead_code)]
mod board_state;
#[cfg(not(feature = "renode-sim"))]
mod bringup;
#[cfg(not(feature = "renode-sim"))]
mod esc_4way_task;
mod gcs_host;
mod mavlink_tasks;
mod periph;
#[cfg(feature = "renode-sim")]
mod renode_main;
mod rt_loop;

// bringup 的时钟树仍写死 16 MHz：board.toml 改 HSE 时在此编译失败，提醒同步修改。
const _: () = assert!(board_generated::HSE_HZ == 16_000_000);
const _: () = assert!(board_generated::BOARD_ID == rp_params::devid::AP_HW_CUAV_X7_PRO);

// ============================================================================
// HAL 驱动别名与薄任务包装
// ============================================================================

#[cfg(not(feature = "renode-sim"))]
mod am32_esc {
    pub use rp_hal_stm32::am32_onewire::*;
}
mod dshot_dma {
    pub use rp_hal_stm32::dshot_dma::*;
    pub type X7DShotOutputs<'d> = Stm32DShotTim5<'d>;
}
mod fram {
    pub use rp_hal_stm32::fram::*;
}
mod power_adc {
    pub use rp_hal_stm32::power_adc::*;
    pub type X7PowerAdc<'d> = Stm32PowerAdc<'d>;

    #[embassy_executor::task]
    pub async fn power_adc_task(power_adc: Stm32PowerAdc<'static>) -> ! {
        rp_hal_stm32::power_adc::run_power_adc_loop(power_adc).await
    }
}
mod pwm {
    pub use rp_hal_stm32::pwm::*;
    pub type X7PwmOutputs<'d> = Stm32PwmOutputs<'d>;
    pub type X7AuxPwm<'d> = Stm32AuxPwm<'d>;
}
mod safety_buzzer {
    pub use rp_hal_stm32::safety_buzzer::*;

    #[embassy_executor::task]
    pub async fn safety_switch_task(
        btn: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE10>,
        led: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE12>,
    ) -> ! {
        rp_hal_stm32::safety_buzzer::run_safety_switch_loop(btn, led).await
    }

    #[embassy_executor::task]
    pub async fn buzzer_tone_task(
        tim15: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM15>,
        pe5: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE5>,
    ) -> ! {
        rp_hal_stm32::safety_buzzer::run_buzzer_tone_loop(tim15, pe5).await
    }
}
mod sdlog {
    pub use rp_hal_stm32::sdlog::*;
}

// ============================================================================
// 中断向量、复位与故障处理
// ============================================================================

use core::panic::PanicInfo;

use embassy_executor::Spawner;
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::{self, Uart};
use embassy_stm32::{bind_interrupts, can, dma, peripherals, sdmmc, usb};

bind_interrupts!(pub(crate) struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
    SDMMC1 => sdmmc::InterruptHandler<peripherals::SDMMC1>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    BDMA_CHANNEL0 => dma::InterruptHandler<peripherals::BDMA_CH0>;
    BDMA_CHANNEL1 => dma::InterruptHandler<peripherals::BDMA_CH1>;
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    USART1 => usart::BufferedInterruptHandler<peripherals::USART1>;
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
    UART8 => usart::BufferedInterruptHandler<peripherals::UART8>;
});

core::arch::global_asm!(
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    "  cpsid i",
    "  movs r0, #0",
    "  msr basepri, r0",
    "  msr control, r0",
    "  isb",
    "  bx lr",
);

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    // Safety: 中断已关闭且即将复位，直接改写输出寄存器不会与任何任务竞争。
    #[cfg(not(feature = "renode-sim"))]
    unsafe {
        rp_hal_stm32::pwm::emergency_kill_all_outputs();
    }
    cortex_m::peripheral::SCB::sys_reset();
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    cortex_m::interrupt::disable();
    #[cfg(not(feature = "renode-sim"))]
    rp_hal_stm32::pwm::emergency_kill_all_outputs();
    cortex_m::peripheral::SCB::sys_reset();
}

/// 调试串口阻塞打印，仅用于启动阶段。
pub(crate) fn uart_print(uart: &mut Uart<'_, Blocking>, s: &str) {
    let _ = uart.blocking_write(s.as_bytes());
}

// ============================================================================
// 主入口（真机 CUAV X7+ 480 MHz 与 Renode STM32H743 联合仿真 64 MHz HSI）
// ============================================================================

#[cfg(feature = "renode-sim")]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    renode_main::run(spawner).await;
}

#[cfg(not(feature = "renode-sim"))]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    rt_loop::reset_runtime_slots();
    // Safety: `VTOR_ADDR` 与链接脚本的 FLASH 起点同由 board.toml 生成，出厂 Bootloader 占用其前 128 KB。
    unsafe { rp_hal_stm32::boot::bootloader_handoff_reset_and_vtor(board_generated::VTOR_ADDR) };
    let p = embassy_stm32::init(bringup::clock_config());
    bringup::start(spawner, p).await;
}
