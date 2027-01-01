//! 时钟树：HSE 与内核频率取自 board.toml。

use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale,
};
use embassy_stm32::time::Hertz;

use crate::board_generated::{HSE_HZ, M7_CORE_HZ};

// PLL 分频系数只对这组 HSE / 内核频率成立。
const _: () = assert!(HSE_HZ / 2 * 120 / 2 == M7_CORE_HZ);

/// SYSCLK 480 MHz，AHB 240 MHz，APB 120 MHz。
pub(crate) fn config() -> embassy_stm32::Config {
    let mut config = embassy_stm32::Config::default();
    let rcc = &mut config.rcc;
    rcc.voltage_scale = VoltageScale::Scale0;
    rcc.hse = Some(Hse {
        freq: Hertz(HSE_HZ),
        mode: HseMode::Oscillator,
    });
    rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV2,
        mul: PllMul::MUL120,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV20),
        divr: Some(PllDiv::DIV2),
        fracn: None,
    });
    rcc.sys = Sysclk::PLL1_P;
    rcc.ahb_pre = AHBPrescaler::DIV2;
    let apb = APBPrescaler::DIV2;
    (rcc.apb1_pre, rcc.apb2_pre, rcc.apb3_pre, rcc.apb4_pre) = (apb, apb, apb, apb);
    config
}
