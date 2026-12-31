//! STM32H743 硬件访问：DWT 周期计数、电机信号引脚与比特周期标定。

use embassy_stm32::pac;
use embassy_time::{Instant, Timer};

/// 480 MHz CPU 下的 19200 bps 默认周期数（运行时按 DWT 实测自动标定）。
pub(super) const BIT_CYCLES: u32 = 25_000;

/// Cortex-M7 CoreDebug / DWT 寄存器地址。
const DEMCR_ADDR: usize = 0xE000_EDFC;
const DWT_CTRL_ADDR: usize = 0xE000_1000;
const DWT_CYCCNT_ADDR: usize = 0xE000_1004;
const DWT_LAR_ADDR: usize = 0xE000_1FB0;
const DWT_LAR_UNLOCK_KEY: u32 = 0xC5AC_CE55;

/// 单个电调引脚保存的原始 GPIO 配置（用于在退出直连模式后无损恢复 `TIM5` AF2 输出）。
#[derive(Copy, Clone, Debug, Default)]
pub struct SavedPinConfig {
    moder: u32,
    otyper: u32,
    ospeedr: u32,
    pupdr: u32,
}

impl SavedPinConfig {
    pub const ZERO: Self = Self {
        moder: 0,
        otyper: 0,
        ospeedr: 0,
        pupdr: 0,
    };
}

#[derive(Copy, Clone, Debug)]
pub struct MotorPin {
    is_port_i: bool,
    pin: usize,
}

pub const MOTOR_PINS: [MotorPin; 4] = [
    MotorPin {
        is_port_i: false,
        pin: 10,
    }, // M1 = PH10
    MotorPin {
        is_port_i: false,
        pin: 11,
    }, // M2 = PH11
    MotorPin {
        is_port_i: false,
        pin: 12,
    }, // M3 = PH12
    MotorPin {
        is_port_i: true,
        pin: 0,
    }, // M4 = PI0
];

#[inline(always)]
pub fn enable_dwt_cyccnt() {
    unsafe {
        let demcr = DEMCR_ADDR as *mut u32;
        core::ptr::write_volatile(demcr, core::ptr::read_volatile(demcr) | (1 << 24));
        // Cortex-M7 需要先写 LAR 解锁 DWT，否则 CYCCNT 不会计数。
        core::ptr::write_volatile(DWT_LAR_ADDR as *mut u32, DWT_LAR_UNLOCK_KEY);
        let ctrl = DWT_CTRL_ADDR as *mut u32;
        core::ptr::write_volatile(ctrl, core::ptr::read_volatile(ctrl) | 1);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }
}

#[inline(always)]
pub(super) fn cyccnt() -> u32 {
    unsafe { core::ptr::read_volatile(DWT_CYCCNT_ADDR as *const u32) }
}

#[inline(always)]
pub(super) fn spin_until(start: u32, target_elapsed: u32) {
    while cyccnt().wrapping_sub(start) < target_elapsed {}
}

#[inline(always)]
fn gpio_port(pin: MotorPin) -> pac::gpio::Gpio {
    if pin.is_port_i {
        pac::GPIOI
    } else {
        pac::GPIOH
    }
}

pub fn save_all_pins() -> [SavedPinConfig; 4] {
    let mut saved = [SavedPinConfig {
        moder: 0,
        otyper: 0,
        ospeedr: 0,
        pupdr: 0,
    }; 4];
    for (idx, &mp) in MOTOR_PINS.iter().enumerate() {
        let g = gpio_port(mp);
        let shift2 = mp.pin * 2;
        saved[idx] = SavedPinConfig {
            moder: (g.moder().read().0 >> shift2) & 0x3,
            otyper: (g.otyper().read().0 >> mp.pin) & 0x1,
            ospeedr: (g.ospeedr().read().0 >> shift2) & 0x3,
            pupdr: (g.pupdr().read().0 >> shift2) & 0x3,
        };
    }
    saved
}

pub fn restore_all_pins(saved: &[SavedPinConfig; 4]) {
    for (idx, &mp) in MOTOR_PINS.iter().enumerate() {
        let g = gpio_port(mp);
        let shift2 = mp.pin * 2;
        let mask2 = !(0x3u32 << shift2);
        let mask1 = !(0x1u32 << mp.pin);
        let cfg = saved[idx];
        g.otyper()
            .modify(|w| w.0 = (w.0 & mask1) | ((cfg.otyper & 0x1) << mp.pin));
        g.ospeedr()
            .modify(|w| w.0 = (w.0 & mask2) | ((cfg.ospeedr & 0x3) << shift2));
        g.pupdr()
            .modify(|w| w.0 = (w.0 & mask2) | ((cfg.pupdr & 0x3) << shift2));
        g.moder()
            .modify(|w| w.0 = (w.0 & mask2) | ((cfg.moder & 0x3) << shift2));
    }
}

#[inline(always)]
pub(super) fn pin_set_level(mp: MotorPin, high: bool) {
    let g = gpio_port(mp);
    if high {
        g.bsrr().write(|w| w.set_bs(mp.pin, true));
    } else {
        g.bsrr().write(|w| w.set_br(mp.pin, true));
    }
}

#[inline(always)]
pub fn pin_mode_output(mp: MotorPin, initial_high: bool) {
    let g = gpio_port(mp);
    pin_set_level(mp, initial_high);
    g.otyper()
        .modify(|w| w.set_ot(mp.pin, pac::gpio::vals::Ot::PUSH_PULL));
    g.ospeedr()
        .modify(|w| w.set_ospeedr(mp.pin, pac::gpio::vals::Ospeedr::LOW_SPEED));
    g.pupdr()
        .modify(|w| w.set_pupdr(mp.pin, pac::gpio::vals::Pupdr::PULL_UP));
    g.moder()
        .modify(|w| w.set_moder(mp.pin, pac::gpio::vals::Moder::OUTPUT));
}

#[inline(always)]
pub(super) fn pin_mode_input_pullup(mp: MotorPin) {
    let g = gpio_port(mp);
    g.ospeedr()
        .modify(|w| w.set_ospeedr(mp.pin, pac::gpio::vals::Ospeedr::LOW_SPEED));
    g.pupdr()
        .modify(|w| w.set_pupdr(mp.pin, pac::gpio::vals::Pupdr::PULL_UP));
    g.moder()
        .modify(|w| w.set_moder(mp.pin, pac::gpio::vals::Moder::INPUT));
}

#[inline(always)]
pub(super) fn pin_mode_input_pull(mp: MotorPin, pull: pac::gpio::vals::Pupdr) {
    let g = gpio_port(mp);
    g.ospeedr()
        .modify(|w| w.set_ospeedr(mp.pin, pac::gpio::vals::Ospeedr::LOW_SPEED));
    g.pupdr().modify(|w| w.set_pupdr(mp.pin, pull));
    g.moder()
        .modify(|w| w.set_moder(mp.pin, pac::gpio::vals::Moder::INPUT));
}

#[inline(always)]
pub(super) fn pin_read(mp: MotorPin) -> bool {
    let g = gpio_port(mp);
    ((g.idr().read().0 >> mp.pin) & 1) != 0
}

/// 实测 DWT CYCCNT 主频并返回精确 19200 bps 比特周期数。
pub async fn calibrate_bit_cycles() -> (u32, u32) {
    enable_dwt_cyccnt();
    let t0_us = Instant::now().as_micros();
    let c0 = cyccnt();
    Timer::after_millis(10).await;
    let dc = cyccnt().wrapping_sub(c0);
    let dt_us = Instant::now().as_micros().saturating_sub(t0_us).max(1);
    let cpu_mhz = ((dc as u64) / dt_us) as u32;
    let bit_cycles = if (100..=600).contains(&cpu_mhz) {
        ((dc as u64) * 1_000_000 / (dt_us * 19_200)) as u32
    } else {
        BIT_CYCLES
    };
    (cpu_mhz, bit_cycles)
}
