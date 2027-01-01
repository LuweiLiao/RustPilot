#![cfg_attr(not(feature = "stm32h743"), allow(dead_code))]
#[cfg(feature = "stm32h743")]
use embassy_stm32::{
    gpio::Output,
    mode::Mode,
    spi::{mode::Master, Spi},
};
/// MS5611 SPI 命令字：复位（数据手册 “Reset sequence”）
#[cfg(feature = "stm32h743")]
const MS5611_CMD_RESET: u8 = 0x1E;
/// MS5611 SPI 命令字：PROM 读取基址，第 `i` 个字为 `基址 + 2 * i`
#[cfg(feature = "stm32h743")]
const MS5611_CMD_PROM_BASE: u8 = 0xA0;

#[cfg(feature = "stm32h743")]
/// Reset inherited interrupts/clocks and install the application vector table.
/// # Safety
/// `vtor_addr` must be aligned and point to a valid vector table.
pub unsafe fn bootloader_handoff_reset_and_vtor(vtor_addr: u32) {
    cortex_m::interrupt::disable();
    let nvic = &*cortex_m::peripheral::NVIC::PTR;
    for i in 0..8 {
        nvic.icer[i].write(0xffff_ffff);
        nvic.icpr[i].write(0xffff_ffff);
    }
    const RCC: usize = 0x5802_4400;
    for off in [
        0x0fcusize, 0x100, 0x104, 0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c,
    ] {
        core::ptr::write_volatile((RCC + off) as *mut u32, 0xffff_ffff);
    }
    let cr = RCC as *mut u32;
    let cfgr = (RCC + 0x10) as *mut u32;
    core::ptr::write_volatile(cr, core::ptr::read_volatile(cr) | 1);
    while core::ptr::read_volatile(cr) & 4 == 0 {}
    core::ptr::write_volatile(cfgr, core::ptr::read_volatile(cfgr) & !7);
    while (core::ptr::read_volatile(cfgr) >> 3) & 7 != 0 {}
    core::ptr::write_volatile(
        cr,
        core::ptr::read_volatile(cr) & !((1 << 24) | (1 << 26) | (1 << 28)),
    );
    while core::ptr::read_volatile(cr) & ((1 << 25) | (1 << 27) | (1 << 29)) != 0 {}
    cortex_m::register::basepri::write(0);
    let scb = &*cortex_m::peripheral::SCB::PTR;
    scb.vtor.write(vtor_addr);
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    let mut cp = cortex_m::Peripherals::steal();
    cp.SCB.enable_icache();
    cortex_m::interrupt::enable();
}
#[cfg(feature = "stm32h743")]
pub fn init_iwdg() {
    unsafe {
        core::ptr::write_volatile(0x58004800 as *mut u32, 0xcccc);
        core::ptr::write_volatile(0x58004800 as *mut u32, 0x5555);
        core::ptr::write_volatile(0x58004804 as *mut u32, 5);
        core::ptr::write_volatile(0x58004808 as *mut u32, 750);
        for _ in 0..100000 {
            if core::ptr::read_volatile(0x5800480c as *const u32) == 0 {
                break;
            }
            core::hint::spin_loop();
        }
        core::ptr::write_volatile(0x58004800 as *mut u32, 0xaaaa)
    }
}
#[cfg(feature = "stm32h743")]
pub fn kick_iwdg() {
    unsafe { core::ptr::write_volatile(0x58004800 as *mut u32, 0xaaaa) }
}
#[cfg(feature = "stm32h743")]
pub fn read_stm32_uid_words() -> (u32, u32, u32) {
    unsafe {
        (
            core::ptr::read_volatile(0x1ff1e800 as *const u32),
            core::ptr::read_volatile(0x1ff1e804 as *const u32),
            core::ptr::read_volatile(0x1ff1e808 as *const u32),
        )
    }
}
#[cfg(feature = "stm32h743")]
pub fn stm32_uid_u64() -> u64 {
    let (a, b, _) = read_stm32_uid_words();
    ((b as u64) << 32) | a as u64
}
#[cfg(feature = "stm32h743")]
pub fn format_stm32_uid(out: &mut heapless::String<32>) {
    use core::fmt::Write;
    let (a, b, c) = read_stm32_uid_words();
    let _ = write!(out, "{a:08X}{b:08X}{c:08X}");
}
#[cfg(feature = "stm32h743")]
pub fn spi_read_reg<M: Mode>(spi: &mut Spi<'_, M, Master>, cs: &mut Output<'_>, reg: u8) -> u8 {
    let mut b = [reg | 0x80, 0];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut b);
    cs.set_high();
    b[1]
}
#[cfg(feature = "stm32h743")]
pub fn spi_write_reg<M: Mode>(spi: &mut Spi<'_, M, Master>, cs: &mut Output<'_>, reg: u8, val: u8) {
    cs.set_low();
    let _ = spi.blocking_write(&[reg & 0x7f, val]);
    cs.set_high();
}
#[cfg(feature = "stm32h743")]
pub fn spi_read_burst<M: Mode>(
    spi: &mut Spi<'_, M, Master>,
    cs: &mut Output<'_>,
    reg: u8,
    buf: &mut [u8],
) {
    if buf.is_empty() {
        return;
    }
    buf[0] = reg | 0x80;
    for x in &mut buf[1..] {
        *x = 0
    }
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(buf);
    cs.set_high();
}
#[cfg(feature = "stm32h743")]
pub fn probe_ms5611_prom<M: Mode>(spi: &mut Spi<'_, M, Master>, cs: &mut Output<'_>) -> [u16; 8] {
    cs.set_low();
    let _ = spi.blocking_write(&[MS5611_CMD_RESET]);
    cs.set_high();
    cortex_m::asm::delay(2_400_000);
    let mut p = [0; 8];
    for (i, x) in p.iter_mut().enumerate() {
        let mut b = [MS5611_CMD_PROM_BASE + (i as u8) * 2, 0, 0];
        cs.set_low();
        let _ = spi.blocking_transfer_in_place(&mut b);
        cs.set_high();
        *x = u16::from_be_bytes([b[1], b[2]])
    }
    p
}
