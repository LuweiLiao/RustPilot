#[cfg(feature = "stm32h743")]
use core::sync::atomic::{AtomicU32, Ordering};
#[cfg(feature = "stm32h743")]
use embassy_stm32::{
    pac,
    peripherals::{DMA2_CH0, PB4, TIM3},
    Peri,
};
#[cfg(feature = "stm32h743")]
pub static PB4_EDGES_RX: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "stm32h743")]
pub static PB4_BYTES_RX: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "stm32h743")]
pub static PB4_SBUS_FRAMES: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "stm32h743")]
const RING_LEN: usize = 512;
#[cfg(feature = "stm32h743")]
#[repr(C, align(4))]
struct Ring {
    buf: [u16; RING_LEN],
}
#[cfg(feature = "stm32h743")]
static mut RING_BUF: Ring = Ring { buf: [0; RING_LEN] };
#[cfg(feature = "stm32h743")]
#[derive(Debug)]
pub struct RcinTim3DmaCapture {
    read_idx: usize,
    previous: Option<u16>,
    last_write: usize,
}
#[cfg(feature = "stm32h743")]
impl RcinTim3DmaCapture {
    pub fn init(
        pb4: Peri<'static, PB4>,
        tim3: Peri<'static, TIM3>,
        dma: Peri<'static, DMA2_CH0>,
    ) -> Self {
        let _ = (pb4, tim3, dma);
        unsafe {
            // SAFETY: these peripherals are exclusively owned by this capture object
            pac::RCC.ahb4enr().modify(|w| w.set_gpioben(true));
            pac::RCC.apb1lenr().modify(|w| w.set_tim3en(true));
            pac::RCC.ahb1enr().modify(|w| w.set_dma2en(true));
            pac::GPIOB
                .moder()
                .modify(|w| w.set_moder(4, pac::gpio::vals::Moder::ALTERNATE));
            pac::GPIOB.afr(0).modify(|w| w.set_afr(4, 2));
            pac::GPIOB
                .pupdr()
                .modify(|w| w.set_pupdr(4, pac::gpio::vals::Pupdr::PULL_DOWN));
            let st = pac::DMA2.st(0);
            st.cr().write_value(pac::dma::regs::Cr(0));
            while st.cr().read().en() {}
            pac::DMAMUX1.ccr(8).write(|w| w.set_dmareq_id(23));
            st.par().write_value(pac::TIM3.ccr(0).as_ptr() as u32);
            st.m0ar()
                .write_value(core::ptr::addr_of!(RING_BUF.buf) as u32);
            st.ndtr().write(|w| w.set_ndt(RING_LEN as u16));
            st.cr().write_value(pac::dma::regs::Cr(
                (1 << 13) | (1 << 11) | (1 << 10) | (1 << 8) | 1,
            ));
            pac::TIM3.cr1().write_value(pac::timer::regs::Cr1Gp16(0));
            pac::TIM3.psc().write_value(239);
            pac::TIM3.arr().write(|w| w.0 = 0xffff);
            pac::TIM3.ccmr_input(0).write(|w| w.0 = 0x21);
            pac::TIM3.ccer().write(|w| w.0 = 0xb);
            pac::TIM3.dier().write(|w| w.0 = 1 << 9);
            pac::TIM3.egr().write(|w| w.0 = 1);
            pac::TIM3.sr().write(|w| w.0 = 0);
            pac::TIM3.cr1().write(|w| w.0 = 1);
        }
        Self {
            read_idx: 0,
            previous: None,
            last_write: 0,
        }
    }
    pub fn poll_edges(&mut self, mut on_edge: impl FnMut(u16, bool)) {
        let write = (RING_LEN - (pac::DMA2.st(0).ndtr().read().ndt() as usize)) % RING_LEN;
        let overflow = write == self.read_idx && self.last_write != write;
        while self.read_idx != write {
            let cap = unsafe {
                core::ptr::read_volatile(core::ptr::addr_of!(RING_BUF.buf[self.read_idx]))
            };
            self.read_idx = (self.read_idx + 1) % RING_LEN;
            let reset = self
                .previous
                .map(|p| cap.wrapping_sub(p) >= 3000)
                .unwrap_or(true);
            on_edge(cap, reset);
            self.previous = Some(cap);
            PB4_EDGES_RX.fetch_add(1, Ordering::Relaxed);
        }
        if overflow {
            on_edge(0, true)
        }
        self.last_write = write;
    }
}
