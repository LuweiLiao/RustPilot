//! CUAV X7+ 专用 `RC IN` (`PB4 / TIM3_CH1 / RCININT`) 零中断硬件 DMA SBUS 解码驱动。
//!
//! ## 硬件映射（严格对齐官方 `CUAV-X7/hwdef.dat`）
//! - `PB4` (`AF2 = TIM3_CH1`, `PULLDOWN`)：CUAV X7+ 侧面 3-pin `RC IN (SBUS / PPM / DSM)` 专用输入口
//! - `PG5` (`VDD_5V_RC_EN`, `OUTPUT HIGH`)：RC 接收机 5V 供电使能（已在 `main.rs` 拉高）
//! - `TIM3` (`PCLK1_TIM = 240 MHz`, `PSC = 239` → 精确 `1.000 MHz` / `1 μs` 节拍，`ARR = 0xFFFF`)：
//!   双边沿输入捕获（`CC1P = 1, CC1NP = 1`, 4-cycle 数字滤波 `IC1F = 0b0010`）
//! - `DMAMUX1` 通道 8（`DMA2_Stream0`）绑定请求 `23`（`TIM3_CH1`），**循环模式**将每次边沿的 16-bit
//!   硬件捕获时间戳直写 AXI SRAM 512 项环形缓冲 `RCIN_DMA_BUF`：
//!   * **每边沿 0 次 CPU 中断**，对 4 kHz `P1` 与 500 Hz `P2` 产生 **0 ns 抖动**；
//!   * 即使在 `P1` 抢占期间，硬件 DMA 仍无损捕获所有 `10 μs` SBUS 比特边沿，绝不发生过捕获丢边沿；
//!   * 后台 Thread-Mode 任务每 2 ms 批量拉取脉宽，喂入纯 `no_std` [`SoftSerialSbusDecoder`] 自动解码
//!     正相/反相 SBUS，并通过共享 [`crate::periph::RcStickHandler`] 实现摇杆解锁/上锁与 CH5 模式切换。

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::pac;
use embassy_stm32::peripherals::{DMA2_CH0, PB4, TIM3};
use embassy_stm32::Peri;
use embassy_time::{Duration, Instant, Timer};

use rp_bus::TimestampUs;
use rp_protocols::rc::SoftSerialSbusDecoder;

use crate::periph::{self, RcStickHandler};

/// DMA2 循环捕获缓冲区长度（512 边沿 ≈ 5 帧完整 SBUS，2 ms 轮询周期内绝不溢出）
const RCIN_DMA_LEN: usize = 512;

/// 位于 AXI SRAM (`0x2400_xxxx`) 的 16-bit 硬件捕获时间戳循环缓冲（D-Cache 关闭，DMA2 直达零拷贝）
#[repr(C, align(4))]
struct RcinDmaRing {
    buf: [u16; RCIN_DMA_LEN],
}

static mut RCIN_DMA_RING: RcinDmaRing = RcinDmaRing {
    buf: [0u16; RCIN_DMA_LEN],
};

/// 诊断计数器：记录 `PB4` 硬件捕获边沿数、解出的 8E2 字节数与有效 SBUS 帧数
pub static PB4_EDGES_RX: AtomicU32 = AtomicU32::new(0);
pub static PB4_BYTES_RX: AtomicU32 = AtomicU32::new(0);
pub static PB4_SBUS_FRAMES: AtomicU32 = AtomicU32::new(0);

/// 初始化 `PB4 (AF2 TIM3_CH1)` + `DMAMUX1(ch8=req23)` + `DMA2_Stream0` 循环捕获。
fn init_pb4_tim3_dma2(
    _pb4: Peri<'static, PB4>,
    _tim3: Peri<'static, TIM3>,
    _dma2_ch0: Peri<'static, DMA2_CH0>,
) {
    // Safety: 通过 Embassy `Peri<'static, ...>` 独占获得 PB4/TIM3/DMA2_CH0 所有权，
    // 整个固件中无任何其他任务访问 TIM3 或 DMA2_Stream0。
    unsafe {
        // 1. 使能 GPIOB / TIM3 / DMA2 时钟
        pac::RCC.ahb4enr().modify(|w| w.set_gpioben(true));
        pac::RCC.apb1lenr().modify(|w| w.set_tim3en(true));
        pac::RCC.ahb1enr().modify(|w| w.set_dma2en(true));
        cortex_m::asm::dsb();

        // 2. 配置 PB4 为 AF2 (TIM3_CH1) + 下拉电阻（从默认 NJTRST AF0 安全切换，不影响 SWD）
        pac::GPIOB.moder().modify(|w| {
            w.set_moder(4, pac::gpio::vals::Moder::ALTERNATE);
        });
        pac::GPIOB.afr(0).modify(|w| {
            w.set_afr(4, 2); // AF2 = TIM3_CH1
        });
        pac::GPIOB.pupdr().modify(|w| {
            w.set_pupdr(4, pac::gpio::vals::Pupdr::PULL_DOWN);
        });
        pac::GPIOB.ospeedr().modify(|w| {
            w.set_ospeedr(4, pac::gpio::vals::Ospeedr::HIGH_SPEED);
        });

        // 3. 复位并配置 DMA2 Stream 0（对应 DMAMUX1 通道 8，请求 23 = TIM3_CH1）
        let st0 = pac::DMA2.st(0);
        st0.cr().write_value(pac::dma::regs::Cr(0));
        while st0.cr().read().en() {}
        pac::DMA2.ifcr(0).write_value(pac::dma::regs::Ixr(0x3D));

        pac::DMAMUX1.ccr(8).write(|w| w.set_dmareq_id(23));

        let ccr1_addr = pac::TIM3.ccr(0).as_ptr() as u32;
        let mem_addr = core::ptr::addr_of!(RCIN_DMA_RING.buf) as u32;
        st0.par().write_value(ccr1_addr);
        st0.m0ar().write_value(mem_addr);
        st0.ndtr().write(|w| w.set_ndt(RCIN_DMA_LEN as u16));

        // PSIZE=16bit (bit11), MSIZE=16bit (bit13), MINC=1 (bit10), CIRC=1 (bit8), DIR=P2M (0), EN=1 (bit0)
        st0.cr()
            .write_value(pac::dma::regs::Cr((1 << 13) | (1 << 11) | (1 << 10) | (1 << 8) | 1));

        // 4. 配置 TIM3：240 MHz / (239 + 1) = 1.000 MHz (1 μs)，CH1 双边沿输入捕获 + CC1 DMA 请求
        let tim3 = pac::TIM3;
        tim3.cr1().write_value(pac::timer::regs::Cr1Gp16(0));
        tim3.psc().write_value(239);
        tim3.arr().write(|w| w.0 = 0xFFFF);
        // CCMR1_INPUT: CC1S = 0b01 (TI1), IC1PSC = 0b00, IC1F = 0b0010 (4 samples @ 240 MHz)
        tim3.ccmr_input(0).write(|w| w.0 = 0x0021);
        // CCER: CC1E = 1 (bit0), CC1P = 1 (bit1), CC1NP = 1 (bit3) -> 双边沿捕获
        tim3.ccer().write(|w| w.0 = 0x000B);
        // DIER: CC1DE = 1 (bit9) -> 捕获事件自动触发 DMA2_Stream0
        tim3.dier().write(|w| w.0 = 1 << 9);
        // EGR: UG = 1 立即装载预分频器，然后清零状态位并启动计数
        tim3.egr().write(|w| w.0 = 1);
        tim3.sr().write(|w| w.0 = 0);
        tim3.cr1().write(|w| w.0 = 1);
    }
}

#[inline]
fn dma2_s0_write_index() -> usize {
    let ndtr = pac::DMA2.st(0).ndtr().read().ndt() as usize;
    (RCIN_DMA_LEN.saturating_sub(ndtr)) % RCIN_DMA_LEN
}

/// Thread-Mode `PB4 (TIM3_CH1)` 硬件 DMA SBUS 解码后台任务（每 2 ms 批处理，零中断抖动）
#[embassy_executor::task]
pub async fn rcin_pb4_task(
    pb4: Peri<'static, PB4>,
    tim3: Peri<'static, TIM3>,
    dma2_ch0: Peri<'static, DMA2_CH0>,
) -> ! {
    init_pb4_tim3_dma2(pb4, tim3, dma2_ch0);

    let mut decoder = SoftSerialSbusDecoder::new();
    let mut stick_handler = RcStickHandler::new();
    let mut read_idx: usize = 0;
    let mut prev_cap: Option<u16> = None;
    let mut last_edge_at = Instant::now();
    let mut idle_flushed = true;

    loop {
        Timer::after_millis(2).await;

        let write_idx = dma2_s0_write_index();
        let now_inst = Instant::now();
        let now = TimestampUs(now_inst.as_micros());

        if read_idx != write_idx {
            let gap_before = now_inst.saturating_duration_since(last_edge_at);
            let mut force_idle = gap_before >= Duration::from_millis(3);
            let mut edges_batch: u32 = 0;

            while read_idx != write_idx {
                // Safety: DMA2 仅写 `write_idx` 之前的槽位；此处使用 volatile 读取最新 DMA 写入值。
                let cap = unsafe {
                    core::ptr::read_volatile(
                        core::ptr::addr_of!(RCIN_DMA_RING.buf[read_idx]),
                    )
                };
                read_idx = (read_idx + 1) % RCIN_DMA_LEN;
                edges_batch += 1;

                if let Some(prev) = prev_cap {
                    let dt_us = cap.wrapping_sub(prev) as u32;
                    if let Some(rc) = decoder.feed_pulse_us(dt_us, force_idle, now) {
                        let ch_us = decoder.channels_us();
                        PB4_SBUS_FRAMES.fetch_add(1, Ordering::Relaxed);
                        periph::on_valid_rc_frame(4, rc, ch_us, now_inst, &mut stick_handler);
                    }
                    force_idle = false;
                } else {
                    // 首条边沿：标记为空闲后起始位
                    let _ = decoder.feed_pulse_us(0, true, now);
                    force_idle = false;
                }
                prev_cap = Some(cap);
            }

            PB4_EDGES_RX.fetch_add(edges_batch, Ordering::Relaxed);
            PB4_BYTES_RX.store(decoder.bytes_decoded(), Ordering::Relaxed);
            last_edge_at = now_inst;
            idle_flushed = false;
        } else if !idle_flushed
            && now_inst.saturating_duration_since(last_edge_at) >= Duration::from_millis(2)
        {
            // 总线静默 >= 2 ms：立即冲刷帧尾字节（Byte 24 = 0x00），实现零帧延迟解出
            idle_flushed = true;
            if let Some(rc) = decoder.flush_idle(now) {
                let ch_us = decoder.channels_us();
                PB4_SBUS_FRAMES.fetch_add(1, Ordering::Relaxed);
                periph::on_valid_rc_frame(4, rc, ch_us, now_inst, &mut stick_handler);
            }
            PB4_BYTES_RX.store(decoder.bytes_decoded(), Ordering::Relaxed);
        }

        // 统一检查双入口 RC 链路 500 ms 超时 Failsafe
        periph::check_shared_rc_failsafe(now_inst);
    }
}
