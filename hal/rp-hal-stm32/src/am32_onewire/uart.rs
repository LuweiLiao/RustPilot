//! 关中断的软件单线半双工 UART（19200 bps 8N1）。

use super::hw::{
    cyccnt, pin_mode_input_pullup, pin_mode_output, pin_read, pin_set_level, spin_until, MotorPin,
};
use super::protocol::{blheli_crc16, BOOT_INIT};

/// 在关闭中断的情况下连续发送原始字节序列，杜绝 P1(4kHz)/P2(500Hz) 在字节间抢占打断 AM32 Bootloader 收包。
pub(super) fn sw_tx_bytes_raw_noirq(mp: MotorPin, bytes: &[u8], bit_cycles: u32) {
    let half_bit = bit_cycles / 2;
    pin_mode_output(mp, true);
    let t_idle = cyccnt();
    spin_until(t_idle, bit_cycles * 2);

    let last_idx = bytes.len().saturating_sub(1);
    for (idx, &b) in bytes.iter().enumerate() {
        let t0 = cyccnt();
        // Start bit (LOW)
        pin_set_level(mp, false);
        spin_until(t0, bit_cycles);
        // 8 data bits LSB-first
        for bit in 0..8u32 {
            pin_set_level(mp, ((b >> bit) & 1) != 0);
            spin_until(t0, bit_cycles * (bit + 2));
        }
        // Stop bit (HIGH)
        pin_set_level(mp, true);
        if idx == last_idx {
            spin_until(t0, bit_cycles * 9 + half_bit);
            pin_mode_input_pullup(mp);
        } else {
            spin_until(t0, bit_cycles * 10);
        }
    }
    pin_mode_input_pullup(mp);
}

/// 在关闭中断的情况下连续发送 payload + CRC16（小端），末字节停止位中点立刻切为上拉输入。
pub(super) fn sw_tx_with_crc_noirq(mp: MotorPin, payload: &[u8], bit_cycles: u32) {
    let half_bit = bit_cycles / 2;
    let crc = blheli_crc16(payload);
    let crc_bytes = [crc as u8, (crc >> 8) as u8];
    pin_mode_output(mp, true);
    let t_idle = cyccnt();
    spin_until(t_idle, bit_cycles * 2);

    let total = payload.len() + 2;
    for (idx, &b) in payload.iter().chain(crc_bytes.iter()).enumerate() {
        let t0 = cyccnt();
        pin_set_level(mp, false);
        spin_until(t0, bit_cycles);
        for bit in 0..8u32 {
            pin_set_level(mp, ((b >> bit) & 1) != 0);
            spin_until(t0, bit_cycles * (bit + 2));
        }
        pin_set_level(mp, true);
        if idx + 1 == total {
            spin_until(t0, bit_cycles * 9 + half_bit);
            pin_mode_input_pullup(mp);
        } else {
            spin_until(t0, bit_cycles * 10);
        }
    }
    pin_mode_input_pullup(mp);
}

/// 在关闭中断的情况下按 DWT 周期精确接收 `out.len()` 字节（无任何中断抖动或 TX->RX 切换空窗）。
pub(super) fn sw_rx_bytes_noirq(
    mp: MotorPin,
    out: &mut [u8],
    first_timeout_ms: u32,
    bit_cycles: u32,
) -> usize {
    let half_bit = bit_cycles / 2;
    let sample_first = bit_cycles + half_bit;
    let cyc_per_ms = ((bit_cycles as u64) * 19_200 / 1_000).max(1) as u32;
    let inter_byte_cyc = cyc_per_ms.saturating_mul(8);
    pin_mode_input_pullup(mp);

    for (idx, slot) in out.iter_mut().enumerate() {
        // 等待下降沿（Start bit = LOW），支持 > 100 ms 的长超时（以 1 ms 步进避免 32-bit CYCCNT 溢出）
        if idx == 0 {
            let mut found = false;
            for _ in 0..first_timeout_ms {
                let t_ms = cyccnt();
                while cyccnt().wrapping_sub(t_ms) < cyc_per_ms {
                    if !pin_read(mp) {
                        found = true;
                        break;
                    }
                }
                if found {
                    break;
                }
            }
            if !found {
                return 0;
            }
        } else {
            let t_wait = cyccnt();
            while pin_read(mp) {
                if cyccnt().wrapping_sub(t_wait) >= inter_byte_cyc {
                    return idx;
                }
            }
        }

        let t_start = cyccnt();
        let mut val: u8 = 0;
        for bit in 0..8u32 {
            spin_until(t_start, sample_first + bit * bit_cycles);
            if pin_read(mp) {
                val |= 1u8 << bit;
            }
        }
        // 等至停止位中点（9.5 bit），确保线已回到空闲高电平，避免把 bit7=0 误判成下一字节起始位。
        spin_until(t_start, bit_cycles * 9 + half_bit);
        *slot = val;
    }

    out.len()
}

/// 采样 60 ms 内目标引脚边沿次数与首个低电平脉宽（微秒），全程原子关闭中断避免错过快速应答。
pub(super) fn probe_rx_edges(mp: MotorPin, bit_cycles: u32) -> (u16, u32) {
    cortex_m::interrupt::free(|_| {
        sw_tx_bytes_raw_noirq(mp, &BOOT_INIT, bit_cycles);
        let cyc_per_us = ((bit_cycles as u64) * 19_200 / 1_000_000).max(1) as u32;
        let cyc_per_ms = cyc_per_us.saturating_mul(1_000);
        let mut prev = pin_read(mp);
        let mut edges: u16 = 0;
        let mut low_start: Option<u32> = None;
        let mut first_low_us: u32 = 0;
        for _ in 0..60u32 {
            let t_ms = cyccnt();
            while cyccnt().wrapping_sub(t_ms) < cyc_per_ms {
                let cur = pin_read(mp);
                if cur != prev {
                    edges = edges.saturating_add(1);
                    let now_c = cyccnt();
                    if !cur && low_start.is_none() && first_low_us == 0 {
                        low_start = Some(now_c);
                    } else if cur {
                        if let Some(s) = low_start.take() {
                            first_low_us = now_c.wrapping_sub(s) / cyc_per_us;
                        }
                    }
                    prev = cur;
                }
            }
        }
        (edges, first_low_us)
    })
}
