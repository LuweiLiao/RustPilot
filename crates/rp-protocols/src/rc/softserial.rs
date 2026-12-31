//! 由定时器捕获的边沿脉宽软件解出 SBUS 字节流（100 kbps 8E2 SoftSerial）。

use rp_bus::{RcInput, TimestampUs};

use super::SbusParser;
use crate::RcReceiverParser;

/// 基于边沿脉冲宽度（μs）的纯 no_std 100 kbps 8E2 SoftSerial SBUS 解码器。
///
/// 专为无独立 UART RX 的定时器捕获引脚（如 CUAV X7+ `PB4 / TIM3_CH1 / RCININT`）设计：
/// - 依靠帧间空闲间隙（`>= 300 μs`）自同步，且正相/反相 SBUS 的相对跳变脉宽序列完全一致，
///   因此**无需极性猜测即可同时解码标准反相 SBUS 与正相 SBUS**；
/// - 字节内部使用**自起始位起的累计微秒时刻**判定比特边界（`10 μs/bit`），可容忍 ±3 μs 的
///   上升/下降沿不对称失真而不产生累计误差；
/// - 严格校验偶校验位（Even Parity）与停止位（Stop Bits），校验失败自动丢弃并在下一间隙重同步。
#[derive(Clone, Debug)]
pub struct SoftSerialSbusDecoder {
    in_byte: bool,
    cur_level_is_one: bool,
    bit_pos: u8,
    byte_val: u8,
    ones_count: u8,
    byte_elapsed_us: u32,
    bytes_decoded: u32,
    parity_errors: u32,
    sbus: SbusParser,
}

impl SoftSerialSbusDecoder {
    /// SBUS 标称比特周期：100,000 bps -> 10 μs/bit
    const BIT_US: u32 = 10;
    /// 超过此脉宽视为帧间空闲间隙（标准 SBUS 帧间隔 4~14 ms，单字节内最长连续同电平 <= 110 μs）
    const IDLE_GAP_US: u32 = 300;

    pub const fn new() -> Self {
        Self {
            in_byte: false,
            cur_level_is_one: true,
            bit_pos: 0,
            byte_val: 0,
            ones_count: 0,
            byte_elapsed_us: 0,
            bytes_decoded: 0,
            parity_errors: 0,
            sbus: SbusParser::new(),
        }
    }

    pub const fn channels_us(&self) -> [u16; 16] {
        self.sbus.channels_us()
    }

    pub const fn valid_frames(&self) -> u32 {
        self.sbus.valid_frames()
    }

    pub const fn bytes_decoded(&self) -> u32 {
        self.bytes_decoded
    }

    pub const fn parity_errors(&self) -> u32 {
        self.parity_errors
    }

    #[inline]
    fn start_new_byte(&mut self) {
        self.in_byte = true;
        self.cur_level_is_one = false; // 起始位恒为逻辑 0
        self.bit_pos = 0;
        self.byte_val = 0;
        self.ones_count = 0;
        self.byte_elapsed_us = 0;
    }

    #[inline]
    fn push_bits(&mut self, level_is_one: bool, count: u8) {
        for _ in 0..count {
            if self.bit_pos >= 10 {
                break;
            }
            if (1..=8).contains(&self.bit_pos) {
                if level_is_one {
                    self.byte_val |= 1u8 << (self.bit_pos - 1);
                    self.ones_count += 1;
                }
            } else if self.bit_pos == 9 && level_is_one {
                self.ones_count += 1;
            }
            self.bit_pos += 1;
        }
    }

    #[inline]
    fn finalize_byte(&mut self) -> Option<u8> {
        if self.bit_pos == 10 && self.ones_count.is_multiple_of(2) {
            self.bytes_decoded = self.bytes_decoded.saturating_add(1);
            Some(self.byte_val)
        } else {
            self.parity_errors = self.parity_errors.saturating_add(1);
            None
        }
    }

    /// 喂入一对相邻边沿之间的硬件脉宽（单位 μs）。
    ///
    /// 若调用方通过软件时钟获知距上一边沿已超过帧间隔（例如 > 3 ms），应置 `force_idle_before = true`。
    pub fn feed_pulse_us(
        &mut self,
        dt_us: u32,
        force_idle_before: bool,
        now: TimestampUs,
    ) -> Option<RcInput> {
        let mut out_rc: Option<RcInput> = None;

        // 1. 若在此次边沿之前已经历空闲超时，先尝试冲刷上一字节尾部，然后本边沿即新帧首字节起始位
        if force_idle_before {
            if let Some(rc) = self.flush_idle(now) {
                out_rc = Some(rc);
            }
            self.sbus.reset();
            self.start_new_byte();
            return out_rc;
        }

        // 2. 过短毛刺（< 4 μs）忽略，避免破坏状态机
        if dt_us < 4 {
            return None;
        }

        // 3. 长空闲间隙（>= 300 μs）：若正在收尾字节且处于高电平（停止位+空闲），补齐剩余 1 比特并输出该字节
        if dt_us >= Self::IDLE_GAP_US {
            if self.in_byte && self.cur_level_is_one {
                let rem_data = 10u8.saturating_sub(self.bit_pos);
                self.push_bits(true, rem_data);
                if let Some(b) = self.finalize_byte() {
                    if let Some(rc) = self.sbus.feed_byte(b, now) {
                        out_rc = Some(rc);
                    }
                }
            }
            // 结束长空闲的这一边沿必为下一帧 Byte 0 的起始位
            self.sbus.reset();
            self.start_new_byte();
            return out_rc;
        }

        // 4. 空闲态下遇到跳变：该边沿开启新字节起始位
        if !self.in_byte {
            self.start_new_byte();
            return None;
        }

        // 5. 字节内部：使用累计时刻计算本脉冲覆盖的比特边界，消除单脉冲舍入误差累积
        let prev_bit_total = (self.byte_elapsed_us + Self::BIT_US / 2) / Self::BIT_US;
        self.byte_elapsed_us = self.byte_elapsed_us.saturating_add(dt_us);
        let next_bit_total = (self.byte_elapsed_us + Self::BIT_US / 2) / Self::BIT_US;
        let span_bits = next_bit_total.saturating_sub(prev_bit_total).max(1);

        // 起始位校验：bit 0 必须为逻辑 0
        if self.bit_pos == 0 && self.cur_level_is_one {
            self.in_byte = false;
            return None;
        }

        let need_before_stop = 10u32.saturating_sub(self.bit_pos as u32);
        let take_data = span_bits.min(need_before_stop) as u8;
        self.push_bits(self.cur_level_is_one, take_data);
        let extra_bits = span_bits - (take_data as u32);

        if self.bit_pos >= 10 {
            if self.cur_level_is_one && extra_bits >= 1 {
                // 已经涵盖至少 1 个逻辑 1 停止位，且结束此高电平的边沿就是下一字节的起始位！
                if let Some(b) = self.finalize_byte() {
                    out_rc = self.sbus.feed_byte(b, now);
                }
                self.start_new_byte();
            } else if !self.cur_level_is_one && extra_bits > 0 {
                // 停止位位置仍是逻辑 0 -> 帧错误，丢弃并等待下次空闲重同步
                self.parity_errors = self.parity_errors.saturating_add(1);
                self.in_byte = false;
            } else {
                // 恰好在 bit 9 (校验位) 结束，下一脉冲即为停止位（逻辑 1）
                self.cur_level_is_one = !self.cur_level_is_one;
            }
        } else {
            self.cur_level_is_one = !self.cur_level_is_one;
        }

        out_rc
    }

    /// 当总线静默超过 >= 250 μs（无新边沿）时调用，立即完成帧尾最后字节（例如 Byte 24 = `0x00`），实现零帧延迟解出。
    pub fn flush_idle(&mut self, now: TimestampUs) -> Option<RcInput> {
        let mut out_rc = None;
        if self.in_byte && self.cur_level_is_one {
            let rem_data = 10u8.saturating_sub(self.bit_pos);
            self.push_bits(true, rem_data);
            if let Some(b) = self.finalize_byte() {
                out_rc = self.sbus.feed_byte(b, now);
            }
        }
        self.in_byte = false;
        self.bit_pos = 0;
        self.byte_elapsed_us = 0;
        out_rc
    }
}

impl Default for SoftSerialSbusDecoder {
    fn default() -> Self {
        Self::new()
    }
}
