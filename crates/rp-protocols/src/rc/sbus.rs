//! Futaba / FrSky SBUS 与 SBUS2 的 25 字节帧解码器。

use rp_bus::{RcInput, TimestampUs};

use super::{channels_to_rc_input, unpack_11bit_channels, RC_RAW_CENTER};
use crate::RcReceiverParser;

/// SBUS 帧长度与同步/结束字节常量
pub const SBUS_FRAME_LEN: usize = 25;
pub const SBUS_HEADER: u8 = 0x0F;
pub const SBUS_FOOTER: u8 = 0x00;
pub const SBUS_FLAG_CH17: u8 = 0x01;
pub const SBUS_FLAG_CH18: u8 = 0x02;
pub const SBUS_FLAG_FRAME_LOST: u8 = 0x04;
pub const SBUS_FLAG_FAILSAFE: u8 = 0x08;

#[inline(always)]
const fn is_valid_sbus_footer(byte: u8) -> bool {
    matches!(byte, 0x00 | 0x04 | 0x14 | 0x24 | 0x34)
}

/// Futaba / FrSky SBUS & SBUS2 25 字节流式解码器（零堆分配）
#[derive(Clone, Debug)]
pub struct SbusParser {
    buf: [u8; SBUS_FRAME_LEN],
    pos: usize,
    raw_channels: [u16; 16],
    channels_us: [u16; 16],
    ch17: bool,
    ch18: bool,
    frame_lost: bool,
    failsafe: bool,
    valid_frames: u32,
    frame_errors: u32,
}

impl SbusParser {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; SBUS_FRAME_LEN],
            pos: 0,
            raw_channels: [RC_RAW_CENTER; 16],
            channels_us: [1500; 16],
            ch17: false,
            ch18: false,
            frame_lost: false,
            failsafe: false,
            valid_frames: 0,
            frame_errors: 0,
        }
    }

    #[inline]
    pub const fn channels_us(&self) -> [u16; 16] {
        self.channels_us
    }

    #[inline]
    pub const fn raw_channels(&self) -> [u16; 16] {
        self.raw_channels
    }

    #[inline]
    pub const fn ch17(&self) -> bool {
        self.ch17
    }

    #[inline]
    pub const fn ch18(&self) -> bool {
        self.ch18
    }

    #[inline]
    pub const fn frame_lost(&self) -> bool {
        self.frame_lost
    }

    #[inline]
    pub const fn failsafe(&self) -> bool {
        self.failsafe
    }

    #[inline]
    pub const fn valid_frames(&self) -> u32 {
        self.valid_frames
    }

    #[inline]
    pub const fn frame_errors(&self) -> u32 {
        self.frame_errors
    }

    /// 复位流式解析缓冲区（切换串口反相极性时调用）
    pub fn reset(&mut self) {
        self.pos = 0;
    }

    fn resync_after_bad_footer(&mut self) {
        let mut start = 1usize;
        while start < SBUS_FRAME_LEN {
            if self.buf[start] == SBUS_HEADER {
                let remaining = SBUS_FRAME_LEN - start;
                let mut i = 0usize;
                while i < remaining {
                    self.buf[i] = self.buf[start + i];
                    i += 1;
                }
                self.pos = remaining;
                return;
            }
            start += 1;
        }
        self.pos = 0;
    }
}

impl Default for SbusParser {
    fn default() -> Self {
        Self::new()
    }
}

impl RcReceiverParser for SbusParser {
    fn feed_byte(&mut self, byte: u8, now: TimestampUs) -> Option<RcInput> {
        if self.pos == 0 {
            if byte == SBUS_HEADER {
                self.buf[0] = byte;
                self.pos = 1;
            }
            return None;
        }

        self.buf[self.pos] = byte;
        self.pos += 1;

        if self.pos < SBUS_FRAME_LEN {
            return None;
        }

        let flags = self.buf[23];
        // 标准 SBUS 规范中 flags 字节高 4 位恒为 0，用于剔除错误极性下的偶发伪同步匹配
        if !is_valid_sbus_footer(self.buf[24]) || (flags & 0xF0) != 0 {
            self.frame_errors = self.frame_errors.saturating_add(1);
            self.resync_after_bad_footer();
            return None;
        }

        let mut raw22 = [0u8; 22];
        raw22.copy_from_slice(&self.buf[1..23]);
        self.ch17 = (flags & SBUS_FLAG_CH17) != 0;
        self.ch18 = (flags & SBUS_FLAG_CH18) != 0;
        self.frame_lost = (flags & SBUS_FLAG_FRAME_LOST) != 0;
        self.failsafe = (flags & SBUS_FLAG_FAILSAFE) != 0;

        let raw = unpack_11bit_channels(&raw22);
        let lq = if self.failsafe {
            0
        } else if self.frame_lost {
            50
        } else {
            100
        };
        let (rc, us) = channels_to_rc_input(&raw, now, self.failsafe, lq);
        self.raw_channels = raw;
        self.channels_us = us;
        self.valid_frames = self.valid_frames.saturating_add(1);
        self.pos = 0;
        Some(rc)
    }
}
