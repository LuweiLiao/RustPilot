//! CRSF / ExpressLRS 上行帧解析：分帧重同步、CRC8-DVB-S2、16 通道与链路统计解码。

use rp_bus::{RcInput, TimestampUs};

use super::{channels_to_rc_input, unpack_11bit_channels, RC_RAW_CENTER};
use crate::RcReceiverParser;

/// CRSF 同步字节（设备地址）
pub const CRSF_SYNC_FC: u8 = 0xC8;
pub const CRSF_SYNC_TX: u8 = 0xEE;
pub const CRSF_SYNC_RADIO: u8 = 0xEA;

/// CRSF 帧长合法范围（包含 type + payload + crc）
pub const CRSF_LEN_MIN: u8 = 2;
pub const CRSF_LEN_MAX: u8 = 62;

/// CRSF 帧类型常量
pub const CRSF_FRAMETYPE_BATTERY_SENSOR: u8 = 0x08;
pub const CRSF_FRAMETYPE_LINK_STATISTICS: u8 = 0x14;
pub const CRSF_FRAMETYPE_RC_CHANNELS_PACKED: u8 = 0x16;
pub const CRSF_FRAMETYPE_ATTITUDE: u8 = 0x1E;
pub const CRSF_FRAMETYPE_FLIGHT_MODE: u8 = 0x21;

/// CRC8-DVB-S2 多项式（`x^8 + x^7 + x^6 + x^4 + x^2 + 1 = 0xD5`）
pub const CRC8_DVB_S2_POLY: u8 = 0xD5;

/// 计算标准 CRC8-DVB-S2（多项式 `0xD5`，初值 `0x00`，MSB-first）
pub fn crc8_dvb_s2(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ CRC8_DVB_S2_POLY;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// CRSF `LINK_STATISTICS (0x14)` 链路质量统计帧（10 字节载荷）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CrsfLinkStats {
    pub timestamp: TimestampUs,
    /// 天线 1 上行 RSSI 绝对值（dBm * -1，例如 75 表示 -75 dBm）
    pub uplink_rssi_1: u8,
    /// 天线 2 上行 RSSI 绝对值（dBm * -1）
    pub uplink_rssi_2: u8,
    /// 上行链路质量 LQ（0..=100 %）
    pub uplink_link_quality: u8,
    /// 上行信噪比 SNR（dB，有符号）
    pub uplink_snr: i8,
    /// 当前活跃天线编号（0 或 1）
    pub active_antenna: u8,
    /// RF 速率模式索引（与 ELRS/Crossfire 固件定义一致）
    pub rf_mode: u8,
    /// 上行发射功率档位索引
    pub uplink_tx_power: u8,
    /// 下行 RSSI 绝对值（dBm * -1）
    pub downlink_rssi: u8,
    /// 下行链路质量 LQ（0..=100 %）
    pub downlink_link_quality: u8,
    /// 下行信噪比 SNR（dB，有符号）
    pub downlink_snr: i8,
}

#[inline(always)]
const fn is_crsf_sync(byte: u8) -> bool {
    matches!(byte, CRSF_SYNC_FC | CRSF_SYNC_TX | CRSF_SYNC_RADIO)
}

/// CRSF / ExpressLRS 流式字节解析器（零堆分配）
#[derive(Clone, Debug)]
pub struct CrsfParser {
    buf: [u8; 64],
    pos: usize,
    expected_total: usize,
    raw_channels: [u16; 16],
    channels_us: [u16; 16],
    link_quality: u8,
    has_link_stats: bool,
    last_link_stats: Option<CrsfLinkStats>,
    valid_frames: u32,
    crc_errors: u32,
}

impl CrsfParser {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; 64],
            pos: 0,
            expected_total: 0,
            raw_channels: [RC_RAW_CENTER; 16],
            channels_us: [1500; 16],
            link_quality: 100,
            has_link_stats: false,
            last_link_stats: None,
            valid_frames: 0,
            crc_errors: 0,
        }
    }

    /// 返回最近一次解码的 16 路 PWM 微秒值（`[800..=2200]`）
    #[inline]
    pub const fn channels_us(&self) -> [u16; 16] {
        self.channels_us
    }

    /// 返回最近一次解码的 16 路原始 11-bit 通道值（`[172..=1811]`）
    #[inline]
    pub const fn raw_channels(&self) -> [u16; 16] {
        self.raw_channels
    }

    /// 返回最近一次解析到的 `LINK_STATISTICS (0x14)`
    #[inline]
    pub const fn last_link_stats(&self) -> Option<CrsfLinkStats> {
        self.last_link_stats
    }

    /// 返回当前生效的上行链路质量（0..=100 %）
    #[inline]
    pub const fn link_quality(&self) -> u8 {
        self.link_quality
    }

    #[inline]
    pub const fn valid_frames(&self) -> u32 {
        self.valid_frames
    }

    #[inline]
    pub const fn crc_errors(&self) -> u32 {
        self.crc_errors
    }

    /// 复位流式解析缓冲区（切换串口波特率/极性时调用）
    pub fn reset(&mut self) {
        self.pos = 0;
        self.expected_total = 0;
    }

    /// 当帧尾 CRC 校验失败或长度异常时，在当前缓冲内搜索下一个合法同步字节并左移重同步
    fn resync_from_buffer(&mut self) {
        if self.pos <= 1 {
            self.pos = 0;
            self.expected_total = 0;
            return;
        }
        let mut start = 1usize;
        while start < self.pos {
            if is_crsf_sync(self.buf[start]) {
                let remaining = self.pos - start;
                let mut i = 0usize;
                while i < remaining {
                    self.buf[i] = self.buf[start + i];
                    i += 1;
                }
                self.pos = remaining;
                if self.pos >= 2 {
                    let len = self.buf[1];
                    if (CRSF_LEN_MIN..=CRSF_LEN_MAX).contains(&len) {
                        self.expected_total = (len as usize) + 2;
                        if self.pos < self.expected_total {
                            return;
                        }
                    }
                    start = 1;
                    continue;
                } else {
                    self.expected_total = 0;
                    return;
                }
            }
            start += 1;
        }
        self.pos = 0;
        self.expected_total = 0;
    }

    fn process_complete_frame(&mut self, now: TimestampUs) -> Option<RcInput> {
        let total = self.expected_total;
        let frame_len = self.buf[1] as usize;
        let crc_idx = total - 1;
        let expected_crc = crc8_dvb_s2(&self.buf[2..crc_idx]);
        if self.buf[crc_idx] != expected_crc {
            self.crc_errors = self.crc_errors.saturating_add(1);
            self.resync_from_buffer();
            return None;
        }

        let frame_type = self.buf[2];
        let payload_len = frame_len - 2;
        let mut result = None;

        match frame_type {
            CRSF_FRAMETYPE_RC_CHANNELS_PACKED if payload_len == 22 => {
                let mut raw22 = [0u8; 22];
                raw22.copy_from_slice(&self.buf[3..25]);
                let raw = unpack_11bit_channels(&raw22);
                let lq = if self.has_link_stats {
                    self.link_quality
                } else {
                    100
                };
                let failsafe = self.has_link_stats && self.link_quality == 0;
                let (rc, us) = channels_to_rc_input(&raw, now, failsafe, lq);
                self.raw_channels = raw;
                self.channels_us = us;
                self.valid_frames = self.valid_frames.saturating_add(1);
                result = Some(rc);
            }
            CRSF_FRAMETYPE_LINK_STATISTICS if payload_len == 10 => {
                let p = &self.buf[3..13];
                let stats = CrsfLinkStats {
                    timestamp: now,
                    uplink_rssi_1: p[0],
                    uplink_rssi_2: p[1],
                    uplink_link_quality: p[2],
                    uplink_snr: p[3] as i8,
                    active_antenna: p[4],
                    rf_mode: p[5],
                    uplink_tx_power: p[6],
                    downlink_rssi: p[7],
                    downlink_link_quality: p[8],
                    downlink_snr: p[9] as i8,
                };
                self.link_quality = stats.uplink_link_quality.min(100);
                self.has_link_stats = true;
                self.last_link_stats = Some(stats);
                self.valid_frames = self.valid_frames.saturating_add(1);
            }
            _ => {
                self.valid_frames = self.valid_frames.saturating_add(1);
            }
        }

        self.pos = 0;
        self.expected_total = 0;
        result
    }
}

impl Default for CrsfParser {
    fn default() -> Self {
        Self::new()
    }
}

impl RcReceiverParser for CrsfParser {
    fn feed_byte(&mut self, byte: u8, now: TimestampUs) -> Option<RcInput> {
        if self.pos == 0 {
            if is_crsf_sync(byte) {
                self.buf[0] = byte;
                self.pos = 1;
                self.expected_total = 0;
            }
            return None;
        }

        if self.pos == 1 {
            if (CRSF_LEN_MIN..=CRSF_LEN_MAX).contains(&byte) {
                self.buf[1] = byte;
                self.pos = 2;
                self.expected_total = (byte as usize) + 2;
            } else if is_crsf_sync(byte) {
                self.buf[0] = byte;
                self.pos = 1;
                self.expected_total = 0;
            } else {
                self.pos = 0;
                self.expected_total = 0;
            }
            return None;
        }

        if self.pos < self.buf.len() {
            self.buf[self.pos] = byte;
            self.pos += 1;
        } else {
            self.pos = 0;
            self.expected_total = 0;
            return None;
        }

        if self.pos == self.expected_total {
            return self.process_complete_frame(now);
        }
        None
    }
}
