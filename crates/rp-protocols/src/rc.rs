//! RC 接收机二进制流式解码器与 CRSF 遥测编码器（纯 `no_std`、零堆分配）。
//!
//! 覆盖飞控主流串行遥控协议：
//! - **CRSF / ExpressLRS**（[`CrsfParser`]）：支持 `0xC8 / 0xEE / 0xEA` 同步字、CRC8-DVB-S2 (`0xD5`)、
//!   16 通道 11-bit 解析（`0x16`）与链路统计解析（`0x14`），以及电池/姿态/飞行模式下行遥测编码器。
//! - **SBUS / SBUS2**（[`SbusParser`]）：25 字节 Futaba/FrSky 帧解析，精准提取 CH1..16、CH17/CH18、
//!   `FrameLost` 与 `Failsafe` 标志。
//! - **遥控失控看门狗**（[`RcFailsafeWatchdog`]）：基于单调微秒时间戳监控链路超时。

use rp_bus::{RcInput, TimestampUs};

use crate::RcReceiverParser;

// ============================================================================
// CRSF / SBUS 公共常量与 11-bit 通道编解码
// ============================================================================

/// CRSF / SBUS 标准 11-bit 通道范围：`[172..=1811]`（中心 `992`）
pub const RC_RAW_MIN: u16 = 172;
pub const RC_RAW_CENTER: u16 = 992;
pub const RC_RAW_MAX: u16 = 1811;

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

/// SBUS 帧长度与同步/结束字节常量
pub const SBUS_FRAME_LEN: usize = 25;
pub const SBUS_HEADER: u8 = 0x0F;
pub const SBUS_FOOTER: u8 = 0x00;
pub const SBUS_FLAG_CH17: u8 = 0x01;
pub const SBUS_FLAG_CH18: u8 = 0x02;
pub const SBUS_FLAG_FRAME_LOST: u8 = 0x04;
pub const SBUS_FLAG_FAILSAFE: u8 = 0x08;

/// 默认 RC 链路失控看门狗超时（500 ms）
pub const DEFAULT_RC_FAILSAFE_TIMEOUT_US: u64 = 500_000;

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

/// 将 22 字节 LSB-first 紧凑载荷解包为 16 路 11-bit 原始通道值（CRSF 与 SBUS 共用格式）
pub fn unpack_11bit_channels(payload: &[u8; 22]) -> [u16; 16] {
    let mut ch = [0u16; 16];
    let mut i = 0usize;
    while i < 16 {
        let bit_pos = i * 11;
        let byte_idx = bit_pos / 8;
        let bit_off = bit_pos % 8;
        let b0 = payload[byte_idx] as u32;
        let b1 = payload[byte_idx + 1] as u32;
        let b2 = if byte_idx + 2 < 22 {
            payload[byte_idx + 2] as u32
        } else {
            0
        };
        let word = b0 | (b1 << 8) | (b2 << 16);
        ch[i] = ((word >> bit_off) & 0x07FF) as u16;
        i += 1;
    }
    ch
}

/// 将 16 路 11-bit 原始通道值打包为 22 字节 LSB-first 紧凑载荷（供编码与测试复用）
pub fn pack_11bit_channels(channels: &[u16; 16]) -> [u8; 22] {
    let mut out = [0u8; 22];
    let mut i = 0usize;
    while i < 16 {
        let val = (channels[i] & 0x07FF) as u32;
        let bit_pos = i * 11;
        let byte_idx = bit_pos / 8;
        let bit_off = bit_pos % 8;
        let shifted = val << bit_off;
        out[byte_idx] |= (shifted & 0xFF) as u8;
        out[byte_idx + 1] |= ((shifted >> 8) & 0xFF) as u8;
        if byte_idx + 2 < 22 {
            out[byte_idx + 2] |= ((shifted >> 16) & 0xFF) as u8;
        }
        i += 1;
    }
    out
}

/// 将 11-bit 原始通道值 `[172..1811]` 线性映射为标准 PWM 微秒值（`1000..=2000 μs`，中心 `992 -> 1500 μs`）
#[inline]
pub fn raw_to_us(raw: u16) -> u16 {
    let clamped = raw.clamp(RC_RAW_MIN, RC_RAW_MAX);
    let num = (clamped - RC_RAW_MIN) as u32 * 1000 + ((RC_RAW_MAX - RC_RAW_MIN) as u32 / 2);
    let span = (RC_RAW_MAX - RC_RAW_MIN) as u32;
    (1000 + num / span) as u16
}

/// 将 11-bit 原始通道值 `[172..1811]` 映射为对称摇杆归一化值 `[-1.0, 1.0]`（`172 -> -1.0, 992 -> 0.0, 1811 -> 1.0`）
#[inline]
pub fn raw_to_stick(raw: u16) -> f32 {
    if raw >= RC_RAW_CENTER {
        let span = (RC_RAW_MAX - RC_RAW_CENTER) as f32;
        (((raw - RC_RAW_CENTER) as f32) / span).clamp(0.0, 1.0)
    } else {
        let span = (RC_RAW_CENTER - RC_RAW_MIN) as f32;
        (-((RC_RAW_CENTER - raw) as f32) / span).clamp(-1.0, 0.0)
    }
}

/// 将 11-bit 原始通道值 `[172..1811]` 映射为油门归一化值 `[0.0, 1.0]`（`172 -> 0.0, 1811 -> 1.0`）
#[inline]
pub fn raw_to_throttle(raw: u16) -> f32 {
    let span = (RC_RAW_MAX - RC_RAW_MIN) as f32;
    (((raw as f32) - (RC_RAW_MIN as f32)) / span).clamp(0.0, 1.0)
}

/// 将 16 路 11-bit 原始通道（AETR1234 映射）转换为 [`RcInput`] 与 `channels_us`
fn channels_to_rc_input(
    raw: &[u16; 16],
    now: TimestampUs,
    failsafe: bool,
    link_quality: u8,
) -> (RcInput, [u16; 16]) {
    let mut channels_us = [1500u16; 16];
    let mut i = 0usize;
    while i < 16 {
        channels_us[i] = raw_to_us(raw[i]);
        i += 1;
    }

    let mut aux = [0.0f32; 12];
    let mut a = 0usize;
    while a < 12 {
        aux[a] = raw_to_stick(raw[a + 4]);
        a += 1;
    }

    let input = RcInput {
        timestamp: now,
        roll: raw_to_stick(raw[0]),
        pitch: raw_to_stick(raw[1]),
        throttle: raw_to_throttle(raw[2]),
        yaw: raw_to_stick(raw[3]),
        aux,
        failsafe,
        link_quality,
    };
    (input, channels_us)
}

// ============================================================================
// CRSF / ExpressLRS 解析器与遥测编码器
// ============================================================================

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

    /// 返回最近一次解码的 16 路 PWM 微秒值（`[1000..=2000]`）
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
                let (rc, us) = channels_to_rc_input(&raw, now, false, lq);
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

/// 编码 CRSF `BATTERY_SENSOR (0x08)` 遥测帧（固定 12 字节，含 CRC8-DVB-S2）
///
/// 载荷规范（大端）：`voltage (u16, 0.1 V)`、`current (u16, 0.1 A)`、`used_mah (u24, mAh)`、`remaining (u8, %)`。
pub fn encode_crsf_battery(
    voltage_v: f32,
    current_a: f32,
    used_mah: u32,
    remaining_pct: u8,
) -> [u8; 12] {
    let v_dv = if voltage_v.is_finite() && voltage_v > 0.0 {
        ((voltage_v * 10.0) + 0.5).min(u16::MAX as f32) as u16
    } else {
        0
    };
    let c_da = if current_a.is_finite() && current_a > 0.0 {
        ((current_a * 10.0) + 0.5).min(u16::MAX as f32) as u16
    } else {
        0
    };
    let mah = used_mah.min(0x00FF_FFFF);

    let mut frame = [0u8; 12];
    frame[0] = CRSF_SYNC_FC;
    frame[1] = 10; // type(1) + payload(8) + crc(1)
    frame[2] = CRSF_FRAMETYPE_BATTERY_SENSOR;
    frame[3..5].copy_from_slice(&v_dv.to_be_bytes());
    frame[5..7].copy_from_slice(&c_da.to_be_bytes());
    frame[7] = ((mah >> 16) & 0xFF) as u8;
    frame[8] = ((mah >> 8) & 0xFF) as u8;
    frame[9] = (mah & 0xFF) as u8;
    frame[10] = remaining_pct.min(100);
    frame[11] = crc8_dvb_s2(&frame[2..11]);
    frame
}

#[inline]
fn rad_to_crsf_i16(rad: f32) -> i16 {
    if !rad.is_finite() {
        return 0;
    }
    let scaled = rad * 10_000.0;
    let rounded = if scaled >= 0.0 {
        scaled + 0.5
    } else {
        scaled - 0.5
    };
    rounded.clamp(i16::MIN as f32, i16::MAX as f32) as i16
}

/// 编码 CRSF `ATTITUDE (0x1E)` 遥测帧（固定 10 字节，含 CRC8-DVB-S2）
///
/// 载荷严格遵循 TBS CRSF 官方字段序（大端）：`pitch, roll, yaw`（单位 `1e-4 rad`）。
pub fn encode_crsf_attitude(pitch_rad: f32, roll_rad: f32, yaw_rad: f32) -> [u8; 10] {
    let p = rad_to_crsf_i16(pitch_rad);
    let r = rad_to_crsf_i16(roll_rad);
    let y = rad_to_crsf_i16(yaw_rad);

    let mut frame = [0u8; 10];
    frame[0] = CRSF_SYNC_FC;
    frame[1] = 8; // type(1) + payload(6) + crc(1)
    frame[2] = CRSF_FRAMETYPE_ATTITUDE;
    frame[3..5].copy_from_slice(&p.to_be_bytes());
    frame[5..7].copy_from_slice(&r.to_be_bytes());
    frame[7..9].copy_from_slice(&y.to_be_bytes());
    frame[9] = crc8_dvb_s2(&frame[2..9]);
    frame
}

/// 编码 CRSF `FLIGHT_MODE (0x21)` 遥测帧（空字符结尾字符串 + CRC8-DVB-S2），返回写入总字节数
pub fn encode_crsf_flight_mode(mode: &str, out: &mut [u8]) -> Option<usize> {
    let bytes = mode.as_bytes();
    // CRSF 最大帧长 64 -> 最大载荷 60 -> 含 '\0' 字符串最长 59 字节
    let max_str_len = 59usize;
    let str_len = bytes.len().min(max_str_len);
    let payload_len = str_len + 1; // 末尾 '\0'
    let frame_len = payload_len + 2; // type + payload + crc
    let total_len = frame_len + 2; // sync + len + frame_len
    if out.len() < total_len {
        return None;
    }

    out[0] = CRSF_SYNC_FC;
    out[1] = frame_len as u8;
    out[2] = CRSF_FRAMETYPE_FLIGHT_MODE;
    out[3..3 + str_len].copy_from_slice(&bytes[..str_len]);
    out[3 + str_len] = 0x00;
    let crc_idx = 3 + payload_len;
    out[crc_idx] = crc8_dvb_s2(&out[2..crc_idx]);
    Some(total_len)
}

// ============================================================================
// Futaba / FrSky SBUS / SBUS2 解析器
// ============================================================================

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

        if !is_valid_sbus_footer(self.buf[24]) {
            self.frame_errors = self.frame_errors.saturating_add(1);
            self.resync_after_bad_footer();
            return None;
        }

        let mut raw22 = [0u8; 22];
        raw22.copy_from_slice(&self.buf[1..23]);
        let flags = self.buf[23];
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

// ============================================================================
// RC 失控看门狗
// ============================================================================

/// RC 链路超时失控看门狗：追踪最近有效帧时间并在超时或接收机报失控时置位 failsafe
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RcFailsafeWatchdog {
    timeout_us: u64,
    last_valid_frame: Option<TimestampUs>,
    rx_reported_failsafe: bool,
}

impl RcFailsafeWatchdog {
    pub const fn new(timeout_us: u64) -> Self {
        Self {
            timeout_us,
            last_valid_frame: None,
            rx_reported_failsafe: false,
        }
    }

    pub const fn default_500ms() -> Self {
        Self::new(DEFAULT_RC_FAILSAFE_TIMEOUT_US)
    }

    /// 喂入最新解析得到的 [`RcInput`]
    pub fn feed(&mut self, rc: &RcInput) {
        self.rx_reported_failsafe = rc.failsafe;
        if !rc.failsafe {
            self.last_valid_frame = Some(rc.timestamp);
        }
    }

    /// 判定在 `now` 时刻 RC 链路是否处于失控状态
    pub fn is_failsafe(&self, now: TimestampUs) -> bool {
        if self.rx_reported_failsafe {
            return true;
        }
        match self.last_valid_frame {
            None => true,
            Some(last) => now.saturating_sub(last) > self.timeout_us,
        }
    }

    /// 将当前看门狗失控判定同步写回 `rc`（超时时同时将 `link_quality` 清零）
    pub fn apply(&self, rc: &mut RcInput, now: TimestampUs) -> bool {
        let fs = self.is_failsafe(now);
        rc.failsafe = fs;
        if fs {
            rc.link_quality = 0;
        }
        fs
    }

    #[inline]
    pub const fn timeout_us(&self) -> u64 {
        self.timeout_us
    }

    #[inline]
    pub const fn last_valid_frame(&self) -> Option<TimestampUs> {
        self.last_valid_frame
    }

    #[inline]
    pub const fn elapsed_since_valid_us(&self, now: TimestampUs) -> Option<u64> {
        match self.last_valid_frame {
            Some(last) => Some(now.saturating_sub(last)),
            None => None,
        }
    }
}

impl Default for RcFailsafeWatchdog {
    fn default() -> Self {
        Self::default_500ms()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_crsf_frame(sync: u8, frame_type: u8, payload: &[u8]) -> ([u8; 64], usize) {
        let mut out = [0u8; 64];
        let len = payload.len() + 2;
        out[0] = sync;
        out[1] = len as u8;
        out[2] = frame_type;
        out[3..3 + payload.len()].copy_from_slice(payload);
        let crc_idx = 3 + payload.len();
        out[crc_idx] = crc8_dvb_s2(&out[2..crc_idx]);
        (out, crc_idx + 1)
    }

    fn build_sbus_frame(channels: &[u16; 16], flags: u8, footer: u8) -> [u8; 25] {
        let mut frame = [0u8; 25];
        frame[0] = SBUS_HEADER;
        let packed = pack_11bit_channels(channels);
        frame[1..23].copy_from_slice(&packed);
        frame[23] = flags;
        frame[24] = footer;
        frame
    }

    #[test]
    fn channel_11bit_pack_unpack_roundtrip() {
        let ch = [
            172, 992, 1811, 500, 1200, 0, 2047, 1024, 333, 666, 999, 1333, 1666, 172, 992, 1811,
        ];
        let packed = pack_11bit_channels(&ch);
        let unpacked = unpack_11bit_channels(&packed);
        assert_eq!(unpacked, ch);
    }

    #[test]
    fn crsf_parses_link_stats_and_rc_channels_with_noise_prefix() {
        let mut parser = CrsfParser::new();

        // 先喂入噪声字节
        for &b in &[0x00, 0xFF, 0xAA, 0xC8, 0xFF] {
            assert!(parser.feed_byte(b, TimestampUs(10)).is_none());
        }

        // 喂入 LINK_STATISTICS (0x14)
        let ls_payload: [u8; 10] = [68, 74, 93, (-6i8) as u8, 0, 2, 3, 70, 99, 8];
        let (ls_frame, ls_len) =
            build_crsf_frame(CRSF_SYNC_TX, CRSF_FRAMETYPE_LINK_STATISTICS, &ls_payload);
        for &b in &ls_frame[..ls_len] {
            assert!(parser.feed_byte(b, TimestampUs(1000)).is_none());
        }
        let stats = parser.last_link_stats().expect("link stats decoded");
        assert_eq!(stats.uplink_rssi_1, 68);
        assert_eq!(stats.uplink_rssi_2, 74);
        assert_eq!(stats.uplink_link_quality, 93);
        assert_eq!(stats.uplink_snr, -6);
        assert_eq!(stats.rf_mode, 2);
        assert_eq!(stats.uplink_tx_power, 3);
        assert_eq!(parser.link_quality(), 93);

        // 喂入 RC_CHANNELS_PACKED (0x16)：roll=-1, pitch=0, throttle=1, yaw=+1, aux[0]=-1, aux[11]=+1
        let mut ch = [RC_RAW_CENTER; 16];
        ch[0] = RC_RAW_MIN; // roll = -1.0
        ch[1] = RC_RAW_CENTER; // pitch = 0.0
        ch[2] = RC_RAW_MAX; // throttle = 1.0
        ch[3] = RC_RAW_MAX; // yaw = +1.0
        ch[4] = RC_RAW_MIN; // aux[0] = -1.0
        ch[15] = RC_RAW_MAX; // aux[11] = +1.0
        let packed = pack_11bit_channels(&ch);
        let (rc_frame, rc_len) =
            build_crsf_frame(CRSF_SYNC_FC, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, &packed);

        let mut decoded = None;
        for &b in &rc_frame[..rc_len] {
            if let Some(rc) = parser.feed_byte(b, TimestampUs(2000)) {
                decoded = Some(rc);
            }
        }
        let rc = decoded.expect("rc frame decoded");
        assert_eq!(rc.timestamp, TimestampUs(2000));
        assert!((rc.roll - (-1.0)).abs() < 1e-4);
        assert!(rc.pitch.abs() < 1e-4);
        assert!((rc.throttle - 1.0).abs() < 1e-4);
        assert!((rc.yaw - 1.0).abs() < 1e-4);
        assert!((rc.aux[0] - (-1.0)).abs() < 1e-4);
        assert!((rc.aux[11] - 1.0).abs() < 1e-4);
        assert!(!rc.failsafe);
        assert_eq!(rc.link_quality, 93);
        assert_eq!(parser.channels_us()[0], 1000);
        assert_eq!(parser.channels_us()[1], 1500);
        assert_eq!(parser.channels_us()[2], 2000);
    }

    #[test]
    fn crsf_rejects_corrupted_crc_and_recovers() {
        let mut parser = CrsfParser::new();
        let ch = [RC_RAW_CENTER; 16];
        let packed = pack_11bit_channels(&ch);
        let (mut bad, len) =
            build_crsf_frame(CRSF_SYNC_RADIO, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, &packed);
        bad[len - 1] ^= 0x01; // 破坏 CRC

        for &b in &bad[..len] {
            assert!(parser.feed_byte(b, TimestampUs(100)).is_none());
        }
        assert_eq!(parser.crc_errors(), 1);

        // 紧随其后的合法帧必须正常解出
        let (good, len2) =
            build_crsf_frame(CRSF_SYNC_FC, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, &packed);
        let mut ok = None;
        for &b in &good[..len2] {
            ok = parser.feed_byte(b, TimestampUs(200));
        }
        assert!(ok.is_some());

        // 伪同步前缀（[0xC8, 0x18, 0xFF] 后紧跟真实帧）必须经缓冲重同步解出
        let mut stream = [0u8; 32];
        stream[0] = CRSF_SYNC_FC;
        stream[1] = 24;
        stream[2] = 0xFF;
        stream[3..3 + len2].copy_from_slice(&good[..len2]);
        let mut recovered = None;
        for &b in &stream[..3 + len2] {
            if let Some(rc) = parser.feed_byte(b, TimestampUs(300)) {
                recovered = Some(rc);
            }
        }
        assert!(recovered.is_some());
    }

    #[test]
    fn crsf_telemetry_encoders_match_spec_and_crc8() {
        // 电池遥测：22.4 V, 18.5 A, 1250 mAh, 76%
        let bat = encode_crsf_battery(22.4, 18.5, 1250, 76);
        assert_eq!(bat[0], CRSF_SYNC_FC);
        assert_eq!(bat[1], 10);
        assert_eq!(bat[2], CRSF_FRAMETYPE_BATTERY_SENSOR);
        assert_eq!(u16::from_be_bytes([bat[3], bat[4]]), 224);
        assert_eq!(u16::from_be_bytes([bat[5], bat[6]]), 185);
        let mah = ((bat[7] as u32) << 16) | ((bat[8] as u32) << 8) | (bat[9] as u32);
        assert_eq!(mah, 1250);
        assert_eq!(bat[10], 76);
        assert_eq!(bat[11], crc8_dvb_s2(&bat[2..11]));

        // 姿态遥测：pitch=+0.25 rad, roll=-0.15 rad, yaw=+1.50 rad
        let att = encode_crsf_attitude(0.25, -0.15, 1.50);
        assert_eq!(att[0], CRSF_SYNC_FC);
        assert_eq!(att[1], 8);
        assert_eq!(att[2], CRSF_FRAMETYPE_ATTITUDE);
        assert_eq!(i16::from_be_bytes([att[3], att[4]]), 2500);
        assert_eq!(i16::from_be_bytes([att[5], att[6]]), -1500);
        assert_eq!(i16::from_be_bytes([att[7], att[8]]), 15000);
        assert_eq!(att[9], crc8_dvb_s2(&att[2..9]));

        // 飞行模式遥测
        let mut fm = [0u8; 32];
        let n = encode_crsf_flight_mode("STABILIZE", &mut fm).expect("fits");
        assert_eq!(n, 14); // sync(1)+len(1)+type(1)+9+nul(1)+crc(1)
        assert_eq!(fm[0], CRSF_SYNC_FC);
        assert_eq!(fm[1], 12);
        assert_eq!(fm[2], CRSF_FRAMETYPE_FLIGHT_MODE);
        assert_eq!(&fm[3..12], b"STABILIZE");
        assert_eq!(fm[12], 0);
        assert_eq!(fm[13], crc8_dvb_s2(&fm[2..13]));
    }

    #[test]
    fn sbus_parses_standard_and_sbus2_frames_and_failsafe() {
        let mut parser = SbusParser::new();
        let mut ch = [RC_RAW_CENTER; 16];
        ch[0] = RC_RAW_MAX;
        ch[2] = RC_RAW_MIN; // throttle = 0.0
        ch[3] = RC_RAW_MIN; // yaw = -1.0

        // 1) 标准 SBUS 正常帧（含噪声前缀）
        for &b in &[0x55, 0xAA] {
            assert!(parser.feed_byte(b, TimestampUs(10)).is_none());
        }
        let f1 = build_sbus_frame(&ch, SBUS_FLAG_CH17, SBUS_FOOTER);
        let mut out = None;
        for &b in &f1 {
            out = parser.feed_byte(b, TimestampUs(1000));
        }
        let rc1 = out.expect("sbus frame 1");
        assert!((rc1.roll - 1.0).abs() < 1e-4);
        assert!(rc1.throttle.abs() < 1e-4);
        assert!((rc1.yaw - (-1.0)).abs() < 1e-4);
        assert!(!rc1.failsafe);
        assert_eq!(rc1.link_quality, 100);
        assert!(parser.ch17());
        assert!(!parser.ch18());

        // 2) SBUS2 失控帧（footer = 0x24，failsafe + frame_lost + ch18）
        let f2 = build_sbus_frame(
            &ch,
            SBUS_FLAG_CH18 | SBUS_FLAG_FRAME_LOST | SBUS_FLAG_FAILSAFE,
            0x24,
        );
        let mut out2 = None;
        for &b in &f2 {
            out2 = parser.feed_byte(b, TimestampUs(20_000));
        }
        let rc2 = out2.expect("sbus2 failsafe frame");
        assert!(rc2.failsafe);
        assert_eq!(rc2.link_quality, 0);
        assert!(parser.ch18());
        assert!(parser.frame_lost());
        assert!(parser.failsafe());

        // 3) 伪帧头 0x0F 噪声紧接合法 SBUS 帧必须自动重同步
        let mut noisy = [0u8; 28];
        noisy[0] = SBUS_HEADER;
        noisy[1] = 0xAA;
        noisy[2] = 0xBB;
        noisy[3..28].copy_from_slice(&f1);
        let mut recovered = None;
        for &b in &noisy {
            if let Some(rc) = parser.feed_byte(b, TimestampUs(30_000)) {
                recovered = Some(rc);
            }
        }
        assert!(recovered.is_some());
    }

    #[test]
    fn rc_failsafe_watchdog_detects_timeout_and_rx_failsafe() {
        let mut wd = RcFailsafeWatchdog::default_500ms();
        // 初始无有效帧必须处于失控状态
        assert!(wd.is_failsafe(TimestampUs(0)));

        let mut rc = RcInput {
            timestamp: TimestampUs(1_000_000),
            failsafe: false,
            link_quality: 98,
            ..RcInput::default()
        };
        wd.feed(&rc);
        assert!(!wd.is_failsafe(TimestampUs(1_499_999)));
        assert!(!wd.is_failsafe(TimestampUs(1_500_000)));
        assert!(wd.is_failsafe(TimestampUs(1_500_001)));

        // 超时同步写回
        assert!(wd.apply(&mut rc, TimestampUs(1_600_000)));
        assert!(rc.failsafe);
        assert_eq!(rc.link_quality, 0);

        // 接收机主动上报 failsafe 立即触发
        let fs_rc = RcInput {
            timestamp: TimestampUs(1_700_000),
            failsafe: true,
            link_quality: 0,
            ..RcInput::default()
        };
        wd.feed(&fs_rc);
        assert!(wd.is_failsafe(TimestampUs(1_700_010)));
    }
}
