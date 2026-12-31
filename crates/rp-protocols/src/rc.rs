//! RC 接收机二进制流式解码器与 CRSF 遥测编码器（纯
//! o_std`、零堆分配）。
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

/// 按 SBUS/CRSF 的完整 11-bit 原始范围映射为 PWM 微秒值。
#[inline]
pub fn raw_to_us(raw: u16) -> u16 {
    let delta = (raw.min(2047) as i32) - (RC_RAW_CENTER as i32);
    // Round to the nearest microsecond, with exact negative multiples kept
    // exact because Rust integer division truncates toward zero.
    let scaled = delta * 5;
    let rounded = if scaled < 0 && scaled % 8 == 0 {
        scaled / 8
    } else {
        (scaled + 4) / 8
    };
    let us = 1500 + rounded;
    us.clamp(800, 2200) as u16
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

    /// 判定在 now 时刻 RC 链路是否处于失控状态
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
    fn raw_to_us_matches_sbus_crsf_scaling_and_failsafe_threshold() {
        assert_eq!(raw_to_us(172), 988);
        assert_eq!(raw_to_us(992), 1500);
        assert_eq!(raw_to_us(1811), 2012);
        assert_eq!(raw_to_us(0), 880);
        assert_eq!(raw_to_us(100), 943);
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
        assert_eq!(parser.channels_us()[0], 988);
        assert_eq!(parser.channels_us()[1], 1500);
        assert_eq!(parser.channels_us()[2], 2012);
    }

    #[test]
    fn crsf_link_quality_zero_marks_channels_failsafe() {
        let mut parser = CrsfParser::new();
        let ls_payload = [68, 74, 0, 0, 0, 2, 3, 70, 99, 8];
        let (ls, ls_len) =
            build_crsf_frame(CRSF_SYNC_TX, CRSF_FRAMETYPE_LINK_STATISTICS, &ls_payload);
        for &b in &ls[..ls_len] {
            assert!(parser.feed_byte(b, TimestampUs(1)).is_none());
        }
        let packed = pack_11bit_channels(&[RC_RAW_CENTER; 16]);
        let (frame, frame_len) =
            build_crsf_frame(CRSF_SYNC_FC, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, &packed);
        let mut decoded = None;
        for &b in &frame[..frame_len] {
            decoded = parser.feed_byte(b, TimestampUs(2));
        }
        assert!(decoded.expect("channels frame").failsafe);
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

    /// 将 25 字节 SBUS 帧合成为 100 kbps 8E2 脉宽序列（支持注入上升/下降沿不对称抖动）
    fn synth_sbus_pulses_us(frame: &[u8; 25], asym_us: i32) -> ([u32; 400], usize) {
        let mut pulses = [0u32; 400];
        let mut n = 0usize;
        // 帧前空闲间隙 6000 μs（逻辑 1）
        let mut cur_level = true;
        let mut run_us: i32 = 6000;

        for &byte in frame {
            let parity = (byte.count_ones() % 2) != 0; // Even parity bit
            let bits = [
                false,
                (byte & 0x01) != 0,
                (byte & 0x02) != 0,
                (byte & 0x04) != 0,
                (byte & 0x08) != 0,
                (byte & 0x10) != 0,
                (byte & 0x20) != 0,
                (byte & 0x40) != 0,
                (byte & 0x80) != 0,
                parity,
                true,
                true,
            ];
            for bit in bits {
                if bit == cur_level {
                    run_us += 10;
                } else {
                    let jittered = if cur_level {
                        (run_us + asym_us).max(5)
                    } else {
                        (run_us - asym_us).max(5)
                    };
                    pulses[n] = jittered as u32;
                    n += 1;
                    cur_level = bit;
                    run_us = 10;
                }
            }
        }
        (pulses, n)
    }

    #[test]
    fn softserial_sbus_decodes_clean_and_asymmetric_pulse_streams() {
        let mut ch = [RC_RAW_CENTER; 16];
        ch[0] = RC_RAW_MIN; // roll = -1.0 (1000 us)
        ch[1] = 1400;
        ch[2] = RC_RAW_MAX; // throttle = 1.0 (2000 us)
        ch[3] = 582;
        ch[4] = RC_RAW_MAX; // ch5 high (2000 us)
        let frame = build_sbus_frame(&ch, SBUS_FLAG_CH17, SBUS_FOOTER);

        for asym in [0i32, 2, -2] {
            let mut dec = SoftSerialSbusDecoder::new();
            let (pulses, count) = synth_sbus_pulses_us(&frame, asym);
            let mut decoded = None;
            for &p in &pulses[..count] {
                if let Some(rc) = dec.feed_pulse_us(p, false, TimestampUs(10_000)) {
                    decoded = Some(rc);
                }
            }
            if decoded.is_none() {
                decoded = dec.flush_idle(TimestampUs(15_000));
            }
            let rc = decoded.expect("softserial sbus frame decoded");
            assert_eq!(dec.valid_frames(), 1);
            assert_eq!(dec.parity_errors(), 0);
            assert!(!rc.failsafe);
            assert!((rc.roll - (-1.0)).abs() < 1e-4);
            assert!((rc.throttle - 1.0).abs() < 1e-4);
            assert_eq!(dec.channels_us()[0], 988);
            assert_eq!(dec.channels_us()[2], 2012);
            assert_eq!(dec.channels_us()[4], 2012);
        }
    }
}
