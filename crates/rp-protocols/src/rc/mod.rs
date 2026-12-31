//! RC 接收机二进制流式解码器与 CRSF 遥测编码器（纯
//! `no_std`、零堆分配）。
//!
//! 覆盖飞控主流串行遥控协议：
//! - **CRSF / ExpressLRS**（[`CrsfParser`]）：支持 `0xC8 / 0xEE / 0xEA` 同步字、CRC8-DVB-S2 (`0xD5`)、
//!   16 通道 11-bit 解析（`0x16`）与链路统计解析（`0x14`），以及电池/姿态/飞行模式下行遥测编码器。
//! - **SBUS / SBUS2**（[`SbusParser`]）：25 字节 Futaba/FrSky 帧解析，精准提取 CH1..16、CH17/CH18、
//!   `FrameLost` 与 `Failsafe` 标志。
//! - **遥控失控看门狗**（[`RcFailsafeWatchdog`]）：基于单调微秒时间戳监控链路超时。
//!
//! 本文件只做门面与 RC 通道归一化公共辅助，各协议实现位于子模块。

use rp_bus::{RcInput, TimestampUs};

mod crsf;
mod crsf_telemetry;
mod failsafe;
mod sbus;
mod softserial;
#[cfg(test)]
mod tests;

pub use crsf::{
    crc8_dvb_s2, CrsfLinkStats, CrsfParser, CRC8_DVB_S2_POLY, CRSF_FRAMETYPE_ATTITUDE,
    CRSF_FRAMETYPE_BATTERY_SENSOR, CRSF_FRAMETYPE_FLIGHT_MODE, CRSF_FRAMETYPE_LINK_STATISTICS,
    CRSF_FRAMETYPE_RC_CHANNELS_PACKED, CRSF_LEN_MAX, CRSF_LEN_MIN, CRSF_SYNC_FC, CRSF_SYNC_RADIO,
    CRSF_SYNC_TX,
};
pub use crsf_telemetry::{encode_crsf_attitude, encode_crsf_battery, encode_crsf_flight_mode};
pub use failsafe::{RcFailsafeWatchdog, DEFAULT_RC_FAILSAFE_TIMEOUT_US};
pub use sbus::{
    SbusParser, SBUS_FLAG_CH17, SBUS_FLAG_CH18, SBUS_FLAG_FAILSAFE, SBUS_FLAG_FRAME_LOST,
    SBUS_FOOTER, SBUS_FRAME_LEN, SBUS_HEADER,
};
pub use softserial::SoftSerialSbusDecoder;

/// CRSF / SBUS 标准 11-bit 通道范围：`[172..=1811]`（中心 `992`）
pub const RC_RAW_MIN: u16 = 172;
pub const RC_RAW_CENTER: u16 = 992;
pub const RC_RAW_MAX: u16 = 1811;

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
