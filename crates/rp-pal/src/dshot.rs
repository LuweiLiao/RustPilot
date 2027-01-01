//! DShot150/300/600 16-bit 线级帧编码与双向 DShot eRPM 回传解码（纯计算，不接触硬件）。

mod gcr;
#[cfg(test)]
mod tests;

pub use gcr::decode_bdshot_erpm;

/// DShot 最小有效油门命令值（`0` = 停转，`1..=47` = 特殊指令，`48..=2047` = 油门）
pub const DSHOT_MIN_THROTTLE: u16 = 48;
/// DShot 最大油门命令值
pub const DSHOT_MAX_THROTTLE: u16 = 2047;

/// 支持的 DShot 速率挡位
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DShotRate {
    DShot150,
    DShot300,
    DShot600,
}

impl DShotRate {
    /// 线级比特率（bit/s）
    #[inline(always)]
    pub const fn bit_rate_hz(self) -> u32 {
        match self {
            Self::DShot150 => 150_000,
            Self::DShot300 => 300_000,
            Self::DShot600 => 600_000,
        }
    }

    /// 单比特周期（纳秒）
    #[inline(always)]
    pub const fn bit_period_ns(self) -> u32 {
        match self {
            Self::DShot150 => 6_667,
            Self::DShot300 => 3_333,
            Self::DShot600 => 1_667,
        }
    }

    /// 逻辑 `1` 高电平时间（75% 占空比，纳秒）
    #[inline(always)]
    pub const fn t1h_ns(self) -> u32 {
        (self.bit_period_ns() * 3) / 4
    }

    /// 逻辑 `0` 高电平时间（37.5% 占空比，纳秒）
    #[inline(always)]
    pub const fn t0h_ns(self) -> u32 {
        (self.bit_period_ns() * 3) / 8
    }
}

/// 将归一化电机油门 `[0.0, 1.0]` 映射为 11-bit DShot 数值。
///
/// 非有限值与 `<= 0.0` 返回 `0`（停转）。解锁判断由调用方负责。
pub fn throttle_from_normalized(norm: f32) -> u16 {
    if !norm.is_finite() || norm <= 0.0 {
        return 0;
    }
    let c = norm.clamp(0.0, 1.0);
    let span = (DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE) as f32;
    DSHOT_MIN_THROTTLE + ((c * span + 0.5) as u16)
}

/// 11-bit 数值 + 1-bit 遥测请求
const fn payload(throttle_11bit: u16, telemetry: bool) -> u16 {
    ((throttle_11bit & 0x07FF) << 1) | (telemetry as u16)
}

/// 12-bit 载荷的 4-bit 异或校验
const fn checksum(value: u16) -> u16 {
    (value ^ (value >> 4) ^ (value >> 8)) & 0x0F
}

/// 编码标准（单向）DShot 帧：11-bit 油门 + 1-bit 遥测 + 4-bit CRC
#[inline]
pub const fn encode_dshot_frame(throttle_11bit: u16, telemetry: bool) -> u16 {
    let value = payload(throttle_11bit, telemetry);
    (value << 4) | checksum(value)
}

/// 编码双向 DShot 帧：与标准帧相同，但 CRC 按位取反
#[inline]
pub const fn encode_bdshot_frame(throttle_11bit: u16, telemetry: bool) -> u16 {
    let value = payload(throttle_11bit, telemetry);
    (value << 4) | (!checksum(value) & 0x0F)
}
