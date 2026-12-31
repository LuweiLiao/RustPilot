//! 标准 DShot150/300/600 16-bit 帧编码器与双向 DShot 21-bit GCR eRPM 解码器。

/// DShot 最小有效油门命令值（`0` = 停转，`1..=47` = 特殊指令，`48..=2047` = 油门）
pub const DSHOT_MIN_THROTTLE: u16 = 48;
pub const DSHOT_MAX_THROTTLE: u16 = 2047;

/// 支持的 DShot 速率挡位
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DShotRate {
    DShot150,
    DShot300,
    DShot600,
}

impl DShotRate {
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

/// 将归一化电机油门 `[0.0, 1.0]` 映射为 11-bit DShot 数值（未解锁返回 `0`）
pub fn throttle_from_normalized(norm: f32, armed: bool) -> u16 {
    if !armed || !norm.is_finite() || norm <= 0.0 {
        return 0;
    }
    let c = norm.clamp(0.0, 1.0);
    let span = (DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE) as f32;
    DSHOT_MIN_THROTTLE + ((c * span + 0.5) as u16)
}

/// 编码 16-bit DShot 帧：11-bit `throttle` + 1-bit `telemetry` + 4-bit CRC
///
/// - `inverted_crc = false`：标准单向 DShot
/// - `inverted_crc = true`：双向 DShot（CRC 按位取反）
#[inline]
pub const fn encode_frame(throttle_11bit: u16, telemetry: bool, inverted_crc: bool) -> u16 {
    let value = ((throttle_11bit & 0x07FF) << 1) | (telemetry as u16);
    let raw_crc = (value ^ (value >> 4) ^ (value >> 8)) & 0x0F;
    let crc = if inverted_crc {
        (!raw_crc) & 0x0F
    } else {
        raw_crc
    };
    (value << 4) | crc
}

/// 4b/5b GCR 编码表（Betaflight / BLHeli_32 / AM32 官方映射）
const GCR_ENCODE: [u8; 16] = [
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
];

/// 5b/4b GCR 解码查表（`0xFF` 表示非法符号）
const GCR_DECODE: [u8; 32] = [
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, // 0x00..=0x07
    0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F, // 0x08..=0x0F
    0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07, // 0x10..=0x17
    0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF, // 0x18..=0x1F
];

/// 解码双向 DShot 21-bit 线级 GCR 遥测字 -> 电转速 `eRPM`
///
/// 步骤：
/// 1. 21-bit 边沿差分异或 `gcr20 = (raw21 ^ (raw21 >> 1)) & 0xFFFFF`
/// 2. 4 个 5-bit GCR 符号查表还原 16-bit 数据字（任一非法符号返回 `None`）
/// 3. 校验 4-bit 取反 CRC（不匹配返回 `None`）
/// 4. 12-bit 浮点尾数/指数 `eee_mmmmmmmmm` 还原周期（μs）并换算为 `eRPM`（`0x0FFF` 表示停转 `0`）
pub fn decode_bdshot_erpm(raw21: u32) -> Option<u32> {
    let gcr20 = (raw21 ^ (raw21 >> 1)) & 0x000F_FFFF;

    let n3 = GCR_DECODE[((gcr20 >> 15) & 0x1F) as usize];
    let n2 = GCR_DECODE[((gcr20 >> 10) & 0x1F) as usize];
    let n1 = GCR_DECODE[((gcr20 >> 5) & 0x1F) as usize];
    let n0 = GCR_DECODE[(gcr20 & 0x1F) as usize];
    if (n3 | n2 | n1 | n0) & 0xF0 != 0 {
        return None;
    }

    let word16 = ((n3 as u16) << 12) | ((n2 as u16) << 8) | ((n1 as u16) << 4) | (n0 as u16);
    let val12 = word16 >> 4;
    let rx_crc = (word16 & 0x0F) as u8;
    let calc_crc = (!(val12 ^ (val12 >> 4) ^ (val12 >> 8))) as u8 & 0x0F;
    if rx_crc != calc_crc {
        return None;
    }

    if val12 == 0x0FFF {
        return Some(0);
    }

    let shift = (val12 >> 9) & 0x07;
    let mantissa = val12 & 0x01FF;
    let period_us = (mantissa as u32) << shift;
    if period_us == 0 {
        return Some(0);
    }
    Some((60_000_000 + (period_us / 2)) / period_us)
}

/// 将电周期 `period_us`（μs，0 表示停转 `0x0FFF`）编码为 21-bit 双向 DShot GCR 线级帧（供 HIL/SITL 仿真与单元测试）
pub fn encode_bdshot_period_21(period_us: u32) -> u32 {
    let val12: u16 = if period_us == 0 {
        0x0FFF
    } else {
        let mut shift = 0u16;
        let mut mant = period_us;
        while mant > 0x01FF && shift < 7 {
            mant >>= 1;
            shift += 1;
        }
        if mant > 0x01FF {
            0x0FFF
        } else {
            (shift << 9) | (mant as u16)
        }
    };

    let crc = (!(val12 ^ (val12 >> 4) ^ (val12 >> 8))) & 0x0F;
    let word16 = (val12 << 4) | crc;

    let gcr20: u32 = ((GCR_ENCODE[((word16 >> 12) & 0x0F) as usize] as u32) << 15)
        | ((GCR_ENCODE[((word16 >> 8) & 0x0F) as usize] as u32) << 10)
        | ((GCR_ENCODE[((word16 >> 4) & 0x0F) as usize] as u32) << 5)
        | (GCR_ENCODE[(word16 & 0x0F) as usize] as u32);

    // 差分编码为 21-bit 线级序列（bit 20 为起始下降沿后的 0）
    let mut wire = 0u32;
    let mut level = 0u32;
    let mut bit = 20usize;
    while bit > 0 {
        bit -= 1;
        if ((gcr20 >> bit) & 1) != 0 {
            level ^= 1;
        }
        wire |= level << bit;
    }
    wire
}

/// 将电转速 `eRPM` 按电机磁极数（如 14 极 = 7 对极）转换为机械转速 `RPM`
#[inline]
pub fn erpm_to_rpm(erpm: u32, motor_poles: u8) -> f32 {
    if motor_poles < 2 {
        return 0.0;
    }
    (erpm as f32) / ((motor_poles as f32) * 0.5)
}

#[cfg(test)]
mod tests {
    use crate::esc::dshot;

    #[test]
    fn dshot_encodes_normal_and_bidirectional_frames_correctly() {
        // 标准 Betaflight 测试向量：throttle = 1046, telemetry = 0
        // value = 0x82C -> crc = 0x8 ^ 0x2 ^ 0xC = 0x6 -> frame = 0x82C6
        assert_eq!(dshot::encode_frame(1046, false, false), 0x82C6);
        // 双向 DShot CRC 取反：!0x6 & 0xF = 0x9 -> frame = 0x82C9
        assert_eq!(dshot::encode_frame(1046, false, true), 0x82C9);
        // 带遥测位：value = 0x82D -> crc = 0x8 ^ 0x2 ^ 0xD = 0x7 -> frame = 0x82D7
        assert_eq!(dshot::encode_frame(1046, true, false), 0x82D7);

        // 归一化油门映射
        assert_eq!(dshot::throttle_from_normalized(0.5, false), 0);
        assert_eq!(dshot::throttle_from_normalized(0.0, true), 0);
        assert_eq!(dshot::throttle_from_normalized(1.0, true), 2047);
    }

    #[test]
    fn bdshot_gcr_21bit_erpm_decode_roundtrip_and_error_rejection() {
        // 1) 电机停转（period = 0 -> 0x0FFF）
        let stopped_wire = dshot::encode_bdshot_period_21(0);
        assert_eq!(dshot::decode_bdshot_erpm(stopped_wire), Some(0));

        // 2) 典型转速：period = 856 us -> eRPM ≈ 70093 (14 极电机约 10013 RPM)
        let wire_856 = dshot::encode_bdshot_period_21(856);
        let erpm = dshot::decode_bdshot_erpm(wire_856).expect("valid bdshot frame");
        assert!((erpm as i32 - 70_093).abs() <= 2, "erpm={erpm}");
        let rpm = dshot::erpm_to_rpm(erpm, 14);
        assert!((rpm - 10_013.3).abs() < 1.0, "rpm={rpm}");

        // 3) 极低速大周期：period = 40_000 us -> shift=7, mant=312 -> period=39936 -> eRPM=1502
        let wire_slow = dshot::encode_bdshot_period_21(40_000);
        let erpm_slow = dshot::decode_bdshot_erpm(wire_slow).expect("valid slow erpm");
        assert!(
            (erpm_slow as i32 - 1502).abs() <= 5,
            "erpm_slow={erpm_slow}"
        );

        // 4) 独立手工核算的线级向量：period = 250 us -> word16 = 0x0FAA -> GCR = 0xCBD4A -> wire21 = 0x8D673 -> 240_000 eRPM
        assert_eq!(dshot::decode_bdshot_erpm(0x8D673), Some(240_000));

        // 5) 单比特翻转必须被 GCR 或 CRC 拒绝
        assert_eq!(dshot::decode_bdshot_erpm(wire_856 ^ (1 << 3)), None);
        // 6) 全 0 / 全 1 无效线状态必须拒绝
        assert_eq!(dshot::decode_bdshot_erpm(0), None);
        assert_eq!(dshot::decode_bdshot_erpm(0x1F_FFFF), None);
    }
}
