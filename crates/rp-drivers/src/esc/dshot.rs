//! 标准 DShot150/300/600 16-bit 帧编码器与双向 DShot 21-bit GCR eRPM 解码器。
//!
//! 帧编码、油门映射与 eRPM 解码的唯一实现在 `rp_pal::dshot`（L1），这里只保留驱动层
//! 原有的签名（`encode_frame` 的 CRC 取反开关、`throttle_from_normalized` 的解锁门控）。

pub use rp_pal::dshot::{decode_bdshot_erpm, DShotRate, DSHOT_MAX_THROTTLE, DSHOT_MIN_THROTTLE};

/// 将归一化电机油门 `[0.0, 1.0]` 映射为 11-bit DShot 数值（未解锁返回 `0`）
pub fn throttle_from_normalized(norm: f32, armed: bool) -> u16 {
    if !armed {
        return 0;
    }
    rp_pal::dshot::throttle_from_normalized(norm)
}

/// 编码 16-bit DShot 帧：11-bit `throttle` + 1-bit `telemetry` + 4-bit CRC
///
/// - `inverted_crc = false`：标准单向 DShot
/// - `inverted_crc = true`：双向 DShot（CRC 按位取反）
#[inline]
pub const fn encode_frame(throttle_11bit: u16, telemetry: bool, inverted_crc: bool) -> u16 {
    if inverted_crc {
        rp_pal::dshot::encode_bdshot_frame(throttle_11bit, telemetry)
    } else {
        rp_pal::dshot::encode_dshot_frame(throttle_11bit, telemetry)
    }
}

/// 4b/5b GCR 编码表（Betaflight / BLHeli_32 / AM32 官方映射），仅供仿真编码器使用
const GCR_ENCODE: [u8; 16] = [
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
];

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
