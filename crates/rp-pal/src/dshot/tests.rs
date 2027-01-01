use super::*;

const GCR_ENCODE: [u32; 16] = [
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
];

/// 按 ESC 端流程生成线级帧：数据字 → GCR → 跳变编码（起始位为 0）
fn wire_from_word(word: u16) -> u32 {
    let mut gcr20 = 0u32;
    for shift in [12u16, 8, 4, 0] {
        gcr20 = (gcr20 << 5) | GCR_ENCODE[usize::from((word >> shift) & 0x0F)];
    }
    let mut wire = 0u32;
    let mut level = 0u32;
    for bit in (0..20).rev() {
        level ^= (gcr20 >> bit) & 1;
        wire |= level << bit;
    }
    wire
}

fn word_from_value(value: u16) -> u16 {
    let crc = !(value ^ (value >> 4) ^ (value >> 8)) & 0x0F;
    (value << 4) | crc
}

#[test]
fn frames_match_reference_vectors() {
    // Betaflight 参考向量：throttle = 1046
    assert_eq!(encode_dshot_frame(1046, false), 0x82C6);
    assert_eq!(encode_dshot_frame(1046, true), 0x82D7);
    assert_eq!(encode_bdshot_frame(1046, false), 0x82C9);
    assert_eq!(encode_bdshot_frame(1046, true), 0x82D8);
    // 超过 11 bit 的输入只保留低 11 位
    assert_eq!(encode_dshot_frame(0x0800 | 1046, false), 0x82C6);
}

#[test]
fn throttle_mapping_bounds() {
    assert_eq!(throttle_from_normalized(0.0), 0);
    assert_eq!(throttle_from_normalized(-1.0), 0);
    assert_eq!(throttle_from_normalized(f32::NAN), 0);
    assert_eq!(throttle_from_normalized(f32::INFINITY), 0);
    assert_eq!(throttle_from_normalized(1e-6), DSHOT_MIN_THROTTLE);
    assert_eq!(throttle_from_normalized(0.5), 1048);
    assert_eq!(throttle_from_normalized(1.0), DSHOT_MAX_THROTTLE);
    assert_eq!(throttle_from_normalized(2.0), DSHOT_MAX_THROTTLE);
}

#[test]
fn rate_timing_helpers() {
    assert_eq!(DShotRate::DShot150.bit_rate_hz(), 150_000);
    assert_eq!(DShotRate::DShot300.bit_rate_hz(), 300_000);
    assert_eq!(DShotRate::DShot600.bit_rate_hz(), 600_000);
    assert_eq!(DShotRate::DShot600.bit_period_ns(), 1_667);
    assert_eq!(DShotRate::DShot600.t1h_ns(), 1_250);
    assert_eq!(DShotRate::DShot600.t0h_ns(), 625);
}

#[test]
fn erpm_decodes_hand_computed_vector() {
    // 周期 250 us：word = 0x0FAA -> GCR = 0xCBD4A -> 线级 = 0x8D673
    assert_eq!(decode_bdshot_erpm(0x8D673), Some(240_000));
}

#[test]
fn erpm_decodes_every_12bit_value() {
    for value in 0u16..=0x0FFF {
        let period = u32::from(value & 0x01FF) << (value >> 9);
        let expected = if value == 0x0FFF {
            Some(0)
        } else {
            Some((60_000_000 + period / 2).checked_div(period).unwrap_or(0))
        };
        let wire = wire_from_word(word_from_value(value));
        assert_eq!(decode_bdshot_erpm(wire), expected, "value={value:#05x}");
    }
}

#[test]
fn erpm_rejects_every_wrong_crc() {
    for value in [0x0000u16, 0x00FA, 0x0356, 0x0FFF] {
        let good = word_from_value(value);
        for delta in 1u16..=0x0F {
            assert_eq!(decode_bdshot_erpm(wire_from_word(good ^ delta)), None);
        }
    }
}

#[test]
fn erpm_rejects_idle_line_states() {
    assert_eq!(decode_bdshot_erpm(0), None);
    assert_eq!(decode_bdshot_erpm(0x1F_FFFF), None);
}
