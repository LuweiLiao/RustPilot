//! SoftSerial SBUS 脉宽解码单元测试。

use super::super::*;
use super::build_sbus_frame;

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
