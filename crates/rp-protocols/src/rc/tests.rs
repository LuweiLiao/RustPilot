//! RC 协议单元测试（SoftSerial 脉宽解码测试见子模块 `softserial`）。

use super::*;
use crate::RcReceiverParser;

mod softserial;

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
    let (ls, ls_len) = build_crsf_frame(CRSF_SYNC_TX, CRSF_FRAMETYPE_LINK_STATISTICS, &ls_payload);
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
    let (good, len2) = build_crsf_frame(CRSF_SYNC_FC, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, &packed);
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
