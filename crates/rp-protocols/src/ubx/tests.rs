//! UBX 单元测试。

use rp_bus::TimestampUs;

use super::geo::cos_f64;
use super::*;

fn build_nav_pvt_payload(
    lat_1e7: i32,
    lon_1e7: i32,
    h_msl_mm: i32,
    vel_ned_mmps: [i32; 3],
) -> [u8; 92] {
    let mut p = [0u8; 92];
    p[0..4].copy_from_slice(&123_456_000u32.to_le_bytes()); // iTOW
    p[20] = 3; // 3D fix
    p[21] = 0x01; // gnssFixOK
    p[23] = 16; // numSV
    p[24..28].copy_from_slice(&lon_1e7.to_le_bytes());
    p[28..32].copy_from_slice(&lat_1e7.to_le_bytes());
    p[32..36].copy_from_slice(&(h_msl_mm + 18_500).to_le_bytes()); // height ellipsoid
    p[36..40].copy_from_slice(&h_msl_mm.to_le_bytes());
    p[40..44].copy_from_slice(&1_250u32.to_le_bytes()); // hAcc = 1.25 m
    p[44..48].copy_from_slice(&2_100u32.to_le_bytes()); // vAcc = 2.10 m
    p[48..52].copy_from_slice(&vel_ned_mmps[0].to_le_bytes());
    p[52..56].copy_from_slice(&vel_ned_mmps[1].to_le_bytes());
    p[56..60].copy_from_slice(&vel_ned_mmps[2].to_le_bytes());
    p[60..64].copy_from_slice(&15_000i32.to_le_bytes()); // gSpeed = 15.0 m/s
    p[64..68].copy_from_slice(&9_000_000i32.to_le_bytes()); // heading = 90.0 deg
    p[68..72].copy_from_slice(&350u32.to_le_bytes()); // sAcc = 0.35 m/s
    p[76..78].copy_from_slice(&145u16.to_le_bytes()); // pDOP = 1.45
    p
}

#[test]
fn ubx_parses_nav_pvt_dop_and_status_with_noise() {
    let mut parser = UbxParser::new();

    // 喂入噪声（含孤立 0xB5）
    for &b in &[0x00, 0xB5, 0xB5, 0x01, 0xFF] {
        assert!(parser.feed_byte(b, TimestampUs(1)).is_none());
    }

    // 1) NAV-PVT
    let pvt_payload =
        build_nav_pvt_payload(399_042_000, 1_164_074_000, 52_000, [12_000, -3_500, -500]);
    let mut frame = [0u8; 110];
    let n = encode_ubx_frame(UBX_CLASS_NAV, UBX_ID_NAV_PVT, &pvt_payload, &mut frame).unwrap();
    let mut msg = None;
    for &b in &frame[..n] {
        if let Some(m) = parser.feed_byte(b, TimestampUs(500_000)) {
            msg = Some(m);
        }
    }
    let fix = match msg {
        Some(UbxMessage::NavPvt(f)) => f,
        other => panic!("expected NavPvt, got {other:?}"),
    };
    assert_eq!(fix.timestamp, TimestampUs(500_000));
    assert_eq!(fix.i_tow_ms, 123_456_000);
    assert_eq!(fix.fix_type, 3);
    assert_eq!(fix.num_sv, 16);
    assert_eq!(fix.lat_deg_1e7, 399_042_000);
    assert_eq!(fix.lon_deg_1e7, 1_164_074_000);
    assert_eq!(fix.alt_msl_mm, 52_000);
    assert_eq!(fix.alt_ellipsoid_mm, 70_500);
    assert!((fix.vel_ned_mps[0] - 12.0).abs() < 1e-4);
    assert!((fix.vel_ned_mps[1] - (-3.5)).abs() < 1e-4);
    assert!((fix.vel_ned_mps[2] - (-0.5)).abs() < 1e-4);
    assert!((fix.ground_speed_mps - 15.0).abs() < 1e-4);
    assert!((fix.heading_deg - 90.0).abs() < 1e-4);
    assert!((fix.h_acc_m - 1.25).abs() < 1e-4);
    assert!((fix.v_acc_m - 2.10).abs() < 1e-4);
    assert!((fix.s_acc_mps - 0.35).abs() < 1e-4);
    assert!((fix.pdop - 1.45).abs() < 1e-4);
    assert!(fix.valid_fix);

    // 2) NAV-DOP
    let mut dop_p = [0u8; 18];
    dop_p[0..4].copy_from_slice(&123_456_100u32.to_le_bytes());
    dop_p[4..6].copy_from_slice(&180u16.to_le_bytes()); // gdop = 1.80
    dop_p[6..8].copy_from_slice(&132u16.to_le_bytes()); // pdop = 1.32
    dop_p[10..12].copy_from_slice(&110u16.to_le_bytes()); // vdop = 1.10
    dop_p[12..14].copy_from_slice(&75u16.to_le_bytes()); // hdop = 0.75
    let n_dop = encode_ubx_frame(UBX_CLASS_NAV, UBX_ID_NAV_DOP, &dop_p, &mut frame).unwrap();
    let mut dop_msg = None;
    for &b in &frame[..n_dop] {
        if let Some(m) = parser.feed_byte(b, TimestampUs(600_000)) {
            dop_msg = Some(m);
        }
    }
    let dop = match dop_msg {
        Some(UbxMessage::NavDop(d)) => d,
        other => panic!("expected NavDop, got {other:?}"),
    };
    assert!((dop.pdop - 1.32).abs() < 1e-4);
    assert!((dop.hdop - 0.75).abs() < 1e-4);
    assert!((parser.last_fix().unwrap().pdop - 1.32).abs() < 1e-4);

    // 3) NAV-STATUS
    let mut st_p = [0u8; 16];
    st_p[0..4].copy_from_slice(&123_456_200u32.to_le_bytes());
    st_p[4] = 3;
    st_p[5] = 0x0D; // gpsFixOk + wknSet + towSet
    st_p[8..12].copy_from_slice(&28_500u32.to_le_bytes());
    st_p[12..16].copy_from_slice(&120_000u32.to_le_bytes());
    let n_st = encode_ubx_frame(UBX_CLASS_NAV, UBX_ID_NAV_STATUS, &st_p, &mut frame).unwrap();
    let mut st_msg = None;
    for &b in &frame[..n_st] {
        if let Some(m) = parser.feed_byte(b, TimestampUs(700_000)) {
            st_msg = Some(m);
        }
    }
    let st = match st_msg {
        Some(UbxMessage::NavStatus(s)) => s,
        other => panic!("expected NavStatus, got {other:?}"),
    };
    assert_eq!(st.fix_type, 3);
    assert!(st.gps_fix_ok);
    assert_eq!(st.ttff_ms, 28_500);
}

#[test]
fn ubx_rejects_bad_checksum_and_skips_oversized_frames() {
    let mut parser = UbxParser::new();
    let mut frame = [0u8; 200];
    let payload = [0x42u8; 160];
    let n = encode_ubx_frame(UBX_CLASS_NAV, 0x35, &payload, &mut frame).unwrap();
    let mut res = None;
    for &b in &frame[..n] {
        res = parser.feed_byte(b, TimestampUs(10));
    }
    assert!(matches!(
        res,
        Some(UbxMessage::Other {
            msg_class: UBX_CLASS_NAV,
            msg_id: 0x35,
            payload_len: 160
        })
    ));
    assert_eq!(parser.oversized_frames(), 1);

    // 破坏校验和
    let mut bad = encode_cfg_rate_10hz();
    bad[13] ^= 0xFF;
    for &b in &bad {
        assert!(parser.feed_byte(b, TimestampUs(20)).is_none());
    }
    assert_eq!(parser.checksum_errors(), 1);
}

#[test]
fn geo_origin_ned_projection_matches_wgs84() {
    // 原点在北纬 60° (cos 60° = 0.5), 东经 120°, 海拔 100 m
    let origin = GeoOrigin::new(600_000_000, 1_200_000_000, 100_000);
    // 向北 +0.001 deg (~111.319 m), 向东 +0.002 deg (~111.319 m 因为 cos 60° = 0.5), 升高 +25 m (down = -25 m)
    let fix = GnssFix {
        lat_deg_1e7: 600_010_000,
        lon_deg_1e7: 1_200_020_000,
        alt_msl_mm: 125_000,
        ..GnssFix::default()
    };
    let ned = origin.gnss_to_local_ned(&fix);
    assert!((ned[0] - 111.3195).abs() < 0.05, "north={}", ned[0]);
    assert!((ned[1] - 111.3195).abs() < 0.05, "east={}", ned[1]);
    assert!((ned[2] - (-25.0)).abs() < 1e-3, "down={}", ned[2]);

    // 原点自身应映射为 (0, 0, 0)
    let at_origin = GnssFix {
        lat_deg_1e7: origin.lat0_1e7,
        lon_deg_1e7: origin.lon0_1e7,
        alt_msl_mm: origin.alt0_mm,
        ..GnssFix::default()
    };
    assert_eq!(origin.gnss_to_local_ned(&at_origin), [0.0, 0.0, 0.0]);

    // 验证纯 no_std cos_f64 在关键纬度角上的精度（< 1e-12）
    assert!((cos_f64(0.0) - 1.0).abs() < 1e-14);
    assert!((cos_f64(core::f64::consts::FRAC_PI_3) - 0.5).abs() < 1e-14);
    assert!(
        (cos_f64(-core::f64::consts::FRAC_PI_4) - core::f64::consts::FRAC_1_SQRT_2).abs() < 1e-14
    );
    assert!(cos_f64(core::f64::consts::FRAC_PI_2).abs() < 1e-14);
}

#[test]
fn ubx_config_command_encoders_produce_valid_frames() {
    let rate10 = encode_cfg_rate_10hz();
    assert_eq!(&rate10[0..6], &[0xB5, 0x62, 0x06, 0x08, 0x06, 0x00]);
    assert_eq!(u16::from_le_bytes([rate10[6], rate10[7]]), 100);
    assert_eq!(u16::from_le_bytes([rate10[8], rate10[9]]), 1);
    assert_eq!(u16::from_le_bytes([rate10[10], rate10[11]]), 1);
    let (a, b) = ubx_checksum(&rate10[2..12]);
    assert_eq!((rate10[12], rate10[13]), (a, b));

    let msg_pvt = encode_cfg_msg_nav_pvt(1);
    assert_eq!(
        &msg_pvt[0..9],
        &[0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x01]
    );
    let (a2, b2) = ubx_checksum(&msg_pvt[2..9]);
    assert_eq!((msg_pvt[9], msg_pvt[10]), (a2, b2));
}
