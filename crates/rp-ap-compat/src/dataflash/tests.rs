//! DataFlash 记录格式与字段编码测试。

use super::{
    df_encode_baro, df_encode_ev, df_encode_gps, df_encode_imu, df_encode_mag, df_encode_mode,
    df_encode_msg, df_encode_vibe, df_encode_xkf1, df_format_total_len, DF_EV_ARMED, DF_HEAD1,
    DF_HEAD2, DF_LEN_BARO, DF_LEN_EV, DF_LEN_GPS, DF_LEN_IMU, DF_LEN_MAG, DF_LEN_MODE, DF_LEN_MSG,
    DF_LEN_VIBE, DF_LEN_XKF1, DF_MSG_BARO, DF_MSG_EV, DF_MSG_GPS, DF_MSG_IMU, DF_MSG_MAG,
    DF_MSG_MODE, DF_MSG_MSG, DF_MSG_VIBE, DF_MSG_XKF1, DF_STANDARD_FMTS,
};

#[test]
fn all_standard_fmt_specs_match_declared_lengths() {
    assert_eq!(DF_STANDARD_FMTS.len(), 13);
    let mut seen = [false; 256];
    for spec in DF_STANDARD_FMTS {
        assert!(
            !seen[spec.msg_type as usize],
            "duplicate DF msg_type {} for {}",
            spec.msg_type, spec.name
        );
        seen[spec.msg_type as usize] = true;
        assert_eq!(
            df_format_total_len(spec.format),
            Some(spec.msg_len as usize),
            "FMT length mismatch for {}",
            spec.name
        );
        assert!(spec.name.len() <= 4);
        assert!(spec.format.len() <= 16);
        assert!(spec.columns.len() <= 64);
        // 列名数量与格式串字段数量一致
        let col_count = spec.columns.split(',').count();
        assert_eq!(
            col_count,
            spec.format.len(),
            "column count mismatch for {}",
            spec.name
        );
    }
}

#[test]
fn extended_records_encode_exact_fields() {
    let mut imu = [0u8; DF_LEN_IMU];
    df_encode_imu(123_456, 0.1, -0.2, 0.3, 0.0, 0.0, -9.81, 2, &mut imu);
    assert_eq!(&imu[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_IMU]);
    assert_eq!(u64::from_le_bytes(imu[3..11].try_into().unwrap()), 123_456);
    assert!((f32::from_le_bytes(imu[11..15].try_into().unwrap()) - 0.1).abs() < 1e-6);
    assert!((f32::from_le_bytes(imu[31..35].try_into().unwrap()) - (-9.81)).abs() < 1e-5);
    assert_eq!(u32::from_le_bytes(imu[35..39].try_into().unwrap()), 2);

    let mut baro = [0u8; DF_LEN_BARO];
    df_encode_baro(200_000, 12.5, 101_325.0, 2650, &mut baro);
    assert_eq!(&baro[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_BARO]);
    assert_eq!(u64::from_le_bytes(baro[3..11].try_into().unwrap()), 200_000);
    assert!((f32::from_le_bytes(baro[11..15].try_into().unwrap()) - 12.5).abs() < 1e-6);
    assert!((f32::from_le_bytes(baro[15..19].try_into().unwrap()) - 101_325.0).abs() < 1e-3);
    assert_eq!(i16::from_le_bytes(baro[19..21].try_into().unwrap()), 2650);

    let mut mag = [0u8; DF_LEN_MAG];
    df_encode_mag(300_000, 210, -45, 420, &mut mag);
    assert_eq!(&mag[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_MAG]);
    assert_eq!(i16::from_le_bytes(mag[11..13].try_into().unwrap()), 210);
    assert_eq!(i16::from_le_bytes(mag[13..15].try_into().unwrap()), -45);
    assert_eq!(i16::from_le_bytes(mag[15..17].try_into().unwrap()), 420);

    let mut msg = [0u8; DF_LEN_MSG];
    df_encode_msg(400_000, "RustPilot X7+ Boot", &mut msg);
    assert_eq!(&msg[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_MSG]);
    assert_eq!(u64::from_le_bytes(msg[3..11].try_into().unwrap()), 400_000);
    assert_eq!(&msg[11..29], b"RustPilot X7+ Boot");
    assert_eq!(msg[29], 0);

    let mut gps = [0u8; DF_LEN_GPS];
    df_encode_gps(
        500_000,
        3,
        15,
        3,
        0.85,
        312_304_160,
        1_214_737_010,
        45_600,
        6.25,
        -0.4,
        &mut gps,
    );
    assert_eq!(&gps[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_GPS]);
    assert_eq!(u64::from_le_bytes(gps[3..11].try_into().unwrap()), 500_000);
    assert_eq!((gps[11], gps[12], gps[13]), (3, 15, 3));
    assert!((f32::from_le_bytes(gps[14..18].try_into().unwrap()) - 0.85).abs() < 1e-6);
    assert_eq!(
        i32::from_le_bytes(gps[18..22].try_into().unwrap()),
        312_304_160
    );
    assert_eq!(
        i32::from_le_bytes(gps[22..26].try_into().unwrap()),
        1_214_737_010
    );
    assert_eq!(i32::from_le_bytes(gps[26..30].try_into().unwrap()), 45_600);
    assert!((f32::from_le_bytes(gps[30..34].try_into().unwrap()) - 6.25).abs() < 1e-6);
    assert!((f32::from_le_bytes(gps[34..38].try_into().unwrap()) - (-0.4)).abs() < 1e-6);

    let mut mode = [0u8; DF_LEN_MODE];
    df_encode_mode(600_000, 5, 1, &mut mode);
    assert_eq!(&mode[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_MODE]);
    assert_eq!(u64::from_le_bytes(mode[3..11].try_into().unwrap()), 600_000);
    assert_eq!((mode[11], mode[12]), (5, 1));

    let mut ev = [0u8; DF_LEN_EV];
    df_encode_ev(700_000, DF_EV_ARMED, &mut ev);
    assert_eq!(&ev[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_EV]);
    assert_eq!(u64::from_le_bytes(ev[3..11].try_into().unwrap()), 700_000);
    assert_eq!(ev[11], DF_EV_ARMED);

    let mut vibe = [0u8; DF_LEN_VIBE];
    df_encode_vibe(800_000, 4.2, 3.8, 6.1, 12, &mut vibe);
    assert_eq!(&vibe[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_VIBE]);
    assert!((f32::from_le_bytes(vibe[11..15].try_into().unwrap()) - 4.2).abs() < 1e-5);
    assert!((f32::from_le_bytes(vibe[19..23].try_into().unwrap()) - 6.1).abs() < 1e-5);
    assert_eq!(u32::from_le_bytes(vibe[23..27].try_into().unwrap()), 12);

    let mut xkf1 = [0u8; DF_LEN_XKF1];
    df_encode_xkf1(900_000, 1.5, -2.5, 180.0, 3.0, -1.2, 0.25, &mut xkf1);
    assert_eq!(&xkf1[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_XKF1]);
    assert!((f32::from_le_bytes(xkf1[11..15].try_into().unwrap()) - 1.5).abs() < 1e-6);
    assert!((f32::from_le_bytes(xkf1[19..23].try_into().unwrap()) - 180.0).abs() < 1e-5);
    assert!((f32::from_le_bytes(xkf1[31..35].try_into().unwrap()) - 0.25).abs() < 1e-6);
}

#[test]
fn extended_fmt_specs_are_consistent_and_do_not_collide() {
    let mut seen = [false; 256];
    for spec in DF_STANDARD_FMTS.iter().chain(super::DF_EXTENDED_FMTS) {
        assert!(!seen[spec.msg_type as usize], "duplicate {}", spec.name);
        seen[spec.msg_type as usize] = true;
        assert_eq!(
            df_format_total_len(spec.format),
            Some(spec.msg_len as usize),
            "FMT length mismatch for {}",
            spec.name
        );
        assert!(spec.format.len() <= 16 && spec.columns.len() <= 64);
        assert_eq!(spec.columns.split(',').count(), spec.format.len());
    }
}

#[test]
fn isb_and_replay_records_place_fields_at_fmt_offsets() {
    let mut isbh = [0u8; super::DF_LEN_ISBH];
    super::df_encode_isbh(
        &super::DfIsbh {
            time_us: 10,
            batch_seq: 0x0201,
            sensor_type: super::DF_ISB_TYPE_GYRO,
            instance: 2,
            mul: 938,
            sample_count: 64,
            sample_us: 5,
            sample_rate_hz: 8000.0,
        },
        &mut isbh,
    );
    assert_eq!(&isbh[11..15], &[0x01, 0x02, 1, 2]);
    assert_eq!(u16::from_le_bytes(isbh[15..17].try_into().unwrap()), 938);
    assert_eq!(u64::from_le_bytes(isbh[19..27].try_into().unwrap()), 5);

    let mut isbd = [0xFFu8; super::DF_LEN_ISBD];
    super::df_encode_isbd(11, 7, 1, [&[1, -2], &[3], &[-32768]], &mut isbd);
    assert_eq!(&isbd[11..17], &[7, 0, 1, 0, 1, 0]);
    assert_eq!(i16::from_le_bytes(isbd[17..19].try_into().unwrap()), -2);
    assert_eq!(i16::from_le_bytes(isbd[19..21].try_into().unwrap()), 0);
    assert_eq!(i16::from_le_bytes(isbd[79..81].try_into().unwrap()), 3);
    assert_eq!(
        i16::from_le_bytes(isbd[143..145].try_into().unwrap()),
        -32768
    );

    let mut rpko = [0u8; super::DF_LEN_RPKO];
    let rec = super::DfRpko {
        time_us: 12,
        lane: 1,
        terrain_m: 4.5,
        ..Default::default()
    };
    super::df_encode_rpko(&rec, &mut rpko);
    assert_eq!(rpko[11], 1);
    assert_eq!(f32::from_le_bytes(rpko[56..60].try_into().unwrap()), 4.5);
}
