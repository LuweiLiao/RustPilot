//! 单条消息的线缆长度与编解码往返测试。

use super::super::{
    decode_autopilot_version, decode_ekf_status_report, decode_global_position_int,
    decode_gps_raw_int, decode_mag_cal_progress, decode_mag_cal_report, decode_power_status,
    decode_rc_channels, decode_vfr_hud, encode_autopilot_version, encode_ekf_status_report,
    encode_global_position_int, encode_gps_raw_int, encode_mag_cal_progress, encode_mag_cal_report,
    encode_power_status, encode_rc_channels, encode_vfr_hud, AutopilotVersion, EkfStatusReport,
    GlobalPositionInt, GpsRawInt, MagCalProgress, MagCalReport, PowerStatus, RcChannels, VfrHud,
    CRC_EXTRA_AUTOPILOT_VERSION, CRC_EXTRA_EKF_STATUS_REPORT, CRC_EXTRA_GLOBAL_POSITION_INT,
    CRC_EXTRA_GPS_RAW_INT, CRC_EXTRA_MAG_CAL_PROGRESS, CRC_EXTRA_MAG_CAL_REPORT,
    CRC_EXTRA_POWER_STATUS, CRC_EXTRA_RC_CHANNELS, CRC_EXTRA_VFR_HUD, EKF_ATTITUDE,
    EKF_POS_HORIZ_ABS, EKF_POS_VERT_ABS, EKF_PRED_POS_HORIZ_ABS, EKF_VELOCITY_HORIZ,
    EKF_VELOCITY_VERT, GPS_FIX_TYPE_3D_FIX, MAG_CAL_RUNNING_STEP_ONE, MAG_CAL_SUCCESS,
    MAV_POWER_STATUS_BRICK_VALID, MAV_POWER_STATUS_USB_CONNECTED, MSG_ID_AUTOPILOT_VERSION,
    MSG_ID_EKF_STATUS_REPORT, MSG_ID_GLOBAL_POSITION_INT, MSG_ID_GPS_RAW_INT,
    MSG_ID_MAG_CAL_PROGRESS, MSG_ID_MAG_CAL_REPORT, MSG_ID_POWER_STATUS, MSG_ID_RC_CHANNELS,
    MSG_ID_VFR_HUD,
};
use super::assert_valid_frame;

#[test]
fn telemetry_messages_encode_wire_length_and_roundtrip() {
    let mut buf = [0u8; 128];

    // 1. AUTOPILOT_VERSION (78B full with uid2 non-zero, <= 60B when uid2 zero)
    let mut ver = AutopilotVersion::rustpilot(4, 5, 1, 0x3162, 0x004B, 0x1122_3344_5566_7788);
    ver.uid2[17] = 0xAA;
    let n = encode_autopilot_version(1, 1, 0, &ver, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_AUTOPILOT_VERSION,
        CRC_EXTRA_AUTOPILOT_VERSION,
    );
    assert_eq!(buf[1], 78);
    assert_eq!(decode_autopilot_version(&buf[..n]).unwrap(), ver);

    ver.uid2 = [0u8; 18];
    let n_base = encode_autopilot_version(1, 1, 1, &ver, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n_base],
        MSG_ID_AUTOPILOT_VERSION,
        CRC_EXTRA_AUTOPILOT_VERSION,
    );
    assert!(buf[1] <= 60);
    assert_eq!(decode_autopilot_version(&buf[..n_base]).unwrap(), ver);

    // 2. GLOBAL_POSITION_INT (28B)
    let pos = GlobalPositionInt {
        time_boot_ms: 42_000,
        lat: 312_304_160,
        lon: 1_214_737_010,
        alt: 55_200,
        relative_alt: 12_300,
        vx: 450,
        vy: -120,
        vz: -35,
        hdg: 18_450,
    };
    let n = encode_global_position_int(1, 1, 2, &pos, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_GLOBAL_POSITION_INT,
        CRC_EXTRA_GLOBAL_POSITION_INT,
    );
    assert_eq!(buf[1], 28);
    assert_eq!(decode_global_position_int(&buf[..n]).unwrap(), pos);

    // 3. VFR_HUD (20B)
    let hud = VfrHud {
        airspeed: 12.5,
        groundspeed: 11.2,
        alt: 48.7,
        climb: 1.35,
        heading: 270,
        throttle: 62,
    };
    let n = encode_vfr_hud(1, 1, 3, &hud, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_VFR_HUD, CRC_EXTRA_VFR_HUD);
    assert_eq!(buf[1], 19); // throttle=62 -> [62, 0] -> high byte trimmed to 19B
    assert_eq!(decode_vfr_hud(&buf[..n]).unwrap(), hud);

    let hud_full = VfrHud {
        throttle: 0x0102,
        ..hud
    };
    let n = encode_vfr_hud(1, 1, 4, &hud_full, &mut buf).unwrap();
    assert_eq!(buf[1], 20);
    assert_eq!(decode_vfr_hud(&buf[..n]).unwrap(), hud_full);

    // 4. GPS_RAW_INT (30B)
    let gps = GpsRawInt {
        time_usec: 987_654_321,
        lat: 399_042_000,
        lon: 1_164_074_000,
        alt: 43_000,
        eph: 95,
        epv: 130,
        vel: 512,
        cog: 9000,
        fix_type: GPS_FIX_TYPE_3D_FIX,
        satellites_visible: 16,
    };
    let n = encode_gps_raw_int(1, 1, 5, &gps, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_GPS_RAW_INT, CRC_EXTRA_GPS_RAW_INT);
    assert_eq!(buf[1], 30);
    assert_eq!(decode_gps_raw_int(&buf[..n]).unwrap(), gps);

    // 5. RC_CHANNELS (42B)
    let mut chan_raw = [1500u16; 18];
    chan_raw[0] = 1520;
    chan_raw[2] = 1100;
    chan_raw[17] = u16::MAX;
    let rc = RcChannels {
        time_boot_ms: 12_345,
        chan_raw,
        chancount: 16,
        rssi: 94,
    };
    let n = encode_rc_channels(1, 1, 6, &rc, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_RC_CHANNELS, CRC_EXTRA_RC_CHANNELS);
    assert_eq!(buf[1], 42);
    assert_eq!(decode_rc_channels(&buf[..n]).unwrap(), rc);

    // 6. EKF_STATUS_REPORT (22B)
    let ekf = EkfStatusReport {
        velocity_variance: 0.12,
        pos_horiz_variance: 0.25,
        pos_vert_variance: 0.18,
        compass_variance: 0.09,
        terrain_alt_variance: 0.05,
        flags: EKF_ATTITUDE
            | EKF_VELOCITY_HORIZ
            | EKF_VELOCITY_VERT
            | EKF_POS_HORIZ_ABS
            | EKF_POS_VERT_ABS
            | EKF_PRED_POS_HORIZ_ABS,
    };
    let n = encode_ekf_status_report(1, 1, 7, &ekf, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_EKF_STATUS_REPORT,
        CRC_EXTRA_EKF_STATUS_REPORT,
    );
    assert_eq!(buf[1], 22);
    assert_eq!(decode_ekf_status_report(&buf[..n]).unwrap(), ekf);
}

#[test]
fn v04_power_status_and_mag_cal_messages_roundtrip_and_zero_trim() {
    let mut buf = [0u8; 128];

    // 1. POWER_STATUS (msg 125, CRC_EXTRA=203, 6B)
    let pwr = PowerStatus {
        vcc_mv: 5012,
        vservo_mv: 5120,
        flags: MAV_POWER_STATUS_BRICK_VALID | MAV_POWER_STATUS_USB_CONNECTED,
    };
    let n = encode_power_status(1, 1, 1, &pwr, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_POWER_STATUS, CRC_EXTRA_POWER_STATUS);
    assert_eq!(buf[1], 5); // flags=0x0005 -> high byte 0x00 trimmed
    assert_eq!(decode_power_status(&buf[..n]).unwrap(), pwr);

    let pwr_full = PowerStatus {
        flags: 0x0105,
        ..pwr
    };
    let n = encode_power_status(1, 1, 2, &pwr_full, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_POWER_STATUS, CRC_EXTRA_POWER_STATUS);
    assert_eq!(buf[1], 6);
    assert_eq!(decode_power_status(&buf[..n]).unwrap(), pwr_full);

    // 损坏 CRC 必须拒绝
    buf[n - 1] ^= 0xFF;
    assert!(decode_power_status(&buf[..n]).is_none());

    // 2. MAG_CAL_PROGRESS (msg 191, CRC_EXTRA=92, 27B)
    let prog = MagCalProgress {
        direction_x: 0.25,
        direction_y: -0.5,
        direction_z: 0.829,
        compass_id: 0,
        cal_mask: 0x01,
        cal_status: MAG_CAL_RUNNING_STEP_ONE,
        attempt: 1,
        completion_pct: 64,
        completion_mask: [0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE0, 0xC0, 0x80, 0x01, 0x55],
    };
    let n = encode_mag_cal_progress(1, 1, 3, &prog, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_MAG_CAL_PROGRESS,
        CRC_EXTRA_MAG_CAL_PROGRESS,
    );
    assert_eq!(buf[1], 27);
    assert_eq!(decode_mag_cal_progress(&buf[..n]).unwrap(), prog);

    // 尾部 completion_mask 全零时应正确尾零截断并完整解码
    let prog_trimmed = MagCalProgress {
        completion_mask: [0u8; 10],
        ..prog
    };
    let n = encode_mag_cal_progress(1, 1, 4, &prog_trimmed, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_MAG_CAL_PROGRESS,
        CRC_EXTRA_MAG_CAL_PROGRESS,
    );
    assert_eq!(buf[1], 17);
    assert_eq!(decode_mag_cal_progress(&buf[..n]).unwrap(), prog_trimmed);

    // 3. MAG_CAL_REPORT (msg 192, CRC_EXTRA=36, 44B base)
    let rep = MagCalReport {
        fitness: 14.75,
        ofs_x: 120.5,
        ofs_y: -64.25,
        ofs_z: 240.0,
        diag_x: 1.02,
        diag_y: 0.98,
        diag_z: 1.01,
        offdiag_x: 0.005,
        offdiag_y: -0.003,
        offdiag_z: 0.002,
        compass_id: 0,
        cal_mask: 0x01,
        cal_status: MAG_CAL_SUCCESS,
        autosaved: 1,
    };
    let n = encode_mag_cal_report(1, 1, 5, &rep, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_MAG_CAL_REPORT, CRC_EXTRA_MAG_CAL_REPORT);
    assert_eq!(buf[1], 44);
    assert_eq!(decode_mag_cal_report(&buf[..n]).unwrap(), rep);

    // autosaved == 0 时尾零截断至 43B 并完整解码
    let rep_manual = MagCalReport {
        autosaved: 0,
        ..rep
    };
    let n = encode_mag_cal_report(1, 1, 6, &rep_manual, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_MAG_CAL_REPORT, CRC_EXTRA_MAG_CAL_REPORT);
    assert_eq!(buf[1], 43);
    assert_eq!(decode_mag_cal_report(&buf[..n]).unwrap(), rep_manual);
}
