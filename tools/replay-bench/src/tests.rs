use rp_ap_compat::{
    df_encode_att, df_encode_parm, df_encode_rcou, DF_HEAD1, DF_HEAD2, DF_MSG_ATT, DF_MSG_FMT,
    DF_MSG_PARM, DF_MSG_RCOU,
};

use crate::log::LogEvent;
use crate::reader::parse_dataflash_bin;
use crate::runner::{run_replay, ReplayConfig};
use crate::test_support::{push_fmt, synthetic_flight_bin};

#[test]
fn test_parse_rp_ap_compat_bin_roundtrip() {
    let mut bin = Vec::new();
    push_fmt(
        &mut bin,
        DF_MSG_FMT,
        89,
        "FMT",
        "BBnNZ",
        "Type,Length,Name,Format,Columns",
    );
    push_fmt(
        &mut bin,
        DF_MSG_PARM,
        31,
        "PARM",
        "QNf",
        "TimeUS,Name,Value",
    );
    push_fmt(
        &mut bin,
        DF_MSG_ATT,
        35,
        "ATT",
        "Qffffff",
        "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
    );
    push_fmt(
        &mut bin,
        DF_MSG_RCOU,
        19,
        "RCOU",
        "QHHHH",
        "TimeUS,C1,C2,C3,C4",
    );

    let mut parm = [0u8; 31];
    df_encode_parm(1000, "COMPASS_DEC", 0.087_266, &mut parm);
    bin.extend_from_slice(&parm);

    let mut att = [0u8; 35];
    df_encode_att(2000, 1.0, 2.5, -1.0, -3.25, 45.0, 44.5, &mut att);
    bin.extend_from_slice(&att);

    let mut rcou = [0u8; 19];
    df_encode_rcou(3000, 1500, 1510, 1490, 1505, &mut rcou);
    bin.extend_from_slice(&rcou);

    let parsed = parse_dataflash_bin(&bin);
    assert_eq!(parsed.counts.fmt, 4);
    assert_eq!(parsed.counts.parm, 1);
    assert_eq!(parsed.counts.att, 1);
    assert_eq!(parsed.counts.skipped_bytes, 0);
    assert!((parsed.params["COMPASS_DEC"] - 0.087_266).abs() < 1e-5);

    let att_ev = parsed
        .events
        .iter()
        .find_map(|e| match *e {
            LogEvent::Att {
                time_us,
                roll_deg,
                pitch_deg,
                yaw_deg,
                ..
            } => Some((time_us, roll_deg, pitch_deg, yaw_deg)),
            _ => None,
        })
        .expect("ATT event missing");
    assert_eq!(att_ev.0, 2000);
    assert!((att_ev.1 - 2.5).abs() < 1e-4);
    assert!((att_ev.2 - (-3.25)).abs() < 1e-4);
    assert!((att_ev.3 - 44.5).abs() < 1e-4);
}

#[test]
fn test_synthetic_flight_bin_replay_achieves_high_eskf_accuracy() {
    let bin = synthetic_flight_bin();

    let parsed = parse_dataflash_bin(&bin);
    assert_eq!(parsed.counts.imu, 1200);
    assert_eq!(parsed.counts.baro, 300);
    assert_eq!(parsed.counts.mag, 300);
    assert_eq!(parsed.counts.att, 300);
    assert_eq!(parsed.counts.xkf1, 300);
    assert_eq!(parsed.counts.skipped_bytes, 0);

    let cfg = ReplayConfig {
        warmup_s: 1.0,
        ..Default::default()
    };
    let report = run_replay(&parsed, &cfg);

    assert!(report.eskf_metrics.att_samples >= 200);
    assert!(report.eskf_metrics.alt_samples >= 200);
    assert!(
        report.eskf_metrics.rmse_roll_deg < 1.0,
        "ESKF roll RMSE too high: {:.3} deg",
        report.eskf_metrics.rmse_roll_deg
    );
    assert!(
        report.eskf_metrics.rmse_pitch_deg < 1.0,
        "ESKF pitch RMSE too high: {:.3} deg",
        report.eskf_metrics.rmse_pitch_deg
    );
    assert!(
        report.eskf_metrics.rmse_yaw_deg < 2.0,
        "ESKF yaw RMSE too high: {:.3} deg",
        report.eskf_metrics.rmse_yaw_deg
    );
    assert!(
        report.eskf_metrics.rmse_alt_m < 0.35,
        "ESKF alt RMSE too high: {:.3} m",
        report.eskf_metrics.rmse_alt_m
    );
    assert!(
        report.comp_metrics.rmse_roll_deg < 2.5 && report.comp_metrics.rmse_pitch_deg < 2.5,
        "ComplementaryEstimator RMSE too high: roll={:.3}, pitch={:.3}",
        report.comp_metrics.rmse_roll_deg,
        report.comp_metrics.rmse_pitch_deg
    );
}

#[test]
fn test_parser_recovers_from_garbage_and_truncated_eof() {
    let mut bin = vec![0x00, 0xFF, 0xA3, 0x11, 0x55]; // 5 字节噪声前缀
    push_fmt(
        &mut bin,
        DF_MSG_PARM,
        31,
        "PARM",
        "QNf",
        "TimeUS,Name,Value",
    );
    let mut parm = [0u8; 31];
    df_encode_parm(500, "INS_GYRO_FILTER", 40.0, &mut parm);
    bin.extend_from_slice(&parm);
    // 截断的半帧尾巴
    bin.extend_from_slice(&[DF_HEAD1, DF_HEAD2, DF_MSG_PARM, 1, 2, 3]);

    let parsed = parse_dataflash_bin(&bin);
    assert_eq!(parsed.counts.parm, 1);
    assert!((parsed.params["INS_GYRO_FILTER"] - 40.0).abs() < 1e-5);
    assert_eq!(parsed.counts.skipped_bytes, 5 + 6);
}

#[test]
fn test_parse_full_rp_ap_compat_standard_stream() {
    use rp_ap_compat::{
        df_encode_baro, df_encode_fmt_spec, df_encode_imu, df_encode_mag, df_encode_msg,
        DF_LEN_ATT, DF_LEN_BARO, DF_LEN_FMT, DF_LEN_IMU, DF_LEN_MAG, DF_LEN_MSG, DF_LEN_PARM,
        DF_STANDARD_FMTS,
    };

    let mut bin = Vec::new();
    for spec in DF_STANDARD_FMTS {
        let mut f = [0u8; DF_LEN_FMT];
        df_encode_fmt_spec(spec, &mut f);
        bin.extend_from_slice(&f);
    }

    let mut parm = [0u8; DF_LEN_PARM];
    df_encode_parm(1_000, "COMPASS_DEC", 0.0, &mut parm);
    bin.extend_from_slice(&parm);

    let mut msg = [0u8; DF_LEN_MSG];
    df_encode_msg(1_500, "RustPilot X7+ ESKF Bench", &mut msg);
    bin.extend_from_slice(&msg);

    // 编码 100 帧标准 rp-ap-compat IMU / BARO / MAG / ATT 流并端到端解析回放
    for k in 1..=100u64 {
        let ts = k * 5_000;
        let mut imu = [0u8; DF_LEN_IMU];
        df_encode_imu(ts, 0.0, 0.0, 0.0, 0.0, 0.0, -9.80665, 0, &mut imu);
        bin.extend_from_slice(&imu);

        if k % 4 == 0 {
            let mut baro = [0u8; DF_LEN_BARO];
            df_encode_baro(ts, 3.5, 101_283.0, 2650, &mut baro);
            bin.extend_from_slice(&baro);

            let mut mag = [0u8; DF_LEN_MAG];
            df_encode_mag(ts, 280, 0, 380, &mut mag);
            bin.extend_from_slice(&mag);

            let mut att = [0u8; DF_LEN_ATT];
            df_encode_att(ts, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, &mut att);
            bin.extend_from_slice(&att);
        }
    }

    let parsed = parse_dataflash_bin(&bin);
    assert_eq!(parsed.counts.fmt, DF_STANDARD_FMTS.len());
    assert_eq!(parsed.counts.imu, 100);
    assert_eq!(parsed.counts.baro, 25);
    assert_eq!(parsed.counts.mag, 25);
    assert_eq!(parsed.counts.att, 25);
    assert_eq!(parsed.counts.skipped_bytes, 0);

    // 验证 BARO 温度 cdegC ('h') 自动换算为 26.50 °C
    let first_baro = parsed
        .events
        .iter()
        .find_map(|e| match *e {
            LogEvent::Baro { alt_m, temp_c, .. } => Some((alt_m, temp_c)),
            _ => None,
        })
        .expect("BARO missing");
    assert!((first_baro.0 - 3.5).abs() < 1e-4);
    assert!((first_baro.1 - 26.5).abs() < 1e-3);

    let report = run_replay(
        &parsed,
        &ReplayConfig {
            warmup_s: 0.1,
            ..Default::default()
        },
    );
    assert!(report.eskf_metrics.rmse_roll_deg < 0.2);
    assert!(report.eskf_metrics.rmse_pitch_deg < 0.2);
    assert!(report.eskf_metrics.rmse_yaw_deg < 0.5);
}
