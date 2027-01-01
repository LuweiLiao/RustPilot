//! EKF3 确定性回放端到端测试：日志由 `BlackboxStore` 生成。

use rp_ap_compat::{DfRpki, DF_RPKI_BARO, DF_RPKI_GNSS, DF_RPKI_IMU, DF_RPKI_MAG};
use rp_estimator::{Eskf3Core, EskfConfig};
use rp_logger::{BlackboxStore, CoreParams, ImuBatchSampler};
use rp_math::Vec3;

use crate::eskf3::{check, run_eskf3, Eskf3Options};
use crate::reader::parse_dataflash_bin;
use crate::runner::ReplayConfig;

type Store = BlackboxStore<262_144>;

/// 按飞控在线顺序驱动内核：每次调用前写 `RPKI`，IMU 步后写 `RPKO`
fn recorded_flight() -> Vec<u8> {
    let mut bb: Box<Store> = Box::new(Store::new());
    bb.write_boot_header(&CoreParams::default(), "replay test");
    let mut core = Eskf3Core::new(EskfConfig::default());
    let mut gyro_batch: ImuBatchSampler = ImuBatchSampler::gyro(0);
    let mut accel_batch: ImuBatchSampler = ImuBatchSampler::accel(0);

    for step in 1..=400u64 {
        let t = step * 5_000;
        let gyro = [0.05 * (step as f32 * 0.02).sin(), 0.01, 0.1];
        let accel = [0.2, -0.1, -9.81];
        bb.log_imu(t, gyro, accel, 0);
        gyro_batch.push(t, gyro);
        if accel_batch.push(t, accel) {
            assert!(gyro_batch.emit(&mut bb, t));
            assert!(accel_batch.emit(&mut bb, t));
        }

        let imu = DfRpki {
            time_us: t,
            kind: DF_RPKI_IMU,
            instance: 0,
            obs_us: t,
            v: [gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2]],
            r: [0.005, 1.0],
        };
        assert!(bb.log_rpki(&imu));
        core.predict_imu(&crate::eskf3::imu_from(&imu), 0.005);
        bb.log_rpko(&crate::eskf3::snapshot(&core, t, 0));

        // 观测延迟 60 ms 到达
        let obs_us = t.saturating_sub(60_000);
        let delayed = |kind, v, r| DfRpki {
            time_us: t,
            kind,
            instance: 0,
            obs_us,
            v,
            r,
        };
        if step % 20 == 0 {
            let rec = delayed(DF_RPKI_BARO, [1.5, 0.0, 0.0, 0.0, 0.0, 0.0], [0.25, 0.0]);
            bb.log_baro(obs_us, 1.5, 101_307.0, 2500);
            bb.log_rpki(&rec);
            core.fuse_baro_at(rp_bus::TimestampUs(obs_us), 1.5, 0.25);
            bb.log_rpko(&crate::eskf3::snapshot(&core, t, 0));

            let m = [28.0, 0.0, 38.0];
            let rec = delayed(DF_RPKI_MAG, [m[0], m[1], m[2], 0.05, 0.0, 0.0], [0.04, 0.0]);
            bb.log_mag(obs_us, [280, 0, 380]);
            bb.log_rpki(&rec);
            core.fuse_mag_at(rp_bus::TimestampUs(obs_us), m, 0.05, 0.04);
        }
        if step % 40 == 0 {
            bb.log_gps(
                obs_us,
                3,
                14,
                3,
                0.8,
                312_304_160,
                1_214_737_010,
                1_500,
                0.1,
                0.0,
            );
            let rec = delayed(DF_RPKI_GNSS, [0.5, 0.2, -1.5, 0.1, 0.0, 0.0], [1.0, 0.25]);
            bb.log_rpki(&rec);
            core.fuse_gnss_pos_vel_at(
                rp_bus::TimestampUs(obs_us),
                Vec3::new(0.5, 0.2, -1.5),
                Vec3::new(0.1, 0.0, 0.0),
                1.0,
                0.25,
            );
        }
    }
    assert_eq!(bb.ram_dropped_bytes(), 0);
    bb.ram_bytes().to_vec()
}

#[test]
fn rpki_replay_is_bit_exact_and_digest_is_stable() {
    let bin = recorded_flight();
    let log = parse_dataflash_bin(&bin);
    let c = log.counts;
    assert_eq!((c.decode_errors, c.skipped_bytes), (0, 0));
    assert_eq!((c.imu, c.baro, c.mag), (400, 20, 20));
    assert_eq!(c.gps, 10);
    assert_eq!(c.rpki, 400 + 20 + 20 + 10);
    assert_eq!(c.rpko, 420);
    assert_eq!((c.isbh, c.isbd), (12, 24));
    assert!(log.isb_batches.iter().all(|b| b.is_complete()));
    assert_eq!(log.isb_batches[1].x[0], 42); // 0.2 m/s² * 208

    let cfg = ReplayConfig::default();
    let opts = Eskf3Options {
        verify_determinism: true,
        ..Default::default()
    };
    let rep = check(&log, &cfg, &opts).expect("determinism");
    assert!(rep.from_rpki);
    assert_eq!(rep.steps, 450);
    assert_eq!((rep.outputs_checked, rep.outputs_mismatched), (420, 0));
    assert_eq!(rep.digest.len(), 64);

    let pinned = |hash: String| Eskf3Options {
        expect_hash: Some(hash),
        ..Default::default()
    };
    assert!(check(&log, &cfg, &pinned(rep.digest.to_uppercase())).is_ok());
    assert!(check(&log, &cfg, &pinned("0".repeat(64))).is_err());
}

#[test]
fn verify_determinism_fails_when_logged_output_differs() {
    let bin = recorded_flight();
    let mut log = parse_dataflash_bin(&bin);
    for ev in &mut log.events {
        if let crate::log::LogEvent::Rpko(out) = ev {
            out.pos_ned[2] += 0.001;
            break;
        }
    }
    let opts = Eskf3Options {
        verify_determinism: true,
        ..Default::default()
    };
    let err = check(&log, &ReplayConfig::default(), &opts).unwrap_err();
    assert!(err.contains("1 of 420"), "{err}");
}

#[test]
fn sensor_records_replay_deterministically_in_single_and_multi_lane() {
    let mut log = parse_dataflash_bin(&recorded_flight());
    // 去掉 RPKI/RPKO，走由传感器记录合成输入的路径
    log.events.retain(|e| {
        !matches!(
            e,
            crate::log::LogEvent::Rpki(_) | crate::log::LogEvent::Rpko(_)
        )
    });
    log.counts.rpki = 0;

    let cfg = ReplayConfig::default();
    let single = run_eskf3(&log, &cfg, false);
    assert!(!single.from_rpki);
    assert_eq!(single.steps, 450);
    assert_eq!(single, run_eskf3(&log, &cfg, false));
    let multi = run_eskf3(&log, &cfg, true);
    assert_eq!(multi.steps, 450);
    assert_eq!(multi, run_eskf3(&log, &cfg, true));
    assert_eq!(multi.unknown_inputs, 0);
}

#[test]
fn truncated_isb_batch_is_reported_as_decode_error() {
    let mut bb: Box<Store> = Box::new(Store::new());
    bb.write_boot_header(&CoreParams::default(), "");
    let mut sampler: ImuBatchSampler = ImuBatchSampler::gyro(0);
    for i in 0..64u64 {
        sampler.push(i * 125, [0.0; 3]);
    }
    sampler.emit(&mut bb, 10_000);
    let bytes = bb.ram_bytes();
    let log = parse_dataflash_bin(&bytes[..bytes.len() - rp_ap_compat::DF_LEN_ISBD]);
    assert_eq!(log.counts.decode_errors, 1);
    assert!(check(&log, &ReplayConfig::default(), &Eskf3Options::default()).is_err());
}
