//! 标定套件单元测试。

use super::accel::STANDARD_GRAVITY_F64;
use super::test_support::*;
use super::*;

#[test]
fn sensor_calibration_data_hot_path_transforms() {
    let cal = SensorCalibrationData {
        gyro_offset_rad_s: [0.01, -0.02, 0.03],
        accel_offset_mps2: [0.45, -0.32, 0.61],
        accel_scale: [1.03, 0.97, 1.02],
        mag_offset_mgauss: [-180.0, 240.0, -110.0],
        mag_diag: [1.12, 0.91, 1.05],
    };

    let g = cal.apply_gyro([0.01, -0.02, 0.03]);
    assert!(g[0].abs() < 1e-6 && g[1].abs() < 1e-6 && g[2].abs() < 1e-6);

    let a = cal.apply_accel([0.45, -0.32, -9.80665 / 1.02 + 0.61]);
    assert!(a[0].abs() < 1e-5);
    assert!(a[1].abs() < 1e-5);
    assert!((a[2] + 9.80665).abs() < 1e-4);

    let m_mg = cal.apply_mag_mgauss([300.0 - 180.0, 100.0 + 240.0, -200.0 - 110.0]);
    assert!((m_mg[0] - 300.0 * 1.12).abs() < 1e-3);
    assert!((m_mg[1] - 100.0 * 0.91).abs() < 1e-3);
    assert!((m_mg[2] + 200.0 * 1.05).abs() < 1e-3);

    // mG -> uT: 1 mG = 0.1 uT
    let m_ut = cal.apply_mag_ut([30.0 - 18.0, 10.0 + 24.0, -20.0 - 11.0]);
    assert!((m_ut[0] - m_mg[0] * 0.1).abs() < 1e-4);
    assert!((m_ut[1] - m_mg[1] * 0.1).abs() < 1e-4);
    assert!((m_ut[2] - m_mg[2] * 0.1).abs() < 1e-4);
}

#[test]
fn gyro_calibrator_converges_and_rejects_motion_cleanly() {
    let mut cal = GyroCalibrator::new();
    let true_bias = [0.015f32, -0.023, 0.008];
    let gravity = [0.0f32, 0.0, -STANDARD_GRAVITY_MPS2];

    assert_eq!(cal.push_sample(true_bias, gravity), GyroCalStatus::Idle);

    cal.start(200, 0.05);
    assert!(cal.is_active());

    let mut rng = TestRng::new(0x1234_5678);

    // 先喂 50 拍静止带噪数据
    for _ in 0..50 {
        let g = [
            true_bias[0] + rng.next_f32() * 0.003,
            true_bias[1] + rng.next_f32() * 0.003,
            true_bias[2] + rng.next_f32() * 0.003,
        ];
        let a = [
            gravity[0] + rng.next_f32() * 0.03,
            gravity[1] + rng.next_f32() * 0.03,
            gravity[2] + rng.next_f32() * 0.03,
        ];
        assert!(matches!(
            cal.push_sample(g, a),
            GyroCalStatus::Collecting { .. }
        ));
    }
    assert_eq!(cal.sample_count(), 50);

    // 模拟触碰机体：陀螺突跳 0.25 rad/s，必须触发 MovedRetry 并清零累加器
    let status_bump = cal.push_sample([true_bias[0] + 0.25, true_bias[1], true_bias[2]], gravity);
    assert_eq!(status_bump, GyroCalStatus::MovedRetry);
    assert_eq!(cal.sample_count(), 0);
    assert_eq!(cal.retry_count(), 1);

    // 再喂 20 拍后模拟加速度敲击（> 0.8 m/s²）
    for _ in 0..20 {
        let _ = cal.push_sample(true_bias, gravity);
    }
    let status_tap = cal.push_sample(true_bias, [1.5, 0.0, -STANDARD_GRAVITY_MPS2]);
    assert_eq!(status_tap, GyroCalStatus::MovedRetry);
    assert_eq!(cal.sample_count(), 0);
    assert_eq!(cal.retry_count(), 2);

    // 重新静止采集 200 拍直至完成，检查估计零偏精确收敛且无残留污染
    let mut final_bias = None;
    for step in 0..200 {
        let g = [
            true_bias[0] + rng.next_f32() * 0.002,
            true_bias[1] + rng.next_f32() * 0.002,
            true_bias[2] + rng.next_f32() * 0.002,
        ];
        let a = [
            gravity[0] + rng.next_f32() * 0.02,
            gravity[1] + rng.next_f32() * 0.02,
            gravity[2] + rng.next_f32() * 0.02,
        ];
        match cal.push_sample(g, a) {
            GyroCalStatus::Collecting { progress_pct } => {
                assert!(step < 199);
                assert!(progress_pct <= 99);
            }
            GyroCalStatus::Done(bias) => {
                assert_eq!(step, 199);
                final_bias = Some(bias);
            }
            other => panic!("unexpected status at step {}: {:?}", step, other),
        }
    }

    let est = final_bias.expect("gyro calibration must finish");
    assert!(!cal.is_active());
    for i in 0..3 {
        assert!(
            (est[i] - true_bias[i]).abs() < 0.001,
            "axis {} bias mismatch: est={} true={}",
            i,
            est[i],
            true_bias[i]
        );
    }
}

#[test]
fn accel_calibrator_recovers_offset_and_scale_with_5deg_tilt() {
    let true_ofs = [0.45f64, -0.32, 0.61];
    let true_scale = [1.03f64, 0.97, 1.02];
    let g = STANDARD_GRAVITY_F64;

    // 6 个标准面，每一面均施加约 5° 的真实放置倾角误差
    let faces = [
        (AccelFace::Level, [0.0, 0.0, -g], (4.0, -3.0, 0.0)), // 5.0 deg tilt
        (AccelFace::Back, [0.0, 0.0, g], (-3.0, 4.0, 0.0)),
        (AccelFace::Left, [0.0, g, 0.0], (3.5, 0.0, 3.6)),
        (AccelFace::Right, [0.0, -g, 0.0], (-4.0, 0.0, 3.0)),
        (AccelFace::NoseDown, [-g, 0.0, 0.0], (0.0, 4.0, -3.0)),
        (AccelFace::NoseUp, [g, 0.0, 0.0], (0.0, -3.5, 3.6)),
    ];

    let mut cal = AccelCalibrator::new().with_samples_per_face(64);
    cal.start();
    let mut rng = TestRng::new(0xABCD_EF01);

    for (face, ideal_vec, (rx, ry, rz)) in faces {
        let tilted_true = rotate_xyz(ideal_vec, rx, ry, rz);
        // 前向模型：a_cal = (raw - ofs) * scale => raw = a_true / scale + ofs
        let raw_base = [
            (tilted_true[0] / true_scale[0] + true_ofs[0]) as f32,
            (tilted_true[1] / true_scale[1] + true_ofs[1]) as f32,
            (tilted_true[2] / true_scale[2] + true_ofs[2]) as f32,
        ];

        // 先注入 10 拍后再故意晃动一次，确认静止检测会重置并需要重新采满 64 拍
        for _ in 0..10 {
            assert!(!cal.capture_face_sample(face, raw_base));
        }
        assert!(!cal.capture_face_sample(face, [raw_base[0] + 2.0, raw_base[1], raw_base[2]]));

        let mut done = false;
        for s in 0..64 {
            let noisy = [
                raw_base[0] + rng.next_f32() * 0.015,
                raw_base[1] + rng.next_f32() * 0.015,
                raw_base[2] + rng.next_f32() * 0.015,
            ];
            done = cal.capture_face_sample(face, noisy);
            if s < 63 {
                assert!(!done);
            }
        }
        assert!(done, "face {:?} should finish on 64th still sample", face);
    }

    assert!(cal.all_faces_captured());
    let res = cal.solve().expect("6-face accel solve should succeed");
    assert!(
        res.rms_error_mps2 < 0.02,
        "RMS too high: {}",
        res.rms_error_mps2
    );
    for i in 0..3 {
        assert!(
            (res.offset_mps2[i] as f64 - true_ofs[i]).abs() < 0.02,
            "accel offset[{}] mismatch: est={} true={}",
            i,
            res.offset_mps2[i],
            true_ofs[i]
        );
        assert!(
            (res.scale[i] as f64 - true_scale[i]).abs() < 0.005,
            "accel scale[{}] mismatch: est={} true={}",
            i,
            res.scale[i],
            true_scale[i]
        );
    }

    // 同时验证无噪 5° 倾角 record_face_average 达到近乎机器精度
    let mut quick = AccelCalibrator::new();
    for (face, ideal_vec, (rx, ry, rz)) in faces {
        let tilted_true = rotate_xyz(ideal_vec, rx, ry, rz);
        quick.record_face_average(
            face,
            [
                (tilted_true[0] / true_scale[0] + true_ofs[0]) as f32,
                (tilted_true[1] / true_scale[1] + true_ofs[1]) as f32,
                (tilted_true[2] / true_scale[2] + true_ofs[2]) as f32,
            ],
        );
    }
    let qres = quick.solve().expect("noiseless solve must succeed");
    assert!(qres.rms_error_mps2 < 1e-4);
    for i in 0..3 {
        assert!((qres.offset_mps2[i] as f64 - true_ofs[i]).abs() < 1e-4);
        assert!((qres.scale[i] as f64 - true_scale[i]).abs() < 1e-4);
    }
}

#[test]
fn accel_calibrator_rejects_missing_face_and_extreme_scale() {
    let mut cal = AccelCalibrator::new();
    cal.start();
    cal.record_face_average(AccelFace::Level, [0.0, 0.0, -STANDARD_GRAVITY_MPS2]);
    assert_eq!(cal.solve(), Err(CalError::MissingFace));

    // 构造极端比例（0.5，超出 [0.75..1.25]）
    let g = STANDARD_GRAVITY_MPS2;
    cal.record_face_average(AccelFace::Level, [0.0, 0.0, -g / 0.5]);
    cal.record_face_average(AccelFace::Back, [0.0, 0.0, g / 0.5]);
    cal.record_face_average(AccelFace::Left, [0.0, g, 0.0]);
    cal.record_face_average(AccelFace::Right, [0.0, -g, 0.0]);
    cal.record_face_average(AccelFace::NoseDown, [-g, 0.0, 0.0]);
    cal.record_face_average(AccelFace::NoseUp, [g, 0.0, 0.0]);
    assert_eq!(cal.solve(), Err(CalError::ScaleOutOfRange));
}

#[test]
fn mag_calibrator_recovers_hard_and_soft_iron_on_8_octant_noisy_points() {
    let true_ofs = [-180.0f64, 240.0, -110.0];
    let true_diag = [1.12f64, 0.91, 1.05];
    let true_field = 500.0f64;

    let mut cal = MagCalibrator::new();
    cal.start();
    assert!(cal.is_active());

    let mut rng = TestRng::new(0x55AA_33CC);

    // 生成 96 个 Fibonacci 球面均匀点（覆盖全部 8 卦限）+ 测量噪声（±1.2 mG）
    let golden_angle = core::f64::consts::PI * (3.0 - libm::sqrt(5.0));
    let mut accepted = 0usize;
    for i in 0..96 {
        let y = 1.0 - (2.0 * (i as f64) + 1.0) / 96.0;
        let r = libm::sqrt((1.0 - y * y).max(0.0));
        let theta = golden_angle * (i as f64);
        let ux = libm::cos(theta) * r;
        let uy = y;
        let uz = libm::sin(theta) * r;

        // raw = (true_field * u) / true_diag + true_ofs + noise
        let raw = [
            (true_field * ux / true_diag[0] + true_ofs[0]) as f32 + rng.next_f32() * 1.2,
            (true_field * uy / true_diag[1] + true_ofs[1]) as f32 + rng.next_f32() * 1.2,
            (true_field * uz / true_diag[2] + true_ofs[2]) as f32 + rng.next_f32() * 1.2,
        ];
        if cal.push_sample(raw) {
            accepted += 1;
        }
        // 验证重复原地抖动点被最小间距门控过滤
        let dup = [raw[0] + 1.0, raw[1] - 1.0, raw[2] + 0.5];
        assert!(!cal.push_sample(dup));
    }

    assert_eq!(accepted, 96);
    assert_eq!(cal.sample_count(), 96);
    assert_eq!(cal.octant_mask(), 0xFF, "all 8 octants must be covered");
    assert!(
        cal.completion_pct() >= 90,
        "expected high completion_pct, got {}",
        cal.completion_pct()
    );
    assert!(cal.completion_mask().iter().any(|&b| b != 0));

    // 1) 无参考地磁场求解：验证硬铁偏移、对角软铁比值及 fitness < 2 mG
    let res = cal.solve().expect("mag calibration must converge");
    assert!(
        res.fitness_mgauss < 2.0,
        "mag fitness too high: {} mG",
        res.fitness_mgauss
    );
    for (i, (&est, &truth)) in res.offset_mgauss.iter().zip(true_ofs.iter()).enumerate() {
        assert!(
            (est as f64 - truth).abs() < 2.0,
            "mag offset[{}] mismatch: est={} true={}",
            i,
            est,
            truth
        );
    }
    // 比例关系（无参考磁场时对角软铁相差一个全局标量因子）
    let ratio_xy_est = (res.diag[0] / res.diag[1]) as f64;
    let ratio_zy_est = (res.diag[2] / res.diag[1]) as f64;
    assert!((ratio_xy_est - true_diag[0] / true_diag[1]).abs() < 0.01);
    assert!((ratio_zy_est - true_diag[2] / true_diag[1]).abs() < 0.01);

    // 2) 带参考地磁场（500 mG）求解：精确恢复三轴绝对对角软铁 [1.12, 0.91, 1.05]
    let ref_res = cal
        .solve_with_reference_field(true_field as f32)
        .expect("mag calibration with ref field must converge");
    assert!(ref_res.fitness_mgauss < 2.0);
    for (i, (&est, &truth)) in ref_res.diag.iter().zip(true_diag.iter()).enumerate() {
        assert!(
            (est as f64 - truth).abs() < 0.01,
            "mag diag[{}] mismatch: est={} true={}",
            i,
            est,
            truth
        );
    }

    // 3) 验证补偿后的 SensorCalibrationData 对原始点重建出近似恒定球面模长
    let mut sdata = SensorCalibrationData::default();
    sdata.apply_mag_result(ref_res);
    let probe_raw = [
        (true_field / true_diag[0] + true_ofs[0]) as f32,
        true_ofs[1] as f32,
        true_ofs[2] as f32,
    ];
    let cal_probe = sdata.apply_mag_mgauss(probe_raw);
    let probe_norm = libm::sqrtf(
        cal_probe[0] * cal_probe[0] + cal_probe[1] * cal_probe[1] + cal_probe[2] * cal_probe[2],
    );
    assert!((probe_norm - true_field as f32).abs() < 3.0);
}

#[test]
fn mag_calibrator_rejects_under_covered_samples() {
    let mut cal = MagCalibrator::new();
    cal.start();
    // 仅在单一卦限喂入点
    for i in 0..10 {
        let v = 100.0 + (i as f32) * 45.0;
        cal.push_sample([v, v, v]);
    }
    assert_eq!(cal.solve(), Err(CalError::InsufficientSamples));
}
