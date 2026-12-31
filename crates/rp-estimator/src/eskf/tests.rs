//! ESKF 单元测试。

use super::math::{exp_so3, mat3_mul, quat_to_dcm, skew3};
use super::*;
use rp_math::wrap_pi;

const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

#[test]
fn test_1_large_initial_attitude_error_converges_under_gravity() {
    let mut eskf = EskfCore::new(EskfConfig::default());
    // 初始大姿态角误差：Roll = +30°, Pitch = -25°
    eskf.set_initial_euler(EulerRpy {
        roll: 30.0 * DEG2RAD,
        pitch: -25.0 * DEG2RAD,
        yaw: 0.4,
    });

    let dt = 0.005; // 200 Hz
    let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
    let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

    for _ in 0..600 {
        eskf.predict_imu(dt, gyro, accel);
    }

    let rpy = eskf.euler();
    let roll_err_deg = libm::fabsf(rpy.roll) * RAD2DEG;
    let pitch_err_deg = libm::fabsf(rpy.pitch) * RAD2DEG;
    assert!(
        roll_err_deg < 0.5,
        "roll error too large after gravity convergence: {roll_err_deg:.3} deg"
    );
    assert!(
        pitch_err_deg < 0.5,
        "pitch error too large after gravity convergence: {pitch_err_deg:.3} deg"
    );
}

#[test]
fn test_2_baro_step_convergence_and_outlier_rejection() {
    let mut eskf = EskfCore::new(EskfConfig::default());
    let dt = 0.005; // 200 Hz IMU, 50 Hz Baro
    let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
    let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

    // 先在 0 m 高度稳定锁定
    for step in 0..400 {
        eskf.predict_imu(dt, gyro, accel);
        if step % 4 == 0 {
            let st = eskf.fuse_baro(0.0, 0.25);
            assert!(
                st.is_accepted(),
                "baseline baro rejected at step {step}: {st:?}"
            );
        }
    }
    assert!(libm::fabsf(eskf.altitude_m()) < 0.1);

    // 注入单帧 +80m 剧烈野值 -> 必须被新息门限拒绝，高度不受污染
    let spike = eskf.fuse_baro(80.0, 0.25);
    assert!(
        matches!(spike, FusionStatus::RejectedInnovation { .. }),
        "expected baro outlier rejection, got {spike:?}"
    );
    assert!(
        libm::fabsf(eskf.altitude_m()) < 0.1,
        "outlier corrupted altitude: {}",
        eskf.altitude_m()
    );

    // 施加真实持续高度阶跃至 +12.0 m（持续 4 秒）-> 必须平滑重锁定并收敛
    for step in 0..800 {
        eskf.predict_imu(dt, gyro, accel);
        if step % 4 == 0 {
            let _ = eskf.fuse_baro(12.0, 0.25);
        }
    }
    let alt_err = libm::fabsf(eskf.altitude_m() - 12.0);
    assert!(
        alt_err < 0.25,
        "baro step failed to converge: alt={} (err={alt_err})",
        eskf.altitude_m()
    );

    // 验证加计 Z 零偏跟踪：向加计 Z 注入 +0.35 m/s² 恒定零偏同时维持真实高度 12.0 m
    let biased_accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS + 0.35);
    for step in 0..2000 {
        eskf.predict_imu(dt, gyro, biased_accel);
        if step % 4 == 0 {
            let _ = eskf.fuse_baro(12.0, 0.25);
        }
    }
    let baz_err = libm::fabsf(eskf.accel_bias().z() - 0.35);
    assert!(
        baz_err < 0.12,
        "accel z bias did not track: ba_z={}",
        eskf.accel_bias().z()
    );
}

#[test]
fn test_3_mag_heading_convergence_and_interference_gate() {
    let mut eskf = EskfCore::new(EskfConfig::default());
    let true_yaw = 65.0 * DEG2RAD;
    let declination = 5.0 * DEG2RAD;
    let true_att: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
        roll: 0.0,
        pitch: 0.0,
        yaw: true_yaw,
    });

    // 真实地磁场（水平 28 uT 偏东 5°，垂直向下 38 uT）
    let (sd, cd) = libm::sincosf(declination);
    let mag_ned: Vec3<WorldNed, rp_math::Dimensionless> = Vec3::new(28.0 * cd, 28.0 * sd, 38.0);
    let mag_body = true_att.inverse().transform(mag_ned).raw;

    let dt = 0.005;
    let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
    let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

    for step in 0..600 {
        eskf.predict_imu(dt, gyro, accel);
        if step % 4 == 0 {
            let st = eskf.fuse_mag(mag_body, declination, 0.04);
            assert!(
                st.is_accepted(),
                "valid mag rejected at step {step}: {st:?}"
            );
        }
    }

    let rpy = eskf.euler();
    let yaw_err_deg = libm::fabsf(wrap_pi(rpy.yaw - true_yaw)) * RAD2DEG;
    assert!(
        yaw_err_deg < 1.0,
        "mag yaw did not converge: est={} deg, true=65 deg",
        rpy.yaw * RAD2DEG
    );
    assert!(libm::fabsf(rpy.roll) * RAD2DEG < 0.2);
    assert!(libm::fabsf(rpy.pitch) * RAD2DEG < 0.2);

    // 注入强铁磁干扰（模长 ~158 uT）-> 必须被磁干扰门限拒绝且不破坏航向
    let disturbed = eskf.fuse_mag([120.0, -90.0, 50.0], declination, 0.04);
    assert!(
        matches!(disturbed, FusionStatus::RejectedMagneticDisturbance { .. }),
        "expected magnetic disturbance rejection, got {disturbed:?}"
    );
    let yaw_after_deg = libm::fabsf(wrap_pi(eskf.euler().yaw - true_yaw)) * RAD2DEG;
    assert!(yaw_after_deg < 1.0);
}

#[test]
fn test_5_gnss_pos_vel_fusion_convergence_and_outlier_guard() {
    let mut eskf = EskfCore::new(EskfConfig::default());
    let dt = 0.005; // 200 Hz IMU, 10 Hz GNSS
    let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
    let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

    // 真实载具从 (15, -10, -20) m 以恒速 (5, -3, -1) m/s 飞行，估计器初始在原点静止
    let mut true_pos = [15.0f32, -10.0, -20.0];
    let true_vel = [5.0f32, -3.0, -1.0];

    for step in 0..1000 {
        for i in 0..3 {
            true_pos[i] += true_vel[i] * dt;
        }
        eskf.predict_imu(dt, gyro, accel);
        if step % 20 == 0 {
            let st = eskf.fuse_gnss_pos_vel(
                Vec3::new(true_pos[0], true_pos[1], true_pos[2]),
                Vec3::new(true_vel[0], true_vel[1], true_vel[2]),
                2.25,
                0.25,
            );
            assert!(st.is_accepted(), "gnss rejected at step {step}: {st:?}");
        }
    }

    let p_err = (eskf.position_ned() - Vec3::new(true_pos[0], true_pos[1], true_pos[2])).norm();
    let v_err = (eskf.velocity_ned() - Vec3::new(true_vel[0], true_vel[1], true_vel[2])).norm();
    assert!(p_err < 0.5, "GNSS position error too large: {p_err:.3} m");
    assert!(
        v_err < 0.15,
        "GNSS velocity error too large: {v_err:.3} m/s"
    );

    // 注入单帧 +300m GNSS 多路径跳变 -> 必须被新息门限拒绝
    let glitch = eskf.fuse_gnss_pos_vel(
        Vec3::new(true_pos[0] + 300.0, true_pos[1], true_pos[2]),
        Vec3::new(true_vel[0], true_vel[1], true_vel[2]),
        2.25,
        0.25,
    );
    assert!(matches!(glitch, FusionStatus::RejectedInnovation { .. }));
    let p_err_after =
        (eskf.position_ned() - Vec3::new(true_pos[0], true_pos[1], true_pos[2])).norm();
    assert!(p_err_after < 0.5);
}

#[test]
fn sparse_covariance_propagation_matches_dense_fpft_and_preserves_symmetry() {
    let mut eskf = EskfCore::new(EskfConfig::default());
    eskf.set_initial_euler(EulerRpy {
        roll: 0.2,
        pitch: -0.15,
        yaw: 0.7,
    });
    let p0 = *eskf.covariance();
    let r = quat_to_dcm(&eskf.attitude());
    let omega = [0.3, -0.2, 0.5];
    let accel = [0.5, -0.4, -9.7];
    let dt = 0.005;

    // 构造显式稠密 15×15 F 矩阵并计算 F * P0 * F^T + Q
    let f00 = exp_so3([-omega[0] * dt, -omega[1] * dt, -omega[2] * dt]);
    let r_askew = mat3_mul(&r, &skew3(accel));
    let mut f = [0.0f32; COV_LEN];
    for i in 0..STATE_DIM {
        f[i * STATE_DIM + i] = 1.0;
    }
    for i in 0..3 {
        for j in 0..3 {
            f[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + j)] = f00[i][j];
            f[(IDX_VEL + i) * STATE_DIM + (IDX_THETA + j)] = -r_askew[i][j] * dt;
            f[(IDX_POS + i) * STATE_DIM + (IDX_THETA + j)] = -0.5 * r_askew[i][j] * dt * dt;
            f[(IDX_VEL + i) * STATE_DIM + (IDX_BA + j)] = -r[i][j] * dt;
            f[(IDX_POS + i) * STATE_DIM + (IDX_BA + j)] = -0.5 * r[i][j] * dt * dt;
        }
        f[(IDX_THETA + i) * STATE_DIM + (IDX_BG + i)] = -dt;
        f[(IDX_POS + i) * STATE_DIM + (IDX_VEL + i)] = dt;
    }

    let mut fp = [0.0f32; COV_LEN];
    for i in 0..STATE_DIM {
        for j in 0..STATE_DIM {
            let mut s = 0.0f32;
            for k in 0..STATE_DIM {
                s += f[i * STATE_DIM + k] * p0[k * STATE_DIM + j];
            }
            fp[i * STATE_DIM + j] = s;
        }
    }
    let mut fpft = [0.0f32; COV_LEN];
    for i in 0..STATE_DIM {
        for j in 0..STATE_DIM {
            let mut s = 0.0f32;
            for k in 0..STATE_DIM {
                s += fp[i * STATE_DIM + k] * f[j * STATE_DIM + k];
            }
            fpft[i * STATE_DIM + j] = s;
        }
    }

    let cfg = EskfConfig::default();
    let q_th = cfg.gyro_noise_rad_s * cfg.gyro_noise_rad_s * dt;
    let q_v = cfg.accel_noise_mps2 * cfg.accel_noise_mps2 * dt;
    let q_p = (1.0 / 3.0) * q_v * dt * dt + cfg.pos_process_noise * cfg.pos_process_noise * dt;
    let q_bg = cfg.gyro_bias_rw * cfg.gyro_bias_rw * dt;
    let q_ba = cfg.accel_bias_rw * cfg.accel_bias_rw * dt;
    for i in 0..3 {
        fpft[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + i)] += q_th;
        fpft[(IDX_VEL + i) * STATE_DIM + (IDX_VEL + i)] += q_v;
        fpft[(IDX_POS + i) * STATE_DIM + (IDX_POS + i)] += q_p;
        fpft[(IDX_BG + i) * STATE_DIM + (IDX_BG + i)] += q_bg;
        fpft[(IDX_BA + i) * STATE_DIM + (IDX_BA + i)] += q_ba;
    }

    eskf.propagate_covariance(&r, omega, accel, dt);
    let p_sparse = eskf.covariance();
    for i in 0..STATE_DIM {
        for j in 0..STATE_DIM {
            let diff = libm::fabsf(p_sparse[i * STATE_DIM + j] - fpft[i * STATE_DIM + j]);
            assert!(diff < 1e-4, "mismatch at ({i},{j}): diff={diff}");
            assert_eq!(
                p_sparse[i * STATE_DIM + j],
                p_sparse[j * STATE_DIM + i],
                "covariance not symmetric at ({i},{j})"
            );
        }
    }
}

#[test]
fn delay_buffer_records_and_finds_closest_snapshot() {
    let mut buf: DelayBuffer<4> = DelayBuffer::new();
    for i in 1..=6u64 {
        buf.push(DelayedStateSnapshot {
            timestamp: TimestampUs(i * 20_000),
            pos_ned: Vec3::new(i as f32, 0.0, 0.0),
            ..Default::default()
        });
    }
    assert_eq!(buf.len(), 4);
    let snap = buf.find_closest(TimestampUs(82_000)).unwrap();
    assert_eq!(snap.timestamp, TimestampUs(80_000));
    assert!((snap.pos_ned.x() - 4.0).abs() < 1e-5);
    assert_eq!(buf.latest().unwrap().timestamp, TimestampUs(120_000));
}
