//! 24 态 EKF3 兼容性与耦合协方差结构测试。

use super::*;
use crate::test_sim::{Lcg, Truth};
use crate::{FusionStatus, StateEstimator};
use rp_bus::ImuFiltered;
use rp_math::EulerRpy;

fn level_imu(t_us: u64) -> ImuFiltered {
    ImuFiltered {
        sample_time: TimestampUs(t_us),
        accel: Vec3::new(0.0, 0.0, -9.80665),
        delta_dt_s: 0.002,
        healthy: true,
        ..ImuFiltered::default()
    }
}

#[test]
fn ekf3_exposes_24_states_and_updates_wind_terrain() {
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    let _ = ekf.predict_imu(&level_imu(2_000), 0.002);
    assert_eq!(ekf.state_vector().len(), EKF3_STATE_DIM);
    assert!(ekf.fuse_terrain(12.0, 1.0).is_accepted());
    assert!(ekf.fuse_airspeed(5.0, [1.0, 0.0], 1.0).is_accepted());
    assert!(ekf.extended_state().terrain_height_m > 0.0);
    assert!(ekf.covariance_diag()[EKF3_IDX_TERRAIN] > 0.0);
}

#[test]
fn vehicle_state_keeps_airspeed_unknown_until_fused() {
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    assert_eq!(ekf.vehicle_state().airspeed_mps, None);
    assert!(ekf.fuse_airspeed(8.0, [1.0, 0.0], 1.0).is_accepted());
    assert_eq!(ekf.vehicle_state().airspeed_mps, Some(8.0));
    ekf.reset();
    assert_eq!(ekf.vehicle_state().airspeed_mps, None);
}

#[test]
fn multi_lane_ekf3_keeps_an_active_lane() {
    let mut lanes = MultiLaneEskf3::<3>::new(EskfConfig::default());
    let state = lanes.update_imu(&level_imu(2_000), 0.002);
    assert!(state.attitude_healthy);
    assert!(lanes.active_lane() < 3);
}

#[test]
fn covariance_stays_symmetric_bounded_and_builds_cross_coupling() {
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    let mut truth = Truth::new(EulerRpy::default(), [0.0; 3], [12.0, 0.0, 0.0]);
    ekf.set_initial_pos_vel(truth.pos_vec(), truth.vel_vec());
    let mut rng = Lcg::new(3);
    for step in 0..2000u32 {
        truth.step(0.005, [0.0, 0.0, 0.05], [0.0, 0.6, 0.0]);
        let imu = truth.imu(0.005, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = ekf.update_imu(&imu, 0.005);
        if step % 20 == 0 {
            let _ = ekf.fuse_gnss_pos_vel(truth.pos_vec(), truth.vel_vec(), 0.25, 0.04);
            let _ = ekf.fuse_airspeed(12.0, [0.0; 2], 0.25);
            let _ = ekf.fuse_rangefinder(-truth.pos[2] + 30.0, 0.04);
        }
    }
    let p = ekf.covariance();
    let n = EKF3_STATE_DIM;
    for i in 0..n {
        assert!(p[i * n + i] > 0.0 && p[i * n + i].is_finite());
        for j in 0..n {
            assert_eq!(p[i * n + j], p[j * n + i], "asymmetric at ({i},{j})");
            if i != j {
                assert!(p[i * n + j].abs() <= libm::sqrtf(p[i * n + i] * p[j * n + j]) * 0.996);
            }
        }
    }
    let tz = ekf.correlation(EKF3_IDX_TERRAIN, EKF3_IDX_POS + 2).abs();
    // 单次 TAS 观测 h = |v - w| 在先验独立时必然建立 v/w 互协方差：P_vw^+ = σv²σw²/S > 0
    let mut fresh = Eskf3Core::new(EskfConfig::default());
    fresh.set_initial_pos_vel(Vec3::zero(), Vec3::new(12.0, 0.0, 0.0));
    fresh.set_initial_wind([0.0, 0.0]);
    assert!(fresh.correlation(EKF3_IDX_WIND_NE, EKF3_IDX_VEL).abs() < 1e-6);
    assert!(fresh.fuse_tas(11.0, 0.25).is_accepted());
    let wv = fresh.correlation(EKF3_IDX_WIND_NE, EKF3_IDX_VEL);
    std::println!("[ekf3-cov] rho(wind_n, vel_n) after 1 TAS={wv:.3}, |rho(terrain, p_z)|={tz:.3}");
    assert!(wv > 0.3, "no wind/vel coupling: {wv}");
    assert!(tz > 0.05, "no terrain/pz coupling: {tz}");
}

#[test]
fn extended_disable_decouples_and_freezes_extended_states() {
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    assert!(ekf.fuse_airspeed(10.0, [1.0, 0.0], 0.5).is_accepted());
    ekf.set_extended_enabled(false);
    let p = ekf.covariance();
    for j in 0..EKF3_IDX_WIND_NE {
        assert_eq!(p[EKF3_IDX_WIND_NE * EKF3_STATE_DIM + j], 0.0);
    }
    let before = ekf.extended_state();
    assert_eq!(
        ekf.fuse_airspeed(10.0, [1.0, 0.0], 0.5),
        FusionStatus::RejectedInvalid
    );
    assert_eq!(
        ekf.fuse_rangefinder(5.0, 0.1),
        FusionStatus::RejectedInvalid
    );
    let _ = ekf.fuse_gnss_pos_vel(Vec3::new(1.0, 1.0, 0.0), Vec3::zero(), 0.5, 0.1);
    assert_eq!(ekf.extended_state(), before);
    assert_eq!(ekf.vehicle_state().airspeed_mps, None);
}

#[test]
fn delayed_gnss_on_ekf3_tracks_accelerating_flight() {
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    let mut truth = Truth::new(EulerRpy::default(), [0.0; 3], [0.0; 3]);
    let mut rng = Lcg::new(11);
    let mut hist = [(0u64, [0.0f32; 3], [0.0f32; 3]); 64];
    let mut max_err = 0.0f32;
    for step in 0..4000u32 {
        let t = step as f32 * 0.005;
        truth.step(
            0.005,
            [0.0; 3],
            [3.0 * libm::sinf(t), 2.0 * libm::cosf(0.7 * t), 0.0],
        );
        let imu = truth.imu(0.005, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = ekf.update_imu(&imu, 0.005);
        if step % 20 == 0 {
            hist[(step / 20) as usize % 64] = (truth.t_us, truth.pos, truth.vel);
            if step >= 40 {
                let (t_obs, p, v) = hist[((step - 30) / 20) as usize % 64];
                let _ = ekf.fuse_gnss_pos_vel_at(
                    TimestampUs(t_obs),
                    Vec3::new(p[0], p[1], p[2]),
                    Vec3::new(v[0], v[1], v[2]),
                    0.25,
                    0.04,
                );
            }
        }
        if t > 5.0 {
            max_err = max_err.max((ekf.position_ned() - truth.pos_vec()).norm());
        }
    }
    std::println!("[ekf3-delayed-gnss] max pos err = {max_err:.3} m");
    assert!(max_err < 0.3, "ekf3 delayed gnss max err {max_err}");
}
