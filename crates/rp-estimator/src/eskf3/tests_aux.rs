//! 24 态耦合观测（空速/风速、测距/地形、光流、三轴磁场）的定量收敛测试。

use super::*;
use crate::test_sim::{Lcg, Truth, DEG2RAD, RAD2DEG};
use crate::StateEstimator;
use rp_math::{wrap_pi, EulerRpy};

const DT: f32 = 0.005;
const MAG_EARTH: [f32; 3] = [27.0, 2.0, 40.0];

fn mag_decl() -> f32 {
    libm::atan2f(MAG_EARTH[1], MAG_EARTH[0])
}

#[test]
fn coupled_airspeed_sideslip_estimates_6mps_crosswind() {
    let wind = [0.0f32, 6.0];
    let tas = 15.0f32;
    // 机头朝北、零侧滑：相对气流沿机体 X，地速 = 空速 + 风速 = (15, 6) m/s
    let mut truth = Truth::new(EulerRpy::default(), [0.0, 0.0, -50.0], [tas, wind[1], 0.0]);
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    ekf.set_initial_pos_vel(truth.pos_vec(), truth.vel_vec());
    ekf.set_initial_wind([0.0, 0.0]);
    let mut rng = Lcg::new(21);
    let mut err_hist = [0.0f32; 4];
    for step in 0..6000u32 {
        truth.step(DT, [0.0; 3], [0.0; 3]);
        let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = ekf.update_imu(&imu, DT);
        if step % 20 == 0 {
            let gp = rng.vec3(0.3);
            let gv = rng.vec3(0.1);
            let p = truth.pos_vec() + Vec3::new(gp[0], gp[1], gp[2]);
            let v = truth.vel_vec() + Vec3::new(gv[0], gv[1], gv[2]);
            let _ = ekf.fuse_gnss_pos_vel(p, v, 0.09, 0.01);
        }
        if step % 10 == 3 {
            let _ = ekf.fuse_mag(truth.mag_body(MAG_EARTH, [0.0; 3]), mag_decl(), 0.01);
        }
        if step % 8 == 5 {
            let _ = ekf.fuse_airspeed(tas + rng.gauss(0.3), [0.0; 2], 0.09);
        }
        if step % 1500 == 1499 {
            let w = ekf.extended_state().wind_ne_mps;
            err_hist[(step / 1500) as usize] =
                libm::sqrtf((w[0] - wind[0]).powi(2) + (w[1] - wind[1]).powi(2));
        }
    }
    let w = ekf.extended_state().wind_ne_mps;
    let err =
        libm::sqrtf((w[0] - wind[0]) * (w[0] - wind[0]) + (w[1] - wind[1]) * (w[1] - wind[1]));
    let aux = ekf.aux_stats();
    std::println!(
        "[ekf3-wind] est=({:.3}, {:.3}) m/s, err={err:.3} m/s, err@7.5/15/22.5/30s={:?}, tas_ok={}, beta_ok={}, rho(w_e,v_e)={:.3}",
        w[0],
        w[1],
        err_hist,
        aux.airspeed_accepted,
        aux.sideslip_accepted,
        ekf.correlation(EKF3_IDX_WIND_NE + 1, EKF3_IDX_VEL + 1)
    );
    assert!(err < 0.8, "wind error {err} m/s");
    assert!(
        err_hist[0] < 0.8,
        "wind did not converge within 7.5 s: {}",
        err_hist[0]
    );
    assert!(aux.sideslip_accepted > 500);
    assert!(truth.att_err_deg(ekf.attitude()) < 2.0);
}

#[test]
fn coupled_rangefinder_tracks_rising_terrain_and_keeps_ned_altitude() {
    // 以 5 m/s 向北飞行、滚转 10°，高度 30 m；地形从 x=20 m 起以 0.2 坡度上升到 12 m
    let roll = 10.0 * DEG2RAD;
    let rpy = EulerRpy {
        roll,
        pitch: 0.0,
        yaw: 0.0,
    };
    let mut truth = Truth::new(rpy, [0.0, 0.0, -30.0], [5.0, 0.0, 0.0]);
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    ekf.set_initial_euler(rpy);
    ekf.set_initial_pos_vel(truth.pos_vec(), truth.vel_vec());
    let terrain = |x: f32| ((x - 20.0) * 0.2).clamp(0.0, 12.0);
    let mut rng = Lcg::new(5);
    let (mut max_terr_err, mut max_alt_err) = (0.0f32, 0.0f32);
    let mut range_ok = 0u32;
    for step in 0..4000u32 {
        truth.step(DT, [0.0; 3], [0.0; 3]);
        let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = ekf.update_imu(&imu, DT);
        let alt = -truth.pos[2];
        if step % 4 == 0 {
            let _ = ekf.fuse_baro(alt + rng.gauss(0.2), 0.04);
        }
        if step % 40 == 0 {
            let g = rng.vec3(0.2);
            let v = truth.vel_vec() + Vec3::new(g[0] * 0.3, g[1] * 0.3, g[2] * 0.3);
            let p = truth.pos_vec() + Vec3::new(g[0], g[1], g[2]);
            let _ = ekf.fuse_gnss_pos_vel(p, v, 0.04, 0.0036);
        }
        if step % 5 == 2 {
            let agl = alt - terrain(truth.pos[0]);
            let range = agl / (libm::cosf(roll)) + rng.gauss(0.05);
            if ekf.fuse_rangefinder(range, 0.0025).is_accepted() {
                range_ok += 1;
            }
        }
        if step > 400 {
            let t_err = libm::fabsf(ekf.extended_state().terrain_height_m - terrain(truth.pos[0]));
            max_terr_err = max_terr_err.max(t_err);
            max_alt_err = max_alt_err.max(libm::fabsf(ekf.altitude_m() - alt));
        }
    }
    let final_terr = ekf.extended_state().terrain_height_m;
    std::println!(
        "[ekf3-terrain] final terrain={final_terr:.3} m (true 12.0), max terrain err={max_terr_err:.3} m, max alt err={max_alt_err:.3} m, range_ok={range_ok}, agl={:.3}",
        ekf.height_agl_m()
    );
    assert!(range_ok > 700);
    assert!((final_terr - 12.0).abs() < 0.3);
    assert!(max_terr_err < 0.6, "terrain tracking error {max_terr_err}");
    assert!(max_alt_err < 0.5, "NED altitude corrupted: {max_alt_err}");
}

#[test]
fn optical_flow_converges_horizontal_velocity_without_gnss() {
    let true_vel = [2.0f32, -1.5, 0.0];
    let h_agl = 5.0f32;
    let mut truth = Truth::new(EulerRpy::default(), [0.0, 0.0, -h_agl], true_vel);
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    ekf.set_initial_pos_vel(truth.pos_vec(), Vec3::zero());
    let mut rng = Lcg::new(9);
    let mut flow_ok = 0u32;
    let mut err_3s = 0.0f32;
    for step in 0..3000u32 {
        let t = step as f32 * DT;
        // 机体摇摆：验证光流去旋（原始光流包含大幅转动分量）
        let omega = [0.4 * libm::sinf(2.0 * t), 0.4 * libm::cosf(1.5 * t), 0.1];
        truth.step(DT, omega, [0.0; 3]);
        let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = ekf.update_imu(&imu, DT);
        if step % 4 == 1 {
            let _ = ekf.fuse_baro(h_agl + rng.gauss(0.1), 0.01);
        }
        if step % 10 == 3 {
            let _ = ekf.fuse_mag(truth.mag_body(MAG_EARTH, [0.0; 3]), mag_decl(), 0.01);
        }
        if step % 5 == 0 {
            let r22 = crate::eskf::math::quat_to_dcm(&truth.att)[2][2];
            let vb = truth.vel_body();
            let scale = r22 / h_agl;
            let flow = [
                omega[0] + vb[1] * scale + rng.gauss(0.01),
                omega[1] - vb[0] * scale + rng.gauss(0.01),
            ];
            let gyro = imu.gyro.raw;
            if ekf
                .fuse_optical_flow(flow, gyro, h_agl, 0.0004)
                .is_accepted()
            {
                flow_ok += 1;
            }
        }
        if step == 600 {
            err_3s = (ekf.velocity_ned() - truth.vel_vec()).norm();
        }
    }
    let v = ekf.velocity_ned();
    let err_h = libm::sqrtf((v.x() - true_vel[0]).powi(2) + (v.y() - true_vel[1]).powi(2));
    std::println!(
        "[ekf3-flow] est vel=({:.3}, {:.3}) m/s, true=(2.0, -1.5), horiz err={err_h:.3} m/s, err@3s={err_3s:.3}, flow_ok={flow_ok}, att err={:.2} deg",
        v.x(),
        v.y(),
        truth.att_err_deg(ekf.attitude())
    );
    assert!(flow_ok > 500);
    assert!(err_h < 0.15, "flow velocity error {err_h}");
    assert!(err_3s < 0.5, "flow velocity slow to converge: {err_3s}");
    assert!(truth.att_err_deg(ekf.attitude()) < 2.0);
}

#[test]
fn mag_vector_fusion_estimates_hard_iron_and_earth_field() {
    let hard_iron = [8.0f32, -5.0, 3.0];
    let yaw0 = 40.0 * DEG2RAD;
    let rpy = EulerRpy {
        roll: 0.0,
        pitch: 0.0,
        yaw: yaw0,
    };
    let mut truth = Truth::new(rpy, [0.0; 3], [0.0; 3]);
    let mut ekf = Eskf3Core::new(EskfConfig::default());
    ekf.set_initial_euler(EulerRpy {
        yaw: yaw0 + 0.3,
        ..rpy
    });
    let mut rng = Lcg::new(13);
    for step in 0..12000u32 {
        let t = step as f32 * DT;
        let omega = [0.3 * libm::sinf(0.8 * t), 0.3 * libm::cosf(0.6 * t), 0.35];
        truth.step(DT, omega, [0.0; 3]);
        let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = ekf.update_imu(&imu, DT);
        if step % 20 == 0 {
            let _ = ekf.fuse_gnss_pos_vel(truth.pos_vec(), truth.vel_vec(), 0.04, 0.01);
        }
        if step % 10 == 3 {
            let n = rng.vec3(0.5);
            let m = truth.mag_body(MAG_EARTH, hard_iron);
            let _ = ekf.fuse_mag([m[0] + n[0], m[1] + n[1], m[2] + n[2]], mag_decl(), 0.01);
        }
    }
    let ext = ekf.extended_state();
    let mb_err = crate::test_sim::norm3(ext.mag_body_ut, hard_iron);
    let me_err = crate::test_sim::norm3(ext.mag_earth_ut, MAG_EARTH);
    let yaw_err = libm::fabsf(wrap_pi(ekf.euler().yaw - truth.att.to_euler().yaw)) * RAD2DEG;
    std::println!(
        "[ekf3-mag] mag_body={:?} (err {mb_err:.2} uT), mag_earth={:?} (err {me_err:.2} uT), yaw err={yaw_err:.2} deg, vector fusions={}",
        ext.mag_body_ut,
        ext.mag_earth_ut,
        ekf.aux_stats().mag_vector_accepted
    );
    assert!(ekf.mag_field_initialized());
    assert!(mb_err < 1.5, "hard iron error {mb_err}");
    assert!(me_err < 2.0, "earth field error {me_err}");
    assert!(yaw_err < 2.0, "yaw error {yaw_err}");
}
