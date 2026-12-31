use super::*;

#[test]
fn quaternion_euler_roundtrip_and_frame_transform() {
    let rpy = EulerRpy {
        roll: 0.25,
        pitch: -0.15,
        yaw: 1.1,
    };
    let q: Quat<BodyFrd, WorldNed> = Quat::from_euler(rpy);
    let recovered = q.to_euler();
    assert!((recovered.roll - rpy.roll).abs() < 1e-5);
    assert!((recovered.pitch - rpy.pitch).abs() < 1e-5);
    assert!((recovered.yaw - rpy.yaw).abs() < 1e-5);

    let v_body: Vec3<BodyFrd, Mps2> = Vec3::new(0.0, 0.0, -9.80665);
    let v_ned: Vec3<WorldNed, Mps2> = q.transform(v_body);
    let v_back: Vec3<BodyFrd, Mps2> = q.inverse().transform(v_ned);
    assert!((v_back.x() - v_body.x()).abs() < 1e-4);
    assert!((v_back.y() - v_body.y()).abs() < 1e-4);
    assert!((v_back.z() - v_body.z()).abs() < 1e-4);
}

#[test]
fn notch_filter_attenuates_target_frequency() {
    let fs = 1000.0;
    let f_notch = 120.0;
    let mut notch = BiquadFilter::passthrough();
    notch.configure_notch(fs, f_notch, 4.0);

    let mut max_steady = 0.0f32;
    for i in 0..800 {
        let t = i as f32 / fs;
        let x = libm::sinf(core::f32::consts::TAU * f_notch * t);
        let y = notch.apply(x);
        if i > 400 {
            let ay = libm::fabsf(y);
            if ay > max_steady {
                max_steady = ay;
            }
        }
    }
    assert!(max_steady < 0.05, "notch output too high: {max_steady}");
}

#[test]
fn clamp_guards_nan() {
    assert_eq!(clamp_f32(f32::NAN, -1.0, 1.0), 0.0);
    assert_eq!(clamp_f32(f32::NAN, 0.2, 1.0), 0.2);
}

#[test]
fn so3_full_attitude_no_gimbal_lock_at_90deg_pitch_and_180deg_inverted() {
    use core::f32::consts::{FRAC_PI_2, PI};

    // 1. +90° 垂直仰角：欧拉角在此处退化，而四元数 error_body 与 slerp 精确无奇异
    let q_vert: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
    let q_vert_plus: Quat<BodyFrd, WorldNed> =
        Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2 + 0.1);
    let err = q_vert.error_body(q_vert_plus);
    assert!(err[0].abs() < 1e-5);
    assert!((err[1] - 0.1).abs() < 1e-5, "pitch err = {}", err[1]);
    assert!(err[2].abs() < 1e-5);

    // 垂直仰角下的航向提取仍保持有限单位向量
    let h = q_vert.heading_ne();
    let hn = libm::sqrtf(h[0] * h[0] + h[1] * h[1]);
    assert!((hn - 1.0).abs() < 1e-5);
    assert!((h[0] - 1.0).abs() < 1e-5 && h[1].abs() < 1e-5);

    // 2. 180° 完全倒飞恢复：tilt_prioritized_error 返回有限翻正角，偏航权重自动衰减为 0
    let q_inv: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([1.0, 0.0, 0.0], PI);
    let e_inv = q_inv.tilt_prioritized_error(Quat::identity(), 0.7);
    assert!(e_inv.iter().all(|v| v.is_finite()));
    let tilt_mag = libm::sqrtf(e_inv[0] * e_inv[0] + e_inv[1] * e_inv[1]);
    assert!(
        (tilt_mag - PI).abs() < 1e-4,
        "expected pi flip, got {tilt_mag}"
    );
    assert!(
        e_inv[2].abs() < 1e-4,
        "yaw should decay at 180deg inversion"
    );

    // 3. 小角度纯倾角与偏航解耦验证：
    //    (a) 零偏航误差时，tilt_prioritized_error 与欧拉滚转/俯仰误差精确一致
    let q_tilt_only: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
        roll: 0.05,
        pitch: -0.04,
        yaw: 0.0,
    });
    let e_tilt = Quat::<BodyFrd, WorldNed>::identity().tilt_prioritized_error(q_tilt_only, 1.0);
    assert!((e_tilt[0] - 0.05).abs() < 1e-3);
    assert!((e_tilt[1] + 0.04).abs() < 1e-3);
    assert!(e_tilt[2].abs() < 1e-3);

    //    (b) 同时存在大偏航误差 (+90°) 与倾角目标时，倾角分量沿当前体帧直接对齐目标推力轴
    let q_yaw_tilt: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
        roll: 0.05,
        pitch: -0.04,
        yaw: 0.08,
    });
    let e_full = Quat::<BodyFrd, WorldNed>::identity().tilt_prioritized_error(q_yaw_tilt, 1.0);
    let q_aligned = Quat::<BodyFrd, WorldNed>::exp_so3([e_full[0], e_full[1], 0.0]);
    let bz_a = q_aligned.body_z_in_to();
    let bz_t = q_yaw_tilt.body_z_in_to();
    for i in 0..3 {
        assert!(
            (bz_a[i] - bz_t[i]).abs() < 1e-5,
            "body_z alignment mismatch at axis {i}"
        );
    }
    assert!((e_full[2] - 0.08).abs() < 2e-3);
}

#[test]
fn thrust_and_heading_constructs_exact_so3_attitude_without_euler() {
    // 向北加速 3 m/s^2 + 机头朝北 -> 应低头（pitch < 0, roll = 0）且 -body_z 精确对齐推力方向
    let thrust = [3.0f32, 0.0, -9.80665];
    let q = Quat::from_thrust_and_heading(thrust, [1.0, 0.0, 0.0]);
    let bz = q.body_z_in_to();
    let t_norm = libm::sqrtf(3.0 * 3.0 + 9.80665 * 9.80665);
    assert!((bz[0] + thrust[0] / t_norm).abs() < 1e-5);
    assert!((bz[1] + thrust[1] / t_norm).abs() < 1e-5);
    assert!((bz[2] + thrust[2] / t_norm).abs() < 1e-5);
    let e = q.to_euler();
    assert!(e.pitch < -0.25 && e.roll.abs() < 1e-5 && e.yaw.abs() < 1e-5);

    // 向东加速 + 机头朝东（yaw = +90°） -> 应低头（pitch < 0, roll = 0）
    let q_east = Quat::from_thrust_and_heading([0.0, 3.0, -9.80665], [0.0, 1.0, 0.0]);
    let e_east = q_east.to_euler();
    assert!(e_east.pitch < -0.25 && e_east.roll.abs() < 1e-5);
    assert!((e_east.yaw - core::f32::consts::FRAC_PI_2).abs() < 1e-4);

    // 倒飞推力（thrust 朝下 [0, 0, +9.81]）仍保持有限正交四元数
    let q_down = Quat::from_thrust_and_heading([0.0, 0.0, 9.80665], [1.0, 0.0, 0.0]);
    assert!(q_down.is_finite());
    assert!((q_down.body_z_in_to()[2] + 1.0).abs() < 1e-5);
}

#[test]
fn slerp_takes_shortest_path_across_double_cover() {
    let q1: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.1);
    // 取双覆盖反号 -q2，slerp 仍走最短弧而不绕 360°
    let q2_pos: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.3);
    let q2_neg = Quat::from_wxyz_normalized(
        -q2_pos.wxyz[0],
        -q2_pos.wxyz[1],
        -q2_pos.wxyz[2],
        -q2_pos.wxyz[3],
    );
    let mid = q1.slerp(q2_neg, 0.5);
    let expected: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.2);
    assert!(mid.angle_to(expected) < 1e-5);
}
