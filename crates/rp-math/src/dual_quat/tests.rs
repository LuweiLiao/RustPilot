use super::*;
use crate::{EulerRpy, WorldNed};
use core::f32::consts::{FRAC_PI_2, PI};

#[test]
fn dual_quat_roundtrip_compose_inverse_and_transform_point() {
    let rot: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
    let pos: Vec3<WorldNed, Meters> = Vec3::new(12.5, -4.25, -8.0);
    let dq = DualQuat::from_rotation_translation(rot, pos);

    // Plücker 正交性
    let dot: f32 = (0..4).map(|i| dq.real.wxyz[i] * dq.dual[i]).sum();
    assert!(dot.abs() < 1e-6, "Plücker dot = {dot}");

    // 平移还原
    let t_rec = dq.translation();
    for i in 0..3 {
        assert!((t_rec.raw[i] - pos.raw[i]).abs() < 1e-5);
    }

    // 点变换与逆变换互逆
    let p_body: Vec3<BodyFrd, Meters> = Vec3::new(1.2, -0.7, 0.4);
    let p_ned = dq.transform_point(p_body);
    let inv = dq.inverse();
    let p_back = inv.transform_point(p_ned);
    for i in 0..3 {
        assert!((p_back.raw[i] - p_body.raw[i]).abs() < 1e-4);
    }

    // dq^-1 * dq = identity
    let eye = DualQuat::compose(inv, dq);
    assert!(eye.real.angle_to(Quat::identity()) < 1e-5);
    assert!(eye.translation().norm() < 1e-4);
}

#[test]
fn dual_quat_log_exp_roundtrip_at_90deg_pitch_and_180deg_inversion() {
    let cases = [
        // 小角度
        (
            Quat::<BodyFrd, WorldNed>::from_euler(EulerRpy {
                roll: 0.02,
                pitch: -0.01,
                yaw: 0.03,
            }),
            Vec3::new(1.0, -2.0, 0.5),
        ),
        // +90° 垂直冲天（欧拉角万向节锁奇点）
        (
            Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2),
            Vec3::new(5.0, 3.0, -10.0),
        ),
        // 180° 完全倒飞
        (
            Quat::<BodyFrd, WorldNed>::from_axis_angle([1.0, 0.0, 0.0], PI),
            Vec3::new(-3.0, 7.0, -2.0),
        ),
        // 任意复合大角度
        (
            Quat::<BodyFrd, WorldNed>::from_axis_angle([1.0, 2.0, -1.0], 2.7),
            Vec3::new(15.0, -9.0, -4.5),
        ),
    ];

    for (rot, pos) in cases {
        let dq = DualQuat::from_rotation_translation(rot, pos);
        let (phi, rho) = dq.log_se3();
        assert!(phi.iter().all(|v| v.is_finite()));
        assert!(rho.iter().all(|v| v.is_finite()));

        let rebuilt = DualQuat::<BodyFrd, WorldNed>::exp_se3(phi, rho);
        assert!(
            rebuilt.real.angle_to(dq.real) < 1e-4,
            "rotation mismatch: {}",
            rebuilt.real.angle_to(dq.real)
        );
        let pos_err = (rebuilt.translation() - dq.translation()).norm();
        assert!(pos_err < 1e-3, "translation mismatch: {pos_err}");
    }
}

#[test]
fn dual_quat_sclerp_interpolates_geodesically_through_vertical_and_inverted_pose() {
    let start: DualQuat<BodyFrd, WorldNed> = DualQuat::identity();
    let target: DualQuat<BodyFrd, WorldNed> = DualQuat::from_rotation_translation(
        Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2),
        Vec3::new(0.0, 0.0, -10.0),
    );

    let mid = start.sclerp(target, 0.5);
    assert!(mid.is_finite());
    let expected_mid_rot =
        Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2 * 0.5);
    assert!(mid.real.angle_to(expected_mid_rot) < 1e-4);

    let end = start.sclerp(target, 1.0);
    assert!(end.real.angle_to(target.real) < 1e-4);
    assert!((end.translation() - target.translation()).norm() < 1e-3);
}

#[test]
fn dual_quat_integrate_body_twist_matches_straight_and_circular_motion() {
    // 绕机体 Z 轴以 pi/2 rad/s 旋转并沿机体 X 轴前进 2 m/s，持续 1 s（400 步）
    let mut pose: DualQuat<BodyFrd, WorldNed> = DualQuat::identity();
    let dt = 0.0025;
    let omega = Vec3::new(0.0, 0.0, FRAC_PI_2);
    let vel = Vec3::new(2.0, 0.0, 0.0);
    for _ in 0..400 {
        pose = pose.integrate_body_twist(omega, vel, dt);
    }
    // 精确解析解：半径 R = v/w = 4/pi，四分之一圆后位置 = [R, R, 0]，偏航 90°
    let r = 2.0 / FRAC_PI_2;
    let pos = pose.translation();
    assert!((pos.x() - r).abs() < 1e-3, "x={}, expected={}", pos.x(), r);
    assert!((pos.y() - r).abs() < 1e-3, "y={}, expected={}", pos.y(), r);
    assert!(pos.z().abs() < 1e-4);
    let expected_q = Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_2);
    assert!(pose.real.angle_to(expected_q) < 1e-3);
}
