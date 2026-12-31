//! 单一职责：跨模块的控制管线单元测试（控制器、怠速缩放、四旋翼与倾转三旋翼分配）。

use super::*;
use rp_bus::{ImuFiltered, VehicleState};
use rp_math::{BodyFrd, EulerRpy, Quat, WorldNed};
use rp_params::CoreParams;

#[test]
fn quad_x_allocator_preserves_differential_torque_under_ceiling_saturation() {
    let mut alloc = QuadXAllocator;
    let wrench = ControlWrench {
        force_body: [0.0, 0.0, 0.95],
        torque_body: [0.2, 0.0, 0.0],
        aux: [0.0; 4],
    };
    let mut out = [0.0; 16];
    let st = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut out);
    assert!(st.thrust_saturated);
    // 饱和平移后，左电机 (M2,M3) 与右电机 (M1,M4) 仍保持完整 0.4 滚转差动力矩
    assert!((out[2] - out[0] - 0.4).abs() < 1e-5);
    assert!((out[1] - out[3] - 0.4).abs() < 1e-5);
}

#[test]
fn tilt_tricopter_allocator_generates_tail_servo_tilt_for_yaw() {
    let mut alloc = TiltTricopterAllocator::default();
    let wrench = ControlWrench {
        force_body: [0.0, 0.0, 0.5],
        torque_body: [0.0, 0.0, 0.2],
        aux: [0.0; 4],
    };
    let mut out = [0.0; 16];
    let st = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut out);
    assert!(!st.yaw_saturated);
    assert!(out[3] > 0.1, "expected positive tail tilt servo deflection");
    assert!(out[2] > 0.5, "expected tail thrust cos(tilt) compensation");
}

#[test]
fn cascaded_pid_4khz_d_lpf_attenuates_noise_and_guards_ground_idle() {
    use rp_bus::TimestampUs;
    use rp_math::{Quat, Vec3};

    let mut pid = CascadedPidController::new().with_d_lpf_hz(20.0);
    let params = CoreParams::default();
    let state = VehicleState {
        att_b2n: Quat::from_euler(EulerRpy {
            roll: 0.15,
            pitch: -0.1,
            yaw: 0.0,
        }),
        attitude_healthy: true,
        ..Default::default()
    };
    let mut imu = ImuFiltered {
        sample_time: TimestampUs(250),
        gyro: Vec3::zero(),
        accel: Vec3::new(0.0, 0.0, -9.80665),
        ..Default::default()
    };

    // 1. 地面怠速（油门 < 5%）：无论机身是否倾斜，均清零积分并输出零力矩防止地面打翻
    let idle_sp = AttitudeRateSetpoint {
        collective_thrust: 0.02,
        ..Default::default()
    };
    let w_idle = pid.update(
        0.000_25,
        &idle_sp,
        &state,
        &imu,
        &params,
        AllocationStatus::default(),
    );
    assert_eq!(w_idle.torque_body, [0.0; 3]);
    assert_eq!(pid.rate_integrator(), [0.0; 3]);

    // 2. 4 kHz 空中单拍 0.01 rad/s 陀螺毛刺：若无 D 滤波 raw_d = 40 rad/s^2 -> kd*40 = 0.144；
    //    经 20 Hz 一阶低通后首拍 D 项被衰减至 ~3%（< 0.005）
    let level_state = VehicleState {
        att_b2n: Quat::identity(),
        attitude_healthy: true,
        ..Default::default()
    };
    let fly_sp = AttitudeRateSetpoint {
        collective_thrust: 0.5,
        ..Default::default()
    };
    // 先在静止角速率上稳态一拍
    let _ = pid.update(
        0.000_25,
        &fly_sp,
        &level_state,
        &imu,
        &params,
        AllocationStatus::default(),
    );
    imu.gyro = Vec3::new(0.01, 0.0, 0.0);
    let w_spike = pid.update(
        0.000_25,
        &fly_sp,
        &level_state,
        &imu,
        &params,
        AllocationStatus::default(),
    );
    // 含 P(0.00135) + 衰减后的 D(< 0.005)，总力矩幅值远小于未滤波时的 0.145
    assert!(
        w_spike.torque_body[0].abs() < 0.01,
        "4kHz D-term LPF should strongly attenuate single-sample gyro spike, got {}",
        w_spike.torque_body[0]
    );
}

#[test]
fn multicopter_idle_scaling_enforces_spin_arm_and_spin_min() {
    let mut out = [0.0f32; 16];
    out[0..4].copy_from_slice(&[0.0, 0.25, 0.5, 1.0]);

    // 地面怠速 -> 4 电机平齐维持 MOT_SPIN_ARM (0.08)
    let mut ground = out;
    apply_multicopter_idle_scaling(
        4,
        0.01,
        &mut ground,
        DEFAULT_MOT_SPIN_ARM,
        DEFAULT_MOT_SPIN_MIN,
    );
    for v in &ground[0..4] {
        assert!((*v - DEFAULT_MOT_SPIN_ARM).abs() < 1e-6);
    }

    // 空中 -> [0.0..=1.0] 线性映射至 [0.12..=1.0]
    let mut air = out;
    apply_multicopter_idle_scaling(
        4,
        0.40,
        &mut air,
        DEFAULT_MOT_SPIN_ARM,
        DEFAULT_MOT_SPIN_MIN,
    );
    assert!((air[0] - DEFAULT_MOT_SPIN_MIN).abs() < 1e-6);
    assert!((air[3] - 1.0).abs() < 1e-6);
    assert!(air[1] > air[0] && air[2] > air[1] && air[3] > air[2]);
}

#[test]
fn cascaded_so3_controller_handles_90deg_pitch_and_180deg_inversion_without_gimbal_lock() {
    use core::f32::consts::{FRAC_PI_2, PI};
    use rp_bus::TimestampUs;
    use rp_math::Vec3;

    let mut pid = CascadedPidController::new();
    let params = CoreParams::default();
    let imu = ImuFiltered {
        sample_time: TimestampUs(2000),
        gyro: Vec3::zero(),
        accel: Vec3::zero(),
        healthy: true,
        ..Default::default()
    };

    // 1. +90° 垂直仰角（欧拉角万向节锁点）：请求再仰 5°（+0.087 rad）
    let q_vert: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
    let q_target: Quat<BodyFrd, WorldNed> =
        Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2 + 0.087);
    let st_vert = VehicleState {
        att_b2n: q_vert,
        attitude_healthy: true,
        ..Default::default()
    };
    let sp_vert = AttitudeRateSetpoint {
        target_att: q_target,
        attitude_mode: AttitudeControlMode::GeometricSo3,
        collective_thrust: 0.5,
        ..Default::default()
    };
    let w_vert = pid.update(
        0.002,
        &sp_vert,
        &st_vert,
        &imu,
        &params,
        AllocationStatus::default(),
    );
    assert!(w_vert.torque_body.iter().all(|v| v.is_finite()));
    assert!(
        w_vert.torque_body[0].abs() < 1e-4,
        "no spurious roll at 90deg pitch"
    );
    assert!(
        w_vert.torque_body[1] > 0.02,
        "expected positive pitch torque, got {}",
        w_vert.torque_body[1]
    );
    assert!(
        w_vert.torque_body[2].abs() < 1e-4,
        "no spurious yaw at 90deg pitch"
    );

    // 2. 180° 倒飞翻正（TiltPrioritizedSo3）：输出强翻正滚转/俯仰力矩且零偏航干扰
    pid.reset();
    let st_inv = VehicleState {
        att_b2n: Quat::from_axis_angle([1.0, 0.0, 0.0], PI),
        attitude_healthy: true,
        ..Default::default()
    };
    let sp_level = AttitudeRateSetpoint::from_quat(Quat::identity(), 0.4);
    let w_inv = pid.update(
        0.002,
        &sp_level,
        &st_inv,
        &imu,
        &params,
        AllocationStatus::default(),
    );
    assert!(w_inv.torque_body.iter().all(|v| v.is_finite()));
    let flip_torque = libm::sqrtf(
        w_inv.torque_body[0] * w_inv.torque_body[0] + w_inv.torque_body[1] * w_inv.torque_body[1],
    );
    assert!(
        flip_torque > 0.5,
        "expected strong flip recovery torque, got {flip_torque}"
    );
    assert!(
        w_inv.torque_body[2].abs() < 1e-4,
        "yaw should be suppressed at 180deg flip"
    );
}
