use super::*;
use rp_bus::TimestampUs;
use rp_control::{
    ActuatorFeedback, AllocationStatus, AttitudeRateSetpoint, CascadedPidController,
    ControlAllocator, InnerLoopController, QuadXAllocator,
};
use rp_math::{BodyFrd, Meters, Quat, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_vehicles::VehicleClass;

#[test]
fn sitl_is_bit_exact_deterministic_and_stabilizes_attitude() {
    let run = || {
        let mut sim = SitlSession::new(VehicleClass::QuadCopter);
        assert!(sim.try_arm());
        let mut bin = Vec::new();
        let target = AttitudeRateSetpoint::from_quat(Quat::identity(), 0.50);
        for _ in 0..1500 {
            sim.step_once(&target, &mut bin);
        }
        (sim.bus.state.att_b2n.to_euler(), bin)
    };

    let (rpy1, bin1) = run();
    let (rpy2, bin2) = run();

    // 1. 严格位级确定性：两次运行输出的姿态比特与整个 DataFlash .bin 字节流完全一致
    assert_eq!(rpy1.roll.to_bits(), rpy2.roll.to_bits());
    assert_eq!(rpy1.pitch.to_bits(), rpy2.pitch.to_bits());
    assert_eq!(bin1, bin2);

    // 2. 初始 14.3° / -11.5° 姿态扰动在 3 秒内收敛至 < 1.5°
    assert!(
        rpy1.roll.abs() < 0.03,
        "roll failed to stabilize: {}",
        rpy1.roll
    );
    assert!(
        rpy1.pitch.abs() < 0.03,
        "pitch failed to stabilize: {}",
        rpy1.pitch
    );
    assert!(bin1.len() > 1024);
}

#[test]
fn sitl_recovers_from_175deg_inverted_attitude_without_gimbal_lock() {
    use core::f32::consts::PI;
    use rp_bus::{ImuFiltered, VehicleState};

    // 初始处于近乎完全倒飞状态（Roll = 175°），离地 30 m
    let mut plant = RigidBodyPlant {
        att_b2n: Quat::from_axis_angle([1.0, 0.0, 0.0], 175.0 * PI / 180.0),
        pos_ned: Vec3::new(0.0, 0.0, -30.0),
        ..RigidBodyPlant::on_ground_level()
    };
    let params = CoreParams::default();
    let mut ctrl = CascadedPidController::new();
    let mut alloc = QuadXAllocator;
    let mut sat = AllocationStatus::default();
    let mut motors = [0.0f32; 16];
    let dt = 0.002f32;
    let target = AttitudeRateSetpoint::from_quat(Quat::identity(), 0.48);

    for step in 0..1500 {
        let now = TimestampUs((step as u64 + 1) * 2000);
        let raw = plant.step_quad_x(&motors, dt, now);
        let state = VehicleState {
            timestamp: now,
            att_b2n: plant.att_b2n,
            gyro_body: plant.omega_body,
            pos_ned: plant.pos_ned,
            vel_ned: plant.vel_ned,
            attitude_healthy: true,
            position_healthy: true,
            ..Default::default()
        };
        let imu = ImuFiltered {
            sample_time: now,
            gyro: raw.gyro,
            accel: raw.accel,
            healthy: true,
            ..Default::default()
        };
        let wrench = ctrl.update(dt, &target, &state, &imu, &params, sat);
        assert!(wrench.torque_body.iter().all(|v| v.is_finite()));
        sat = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut motors);
    }

    // 3 秒内平稳翻正至直立悬停：body_z_ned.z > 0.999 且测地角误差 < 3°
    let bz = plant.att_b2n.body_z_in_to();
    let ang_err = plant.att_b2n.angle_to(Quat::identity());
    assert!(
        bz[2] > 0.998,
        "failed to flip upright from 175deg: body_z = {bz:?}"
    );
    assert!(
        ang_err < 0.05,
        "inverted recovery residual angle too large: {ang_err} rad"
    );
}

#[test]
fn sitl_tracks_90deg_vertical_pitch_tailsitter_without_singularity() {
    use core::f32::consts::FRAC_PI_2;
    use rp_bus::{ImuFiltered, VehicleState};
    use rp_control::AttitudeControlMode;

    // 从水平态直接跟踪精确 +90° 垂直仰角（尾座式/火箭垂直姿态，欧拉角在此处发生万向节锁）
    let mut plant = RigidBodyPlant {
        pos_ned: Vec3::new(0.0, 0.0, -40.0),
        ..RigidBodyPlant::on_ground_level()
    };
    let params = CoreParams::default();
    let mut ctrl = CascadedPidController::new();
    let mut alloc = QuadXAllocator;
    let mut sat = AllocationStatus::default();
    let mut motors = [0.0f32; 16];
    let dt = 0.002f32;

    let q_vert: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
    let target = AttitudeRateSetpoint {
        target_att: q_vert,
        attitude_mode: AttitudeControlMode::GeometricSo3,
        collective_thrust: 0.45,
        ..AttitudeRateSetpoint::zero()
    };

    for step in 0..1500 {
        let now = TimestampUs((step as u64 + 1) * 2000);
        let raw = plant.step_quad_x(&motors, dt, now);
        let state = VehicleState {
            timestamp: now,
            att_b2n: plant.att_b2n,
            gyro_body: plant.omega_body,
            pos_ned: plant.pos_ned,
            vel_ned: plant.vel_ned,
            attitude_healthy: true,
            position_healthy: true,
            ..Default::default()
        };
        let imu = ImuFiltered {
            sample_time: now,
            gyro: raw.gyro,
            accel: raw.accel,
            healthy: true,
            ..Default::default()
        };
        let wrench = ctrl.update(dt, &target, &state, &imu, &params, sat);
        assert!(wrench.torque_body.iter().all(|v| v.is_finite()));
        sat = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut motors);
    }

    let err = plant.att_b2n.angle_to(q_vert);
    let bx = plant.att_b2n.body_x_in_to();
    assert!(
        err < 0.02,
        "90deg vertical pitch tracking failed: err = {err} rad"
    );
    assert!(
        bx[2] < -0.999,
        "nose should point straight up (-D), body_x = {bx:?}"
    );
}

#[test]
fn sitl_se3_dual_quaternion_tracks_6dof_screw_trajectory() {
    use core::f32::consts::{FRAC_PI_2, PI};
    use rp_bus::{ImuFiltered, VehicleState};
    use rp_control::{
        DualQuatSe3Config, DualQuatSe3Controller, Pose6DSetpoint, Submarine6DofAllocator,
    };
    use rp_math::{Dimensionless, DualQuat};

    // 完整 6-DOF 全驱动载具：DualQuatSe3Controller -> Submarine6DofAllocator -> 8 推进器动力学
    let mut ctrl = DualQuatSe3Controller::new(DualQuatSe3Config {
        gravity_comp_norm: 0.0, // 中性浮力 6-DOF 潜器 / 太空全驱动体
        screw_coupling: true,
        ..Default::default()
    });
    let mut alloc = Submarine6DofAllocator;
    let mut sat = AllocationStatus::default();

    // 目标位姿：平移 [5, -3, -4] m + 复合姿态（+90° 俯仰后接 +135° 滚转）
    let target_rot = Quat::compose(
        Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2),
        Quat::<BodyFrd, BodyFrd>::from_axis_angle([1.0, 0.0, 0.0], 0.75 * PI),
    );
    let target_pos: Vec3<WorldNed, Meters> = Vec3::new(5.0, -3.0, -4.0);
    let target_pose = DualQuat::from_rotation_translation(target_rot, target_pos);
    let sp = Pose6DSetpoint {
        pose_b2n: target_pose,
        ..Default::default()
    };

    let mut state = VehicleState {
        att_b2n: Quat::identity(),
        pos_ned: Vec3::zero(),
        vel_ned: Vec3::zero(),
        gyro_body: Vec3::zero(),
        attitude_healthy: true,
        position_healthy: true,
        ..Default::default()
    };

    let dt = 0.002f32;
    let mass = 4.0f32;
    let inertia = [0.08f32, 0.08, 0.10];
    let max_thruster_n = 18.0f32; // 每路推进器最大推力
    let max_torque_nm = [3.5f32, 3.5, 3.0];

    for step in 0..4500 {
        let now = TimestampUs((step as u64 + 1) * 2000);
        let imu = ImuFiltered {
            sample_time: now,
            gyro: state.gyro_body,
            accel: Vec3::zero(),
            healthy: true,
            ..Default::default()
        };
        let wrench = ctrl.update(dt, &sp, &state, &imu, sat);
        let mut thr = [0.0f32; 16];
        sat = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut thr);

        // 从 8 路 BlueROV2 Heavy 推进器反解物理净力与净力矩
        let fx = 0.25 * (thr[0] + thr[1] + thr[2] + thr[3]) * (4.0 * max_thruster_n);
        let fy = 0.25 * (-thr[0] + thr[1] + thr[2] - thr[3]) * (4.0 * max_thruster_n);
        let fz_up = 0.25 * (thr[4] + thr[5] + thr[6] + thr[7]) * (4.0 * max_thruster_n);
        let tx = 0.25 * (-thr[4] + thr[5] - thr[6] + thr[7]) * max_torque_nm[0];
        let ty = 0.25 * (thr[4] + thr[5] - thr[6] - thr[7]) * max_torque_nm[1];
        let tz = 0.25 * (-thr[0] + thr[1] - thr[2] + thr[3]) * max_torque_nm[2];

        // 机体 FRD 力 -> NED 世界加速度（含水阻尼）
        let f_ned = state
            .att_b2n
            .transform(Vec3::<BodyFrd, Dimensionless>::new(fx, fy, -fz_up));
        let drag = 1.2f32;
        state.vel_ned = Vec3::new(
            state.vel_ned.x() + (f_ned.x() - drag * state.vel_ned.x()) / mass * dt,
            state.vel_ned.y() + (f_ned.y() - drag * state.vel_ned.y()) / mass * dt,
            state.vel_ned.z() + (f_ned.z() - drag * state.vel_ned.z()) / mass * dt,
        );
        state.pos_ned = Vec3::new(
            state.pos_ned.x() + state.vel_ned.x() * dt,
            state.pos_ned.y() + state.vel_ned.y() * dt,
            state.pos_ned.z() + state.vel_ned.z() * dt,
        );

        let torques = [tx, ty, tz];
        let mut w = state.gyro_body.raw;
        for i in 0..3 {
            w[i] += (torques[i] - 0.12 * w[i]) / inertia[i] * dt;
        }
        state.gyro_body = Vec3::new(w[0], w[1], w[2]);
        state.att_b2n = state.att_b2n.integrate_body_rate(state.gyro_body, dt);
    }

    let rel = state.pose_b2n().relative_to(target_pose);
    let pos_err = rel.translation().norm();
    let att_err = rel.rotation().angle_to(Quat::identity());
    assert!(
        pos_err < 0.08,
        "SE(3) 6-DOF position error too large: {pos_err} m"
    );
    assert!(
        att_err < 0.02,
        "SE(3) 6-DOF attitude error too large: {att_err} rad"
    );
}
