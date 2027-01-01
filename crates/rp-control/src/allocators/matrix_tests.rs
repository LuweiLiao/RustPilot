//! 单一职责：效率矩阵分配器、电机失效重构与 `DynamicAllocator` 集成的定量测试。

use super::*;

fn wrench(r: f32, p: f32, y: f32, t: f32) -> ControlWrench {
    ControlWrench {
        force_body: [0.0, 0.0, t],
        torque_body: [r, p, y],
        aux: [0.0; 4],
    }
}

fn fb(mask: u16) -> ActuatorFeedback {
    ActuatorFeedback {
        healthy_mask: mask,
        ..Default::default()
    }
}

fn run<const N: usize>(
    a: &mut MatrixAllocator<N>,
    w: &ControlWrench,
    mask: u16,
) -> ([f32; 16], AllocationStatus, [f32; 4]) {
    let mut out = [0.0; 16];
    let st = a.allocate(w, &fb(mask), &mut out);
    let ach = a.achieved_wrench(&out);
    (out, st, ach)
}

#[test]
fn matrix_factories_reproduce_legacy_mixers_when_healthy() {
    let cases = [
        wrench(0.1, -0.05, 0.03, 0.5),
        wrench(0.0, 0.2, 0.0, 0.5),
        wrench(0.2, 0.0, 0.0, 0.92),
        wrench(-0.15, 0.1, -0.08, 0.1),
    ];
    let full = ActuatorFeedback::default();
    for w in &cases {
        let mut legacy = [[0.0f32; 16]; 3];
        QuadXAllocator.allocate(w, &full, &mut legacy[0]);
        HexaXAllocator.allocate(w, &full, &mut legacy[1]);
        OctoXAllocator.allocate(w, &full, &mut legacy[2]);
        let (q, _, _) = run(&mut MatrixAllocator::<4>::quad_x(), w, 0xFFFF);
        let (h, _, _) = run(&mut MatrixAllocator::<6>::hexa_x(), w, 0xFFFF);
        let (o, _, _) = run(&mut MatrixAllocator::<8>::octo_x(), w, 0xFFFF);
        for i in 0..16 {
            assert!(
                (q[i] - legacy[0][i]).abs() < 1e-4,
                "quad ch{i}: {} vs {}",
                q[i],
                legacy[0][i]
            );
            assert!(
                (h[i] - legacy[1][i]).abs() < 1e-4,
                "hexa ch{i}: {} vs {}",
                h[i],
                legacy[1][i]
            );
            assert!(
                (o[i] - legacy[2][i]).abs() < 1e-4,
                "octo ch{i}: {} vs {}",
                o[i],
                legacy[2][i]
            );
        }
    }
}

#[test]
fn pinv_is_cached_and_only_rebuilt_on_mask_or_matrix_change() {
    let mut a = MatrixAllocator::<6>::hexa_x();
    let w = wrench(0.05, 0.02, 0.0, 0.5);
    for _ in 0..100 {
        run(&mut a, &w, 0xFFFF);
    }
    assert_eq!(a.pinv_rebuild_count(), 1);
    // 非机架位的变化不触发重算
    run(&mut a, &w, 0x003F);
    assert_eq!(a.pinv_rebuild_count(), 1);
    run(&mut a, &w, !(1 << 2));
    run(&mut a, &w, !(1 << 2));
    assert_eq!(a.pinv_rebuild_count(), 2);
    let b = *a.effectiveness();
    a.set_effectiveness(b);
    run(&mut a, &w, !(1 << 2));
    assert_eq!(a.pinv_rebuild_count(), 3);
}

#[test]
fn hexa_x_single_motor_failure_reconfigures_roll_pitch_thrust_exactly() {
    let mut a = MatrixAllocator::<6>::hexa_x();
    let mask = !(1u16 << 2);
    let cmd = [0.05, 0.03, 0.0, 0.5];
    let (out, st, ach) = run(&mut a, &wrench(cmd[0], cmd[1], cmd[2], cmd[3]), mask);
    assert_eq!(out[2], 0.0);
    assert_eq!(a.solver_mode(), PinvMode::Full);
    for &axis in &[0usize, 1, 3] {
        let err = (ach[axis] - cmd[axis]).abs();
        assert!(
            err < 1e-3,
            "hexa axis {axis}: cmd {} ach {} err {err}",
            cmd[axis],
            ach[axis]
        );
    }
    // 偏航被有界让出（只允许向 0 收缩，不反号），且如实上报
    assert!(st.yaw_saturated || ach[2].abs() < 1e-3);
    assert!(!st.roll_saturated && !st.pitch_saturated && !st.thrust_saturated);
    for &u in &out[..6] {
        assert!((0.0..=1.0).contains(&u));
    }
}

#[test]
fn hexa_x_failure_keeps_bounded_yaw_authority() {
    let mut a = MatrixAllocator::<6>::hexa_x();
    let mask = !(1u16 << 2);
    let (out, st, ach) = run(&mut a, &wrench(0.0, 0.0, 0.1, 0.4), mask);
    assert_eq!(out[2], 0.0);
    assert!(
        ach[2] > 0.0,
        "yaw authority must remain positive: {}",
        ach[2]
    );
    assert!(ach[2] <= 0.1 + 1e-4);
    assert!((ach[3] - 0.4).abs() < 1e-3 && ach[0].abs() < 1e-3 && ach[1].abs() < 1e-3);
    assert!(!st.roll_saturated && !st.pitch_saturated);
}

#[test]
fn octo_x_double_motor_failure_recovers_balanced_roll_pitch_thrust() {
    let cmd = [0.05, 0.03, 0.0, 0.5];
    // 对置（M2 与 M5）与相邻（M1 与 M2）两种双发失效
    for &(k1, k2) in &[(1usize, 4usize), (0, 1)] {
        let mut a = MatrixAllocator::<8>::octo_x();
        let mask = !((1u16 << k1) | (1u16 << k2));
        let (out, st, ach) = run(&mut a, &wrench(cmd[0], cmd[1], cmd[2], cmd[3]), mask);
        assert_eq!(out[k1], 0.0);
        assert_eq!(out[k2], 0.0);
        for &axis in &[0usize, 1, 3] {
            let err = (ach[axis] - cmd[axis]).abs();
            assert!(err < 1e-3, "octo fail ({k1},{k2}) axis {axis}: err {err}");
        }
        assert!(!st.roll_saturated && !st.pitch_saturated);
        for &u in &out[..8] {
            assert!((0.0..=1.0).contains(&u));
        }
    }
}

#[test]
fn quad_x_single_motor_failure_sheds_yaw_and_keeps_roll_pitch_thrust() {
    let mut a = MatrixAllocator::<4>::quad_x();
    let mask = !(1u16 << 0);
    let cmd = [0.02, -0.02, 0.1, 0.5];
    let (out, st, ach) = run(&mut a, &wrench(cmd[0], cmd[1], cmd[2], cmd[3]), mask);
    assert_eq!(out[0], 0.0);
    assert_eq!(a.solver_mode(), PinvMode::NoYaw);
    for &axis in &[0usize, 1, 3] {
        let err = (ach[axis] - cmd[axis]).abs();
        assert!(
            err < 1e-3,
            "quad axis {axis}: cmd {} ach {} err {err}",
            cmd[axis],
            ach[axis]
        );
    }
    assert!(st.yaw_saturated);
    assert!(!st.roll_saturated && !st.pitch_saturated && !st.thrust_saturated);
}

#[test]
fn quad_x_thrust_saturation_preserves_roll_pitch_and_flags_exact_axes() {
    let mut a = MatrixAllocator::<4>::quad_x();
    // 推力天花板：滚转/俯仰/偏航完整保留，只降推力
    let (out, st, ach) = run(&mut a, &wrench(0.1, 0.05, 0.0, 0.95), 0xFFFF);
    assert!((ach[0] - 0.1).abs() < 1e-4 && (ach[1] - 0.05).abs() < 1e-4);
    assert!(
        (ach[3] - 0.85).abs() < 1e-4,
        "thrust shed to 0.85: {}",
        ach[3]
    );
    assert_eq!(
        st,
        AllocationStatus {
            thrust_saturated: true,
            ..Default::default()
        }
    );
    assert!((out[2] - 1.0).abs() < 1e-5);

    // 推力地板：抬推力保姿态
    let (_, st, ach) = run(&mut a, &wrench(0.1, 0.0, 0.0, 0.02), 0xFFFF);
    assert!((ach[0] - 0.1).abs() < 1e-4 && (ach[3] - 0.1).abs() < 1e-4);
    assert!(st.thrust_saturated && !st.roll_saturated && !st.yaw_saturated);

    // 推力 + 偏航共同饱和：先让推力，再让偏航，滚转/俯仰不动
    let (_, st, ach) = run(&mut a, &wrench(0.3, 0.2, 0.4, 0.5), 0xFFFF);
    assert!((ach[0] - 0.3).abs() < 1e-4 && (ach[1] - 0.2).abs() < 1e-4);
    assert!(ach[2] > 0.0 && ach[2] < 0.4);
    assert!(st.yaw_saturated && !st.roll_saturated && !st.pitch_saturated);

    // 滚转/俯仰本身超出可达范围：按比例缩小，方向保持
    let (out, st, ach) = run(&mut a, &wrench(0.8, 0.4, 0.0, 0.5), 0xFFFF);
    assert!(st.roll_saturated && st.pitch_saturated);
    assert!(
        (ach[0] / ach[1] - 2.0).abs() < 1e-3,
        "roll/pitch ratio kept: {ach:?}"
    );
    for &u in &out[..4] {
        assert!((0.0..=1.0).contains(&u));
    }
}

#[test]
fn thrust_priority_weight_trades_attitude_for_thrust() {
    let mut a = MatrixAllocator::<4>::quad_x().with_thrust_priority(1.0);
    let (_, st, ach) = run(&mut a, &wrench(0.2, 0.0, 0.0, 0.95), 0xFFFF);
    assert!(st.roll_saturated);
    assert!(
        ach[3] > 0.85,
        "thrust kept higher than attitude-priority mode: {}",
        ach[3]
    );
    assert!(ach[0] < 0.2);
}

#[test]
fn custom_geometry_and_coaxial_frames_are_consistent() {
    let geo = [
        MotorGeometry::from_angle_deg(45.0, 1.0),
        MotorGeometry::from_angle_deg(-135.0, 1.0),
        MotorGeometry::from_angle_deg(-45.0, -1.0),
        MotorGeometry::from_angle_deg(135.0, -1.0),
    ];
    let mut c = MatrixAllocator::<4>::custom(&geo);
    let mut q = MatrixAllocator::<4>::quad_x();
    let w = wrench(0.05, 0.05, 0.02, 0.5);
    let (oc, _, ac) = run(&mut c, &w, 0xFFFF);
    let (oq, _, _) = run(&mut q, &w, 0xFFFF);
    for i in 0..4 {
        assert!((oc[i] - oq[i]).abs() < 0.03, "angle-built quad ch{i}");
    }
    assert!((ac[0] - 0.05).abs() < 1e-4 && (ac[3] - 0.5).abs() < 1e-4);

    for mut a in [
        MatrixAllocator::<8>::y6(),
        MatrixAllocator::<8>::quad_plus(),
        MatrixAllocator::<8>::coax_octo(),
    ] {
        let (_, st, ach) = run(&mut a, &w, 0xFFFF);
        assert_eq!(st, AllocationStatus::default());
        for axis in 0..4 {
            let cmd = [0.05, 0.05, 0.02, 0.5][axis];
            assert!(
                (ach[axis] - cmd).abs() < 1e-3,
                "{:?} axis {axis}",
                a.frame()
            );
        }
    }
}

#[test]
fn dynamic_allocator_honors_healthy_mask_and_restores_legacy_mixer() {
    let mut d = DynamicAllocator::from_frame_class(2);
    let w = wrench(0.05, 0.03, 0.0, 0.5);
    let mut out = [0.0; 16];
    d.allocate(&w, &fb(!(1 << 2)), &mut out);
    assert!(matches!(d, DynamicAllocator::Matrix(_)));
    assert_eq!(out[2], 0.0);
    assert_eq!(d.multicopter_motor_count(), 6);
    if let DynamicAllocator::Matrix(m) = &d {
        let ach = m.achieved_wrench(&out);
        assert!((ach[0] - 0.05).abs() < 1e-3 && (ach[1] - 0.03).abs() < 1e-3);
        assert!((ach[3] - 0.5).abs() < 1e-3);
    }
    // 电机恢复 -> 退回原版 HexaX
    d.allocate(&w, &fb(0xFFFF), &mut out);
    assert!(matches!(d, DynamicAllocator::HexaX(_)));

    for (class, count) in [(1u8, 4usize), (3, 8)] {
        let mut d = DynamicAllocator::from_frame_class(class);
        d.allocate(&w, &fb(!1), &mut out);
        assert!(matches!(d, DynamicAllocator::Matrix(_)));
        assert_eq!(out[0], 0.0);
        assert_eq!(d.multicopter_motor_count(), count);
    }

    // 非多旋翼不受电机掩码影响；Y6 / OctaQuad / QuadPlus 走矩阵分配器
    let mut fw = DynamicAllocator::from_frame_class(10);
    fw.allocate(&w, &fb(0), &mut out);
    assert!(matches!(fw, DynamicAllocator::FixedWing(_)));
    for (c, t) in [(1u8, 0u8), (4, 1), (5, 0)] {
        let d = DynamicAllocator::from_frame_class_and_type(c, t);
        assert!(matches!(d, DynamicAllocator::Matrix(_)));
        assert_eq!(d.bipolar_servo_mask(), [false; 16]);
    }
    assert!(matches!(
        DynamicAllocator::from_frame_class_and_type(1, 1),
        DynamicAllocator::QuadX(_)
    ));
}
