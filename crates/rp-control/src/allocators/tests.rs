//! 单一职责：控制分配器单元测试。

use super::*;
use core::f32::consts::FRAC_PI_2;

#[test]
fn hexa_x_allocator_is_orthogonal_and_desaturates() {
    let mut alloc = HexaXAllocator;
    let fb = ActuatorFeedback::default();
    let mut out = [0.0; 16];

    // 悬停 + 正滚转：左侧电机 (M2, M3, M6) 推力高于右侧电机 (M1, M4, M5)
    let w = ControlWrench {
        force_body: [0.0, 0.0, 0.92],
        torque_body: [0.2, 0.0, 0.0],
        aux: [0.0; 4],
    };
    let st = alloc.allocate(&w, &fb, &mut out);
    assert!(st.thrust_saturated);
    assert!((out[1] - out[0] - 0.4).abs() < 1e-5);
    assert!(out[2] > out[4] && out[5] > out[3]);

    // 纯正偏航：CCW 电机 (M2, M4, M5) > CW 电机 (M1, M3, M6)
    let wy = ControlWrench {
        force_body: [0.0, 0.0, 0.5],
        torque_body: [0.0, 0.0, 0.15],
        aux: [0.0; 4],
    };
    alloc.allocate(&wy, &fb, &mut out);
    assert!(out[1] > 0.6 && out[3] > 0.6 && out[4] > 0.6);
    assert!(out[0] < 0.4 && out[2] < 0.4 && out[5] < 0.4);
}

#[test]
fn octo_x_allocator_is_orthogonal_and_desaturates() {
    let mut alloc = OctoXAllocator;
    let fb = ActuatorFeedback::default();
    let mut out = [0.0; 16];

    // 纯俯仰抬头：前部 4 电机 (M1, M3, M5, M7) > 后部 4 电机 (M2, M4, M6, M8)
    let wp = ControlWrench {
        force_body: [0.0, 0.0, 0.5],
        torque_body: [0.0, 0.2, 0.0],
        aux: [0.0; 4],
    };
    let st = alloc.allocate(&wp, &fb, &mut out);
    assert!(!st.thrust_saturated);
    let front_sum = out[0] + out[2] + out[4] + out[6];
    let rear_sum = out[1] + out[3] + out[5] + out[7];
    assert!(front_sum > rear_sum + 0.8);

    // 高油门天花板去饱和保持完整差动
    let wsat = ControlWrench {
        force_body: [0.0, 0.0, 0.98],
        torque_body: [0.2, 0.0, 0.0],
        aux: [0.0; 4],
    };
    let st2 = alloc.allocate(&wsat, &fb, &mut out);
    assert!(st2.thrust_saturated);
    assert!((out[5] - out[2] - 0.369_551_8).abs() < 1e-4);
}

#[test]
fn fixed_wing_allocator_maps_surfaces_throttle_and_flaperon() {
    let mut alloc = FixedWingAllocator::default();
    let mut out = [0.0; 16];
    let w = ControlWrench {
        force_body: [0.7, 0.0, 0.0],
        torque_body: [0.4, -0.3, 0.2],
        aux: [0.0, 0.4, 0.0, 0.0], // flaperon flap = 0.4 * 0.5 = 0.2
    };
    let st = alloc.allocate(&w, &ActuatorFeedback::default(), &mut out);
    assert!(!st.roll_saturated && !st.thrust_saturated);
    assert!((out[0] - 0.6).abs() < 1e-5); // Ail L = +0.4 + 0.2
    assert!((out[1] - (-0.3)).abs() < 1e-5); // Elevator
    assert!((out[2] - 0.7).abs() < 1e-5); // Throttle
    assert!((out[3] - 0.2).abs() < 1e-5); // Rudder
    assert!((out[4] - (-0.2)).abs() < 1e-5); // Ail R = -0.4 + 0.2
}

#[test]
fn vtol_quadplane_blends_smoothly_between_mc_and_fw() {
    let mut alloc = VtolQuadPlaneAllocator::default();
    let fb = ActuatorFeedback::default();
    let mut out_mc = [0.0; 16];
    let mut out_mid = [0.0; 16];
    let mut out_fw = [0.0; 16];

    let base = ControlWrench {
        force_body: [0.6, 0.0, 0.5],
        torque_body: [0.3, 0.2, 0.1],
        aux: [0.0, 0.0, 0.0, 0.0],
    };
    alloc.allocate(&base, &fb, &mut out_mc);
    assert!(out_mc[0] > 0.1 && out_mc[4].abs() < 1e-6);

    let mid = ControlWrench {
        aux: [0.5, 0.0, 0.0, 0.0],
        ..base
    };
    alloc.allocate(&mid, &fb, &mut out_mid);
    assert!(out_mid[0] > 0.0 && out_mid[0] < out_mc[0]);
    assert!((out_mid[4] - 0.15).abs() < 1e-5);

    let fw = ControlWrench {
        aux: [1.0, 0.0, 0.0, 0.0],
        ..base
    };
    alloc.allocate(&fw, &fb, &mut out_fw);
    assert!(out_fw[0].abs() < 1e-6 && out_fw[1].abs() < 1e-6);
    assert!((out_fw[4] - 0.3).abs() < 1e-5);
    assert!((out_fw[5] - 0.2).abs() < 1e-5);
    assert!((out_fw[6] - 0.6).abs() < 1e-5);
    assert!((out_fw[7] - 0.1).abs() < 1e-5);
}

#[test]
fn vtol_tiltrotor_blends_motors_servos_and_surfaces() {
    let mut alloc = VtolTiltrotorAllocator::default();
    let fb = ActuatorFeedback::default();
    let mut out_hover = [0.0; 16];
    let mut out_cruise = [0.0; 16];

    // 纯悬停 (tilt = 0): 后升力电机激活、倾转舵机在 -1 附近并产生差动偏航、气动舵面归零
    let w_hover = ControlWrench {
        force_body: [0.0, 0.0, 0.55],
        torque_body: [0.1, 0.0, 0.4],
        aux: [0.0; 4],
    };
    alloc.allocate(&w_hover, &fb, &mut out_hover);
    assert!(out_hover[2] > 0.5);
    assert!(
        out_hover[3] > out_hover[4],
        "hover yaw should tilt left/right differentially"
    );
    assert!(out_hover[5].abs() < 1e-6);

    // 纯前飞 (tilt = PI/2): 后升力电机关闭、两倾转舵机到位 +1.0、副翼/升降舵/方向舵全权激活
    let w_cruise = ControlWrench {
        force_body: [0.65, 0.0, 0.0],
        torque_body: [0.3, -0.2, 0.2],
        aux: [FRAC_PI_2, 0.0, 0.0, 0.0],
    };
    alloc.allocate(&w_cruise, &fb, &mut out_cruise);
    assert!(out_cruise[2] < 1e-4);
    assert!((out_cruise[3] - 1.0).abs() < 1e-4 && (out_cruise[4] - 1.0).abs() < 1e-4);
    assert!(
        out_cruise[0] > out_cruise[1],
        "differential thrust assists yaw in FW"
    );
    assert!((out_cruise[5] - 0.3).abs() < 1e-4);
    assert!((out_cruise[6] - (-0.2)).abs() < 1e-4);
    assert!((out_cruise[7] - 0.2).abs() < 1e-4);
}

#[test]
fn helicopter_ccpm_swashplate_decouples_collective_roll_pitch() {
    let mut alloc = HelicopterSwashplateAllocator::default();
    let fb = ActuatorFeedback::default();
    let mut out = [0.0; 16];

    // 中位总距 (0.5 -> 0.0) + 纯俯仰 (+0.4) -> 3 个斜盘舵机和为 0（零总距耦合）
    let wp = ControlWrench {
        force_body: [0.0, 0.0, 0.5],
        torque_body: [0.0, 0.4, 0.25],
        aux: [0.0; 4],
    };
    alloc.allocate(&wp, &fb, &mut out);
    assert!((out[0] + out[1] + out[2]).abs() < 1e-5);
    assert!((out[3] - 0.25).abs() < 1e-5);
    assert!((out[4] - 0.75).abs() < 1e-5);

    // 纯滚转：s1 = -s2, s3 = 0
    let wr = ControlWrench {
        force_body: [0.0, 0.0, 0.5],
        torque_body: [0.5, 0.0, 0.0],
        aux: [0.0; 4],
    };
    alloc.allocate(&wr, &fb, &mut out);
    assert!((out[0] + out[1]).abs() < 1e-5);
    assert!(out[0] > 0.4 && out[2].abs() < 1e-5);
}

#[test]
fn rover_boat_supports_skid_steer_and_ackermann() {
    let fb = ActuatorFeedback::default();
    let mut out = [0.0; 16];
    let w = ControlWrench {
        force_body: [0.8, 0.0, 0.0],
        torque_body: [0.0, 0.0, 0.4],
        aux: [0.0; 4],
    };

    let mut skid = RoverBoatAllocator::new(DriveMode::SkidSteer);
    let st = skid.allocate(&w, &fb, &mut out);
    assert!(st.thrust_saturated);
    assert!((out[0] - 1.0).abs() < 1e-5); // normalized 1.2/1.2
    assert!((out[1] - (0.4 / 1.2)).abs() < 1e-5);

    let mut ack = RoverBoatAllocator::new(DriveMode::Ackermann);
    let st2 = ack.allocate(&w, &fb, &mut out);
    assert!(!st2.thrust_saturated);
    assert!((out[0] - 0.4).abs() < 1e-5);
    assert!((out[1] - 0.8).abs() < 1e-5);
}

#[test]
fn submarine_6dof_allocator_decouples_all_six_axes() {
    let mut alloc = Submarine6DofAllocator;
    let fb = ActuatorFeedback::default();
    let mut out = [0.0; 16];

    // 纯横荡 (+Fy 右移)：T2,T3 正推，T1,T4 反推；垂直推进器全为 0
    let sway = ControlWrench {
        force_body: [0.0, 0.5, 0.0],
        torque_body: [0.0; 3],
        aux: [0.0; 4],
    };
    alloc.allocate(&sway, &fb, &mut out);
    assert!((out[0] + 0.5).abs() < 1e-5 && (out[3] + 0.5).abs() < 1e-5);
    assert!((out[1] - 0.5).abs() < 1e-5 && (out[2] - 0.5).abs() < 1e-5);
    assert!(out[4..8].iter().all(|&v| v.abs() < 1e-6));

    // 垂直垂荡 + 滚转 + 俯仰组合测试
    let vert = ControlWrench {
        force_body: [0.0, 0.0, 0.6],
        torque_body: [0.3, 0.3, 0.0],
        aux: [0.0; 4],
    };
    let st = alloc.allocate(&vert, &fb, &mut out);
    assert!(st.thrust_saturated); // T6 = 0.6+0.3+0.3 = 1.2 -> normalized
    assert!((out[5] - 1.0).abs() < 1e-5);
}

#[test]
fn antenna_tracker_and_dynamic_allocator_dispatch_all_vehicle_classes() {
    let classes = [
        VehicleClass::QuadCopter,
        VehicleClass::TiltTricopter,
        VehicleClass::Helicopter,
        VehicleClass::FixedWing,
        VehicleClass::VtolTiltrotor,
        VehicleClass::VtolQuadPlane,
        VehicleClass::Rover,
        VehicleClass::Boat,
        VehicleClass::Submarine,
        VehicleClass::AntennaTracker,
    ];
    let w = ControlWrench {
        force_body: [0.5, 0.1, 0.5],
        torque_body: [0.1, -0.2, 0.3],
        aux: [0.5, 0.0, 0.0, 0.0],
    };
    let fb = ActuatorFeedback::default();
    for class in classes {
        let mut dyn_alloc = DynamicAllocator::from_vehicle_class(class);
        let mask = dyn_alloc.bipolar_servo_mask();
        let mut out = [0.0; 16];
        let _ = dyn_alloc.allocate(&w, &fb, &mut out);
        for i in 0..16 {
            assert!(out[i].is_finite());
            if mask[i] {
                assert!((-1.0..=1.0).contains(&out[i]));
            } else {
                assert!((0.0..=1.0).contains(&out[i]));
            }
        }
    }

    // 验证 FRAME_CLASS=2/3 分别派发至 HexaX 与 OctoX
    assert!(matches!(
        DynamicAllocator::from_frame_class(2),
        DynamicAllocator::HexaX(_)
    ));
    assert!(matches!(
        DynamicAllocator::from_frame_class(3),
        DynamicAllocator::OctoX(_)
    ));

    // 天线跟踪器直接验证 Pan/Tilt 输出
    let mut tracker = DynamicAllocator::from_vehicle_class(VehicleClass::AntennaTracker);
    let mut out = [0.0; 16];
    tracker.allocate(&w, &fb, &mut out);
    assert!((out[0] - 0.3).abs() < 1e-5);
    assert!((out[1] - (-0.2)).abs() < 1e-5);
}
