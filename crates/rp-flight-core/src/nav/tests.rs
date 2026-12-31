//! `nav` 各控制器的单元测试。

use super::*;
use core::f32::consts::FRAC_1_SQRT_2;
use rp_math::{clamp_f32, wrap_pi};

#[test]
fn multicopter_nav_converges_position_and_altitude_and_detects_landing() {
    let mut nav = MulticopterNavController::default();
    let mut pos = [0.0f32, 0.0];
    let mut vel = [0.0f32, 0.0];
    let mut alt = 0.0f32;
    let mut climb = 0.0f32;
    let dt = 0.02f32;

    // 模拟飞往 (10m N, -6m E, 12m Alt)
    for _ in 0..600 {
        let (roll, pitch) = nav.update_horizontal_pos(dt, [10.0, -6.0], pos, vel, 0.0, 4.0);
        let thr = nav.update_altitude(dt, 12.0, alt, climb, libm::cosf(roll) * libm::cosf(pitch));

        // 简化质点运动学
        let acc_n = -GRAVITY_MPS2 * libm::tanf(pitch);
        let acc_e = GRAVITY_MPS2 * libm::tanf(roll);
        let acc_up = (thr / 0.55 - 1.0) * GRAVITY_MPS2; // 真实悬停油门为 0.55（验证自适应学习）
        vel[0] += acc_n * dt;
        vel[1] += acc_e * dt;
        pos[0] += vel[0] * dt;
        pos[1] += vel[1] * dt;
        climb += acc_up * dt;
        alt += climb * dt;
    }
    assert!(
        (pos[0] - 10.0).abs() < 0.3,
        "north pos failed to converge: {}",
        pos[0]
    );
    assert!(
        (pos[1] + 6.0).abs() < 0.3,
        "east pos failed to converge: {}",
        pos[1]
    );
    assert!(
        (alt - 12.0).abs() < 0.4,
        "altitude failed to converge: {alt}"
    );
    assert!(
        nav.hover_throttle() > 0.51,
        "hover throttle should adapt toward true 0.55, got {}",
        nav.hover_throttle()
    );

    // 着陆检测器：低垂速 + 低油门持续 > 1s 触发着陆
    let mut land = LandingDetector::default();
    for _ in 0..40 {
        assert!(!land.update(0.02, 0.05, 0.2, 0.5));
    }
    for _ in 0..20 {
        land.update(0.02, 0.05, 0.2, 0.5);
    }
    assert!(land.is_landed());
}

#[test]
fn multicopter_nav_quaternion_thrust_vector_converges_without_euler() {
    let mut nav = MulticopterNavController::default();
    let mut pos = [0.0f32, 0.0];
    let mut vel = [0.0f32, 0.0];
    let mut alt = 0.0f32;
    let mut climb = 0.0f32;
    let dt = 0.02f32;
    // 机头朝向东南偏南 135°（验证任意航向无欧拉角解算精确性）
    let heading = [-FRAC_1_SQRT_2, FRAC_1_SQRT_2];

    for _ in 0..600 {
        let q_des = nav.update_horizontal_pos_quat(dt, [12.0, -8.0], pos, vel, heading, 4.5);
        let bz = q_des.body_z_in_to();
        let thr = nav.update_altitude(dt, 10.0, alt, climb, bz[2]);

        // 推力方向沿 -body_z，净推力加速度 = (thr / 0.5) * g * (-bz) + [0, 0, g]
        let thrust_accel = (thr / 0.5) * GRAVITY_MPS2;
        let acc_n = -bz[0] * thrust_accel;
        let acc_e = -bz[1] * thrust_accel;
        let acc_up = bz[2] * thrust_accel - GRAVITY_MPS2;
        vel[0] += acc_n * dt;
        vel[1] += acc_e * dt;
        pos[0] += vel[0] * dt;
        pos[1] += vel[1] * dt;
        climb += acc_up * dt;
        alt += climb * dt;
    }
    assert!((pos[0] - 12.0).abs() < 0.3, "north={}", pos[0]);
    assert!((pos[1] + 8.0).abs() < 0.3, "east={}", pos[1]);
    assert!((alt - 10.0).abs() < 0.3, "alt={alt}");
}

#[test]
fn l1_controller_converges_cross_track_error_to_zero() {
    let mut l1 = L1Controller::default();
    // 航段正北方向 (0,0) -> (500,0)；飞机初始位于航线右侧 25m，向北以 18 m/s 飞行
    let mut pos = [0.0f32, 25.0];
    let mut heading = 0.0f32;
    let speed = 18.0f32;
    let dt = 0.05f32;

    // 初始应在航线右侧 -> 横偏距 > 0 -> 需求左坡度 (roll < 0)
    let init_roll = l1.update_waypoint([0.0, 0.0], [500.0, 0.0], pos, [speed, 0.0]);
    assert!(l1.cross_track_error_m() > 20.0);
    assert!(
        init_roll < -0.05,
        "expected left bank to rejoin track, got {init_roll}"
    );

    // 闭环协调转弯仿真 25 秒，验证横偏收敛至 < 1m
    for _ in 0..500 {
        let vel = [speed * libm::cosf(heading), speed * libm::sinf(heading)];
        let roll = l1.update_waypoint([0.0, 0.0], [1000.0, 0.0], pos, vel);
        let yaw_rate = GRAVITY_MPS2 * libm::tanf(roll) / speed;
        heading = wrap_pi(heading + yaw_rate * dt);
        pos[0] += speed * libm::cosf(heading) * dt;
        pos[1] += speed * libm::sinf(heading) * dt;
    }
    assert!(
        libm::fabsf(pos[1]) < 1.0,
        "L1 cross-track failed to converge: east={} m",
        pos[1]
    );
}

#[test]
fn tecs_controls_altitude_and_airspeed_with_correct_energy_signs() {
    let mut tecs = TecsController::default();
    let dt = 0.05f32;

    // 1. 瞬态符号验证：高度过低且空速正常 -> 油门增加 + 抬头爬升
    let low_alt = tecs.update(dt, 100.0, 16.0, 80.0, 0.0, 16.0);
    assert!(
        low_alt.throttle > 0.65,
        "expected high throttle for climb: {}",
        low_alt.throttle
    );
    assert!(
        low_alt.pitch_rad > 0.05,
        "expected nose-up pitch for climb: {}",
        low_alt.pitch_rad
    );

    // 2. 欠速保护：空速低于安全下限时即使高度略低也优先低头增速
    let mut tecs_stall = TecsController::default();
    let slow = tecs_stall.update(dt, 100.0, 16.0, 95.0, 0.0, 9.5);
    assert!(
        slow.pitch_rad < -0.02,
        "underspeed must pitch nose down: {}",
        slow.pitch_rad
    );
    assert!(slow.throttle > 0.7);

    // 3. 闭环点质点固定翼仿真：从 (alt=60m, V=13m/s) 收敛至 (alt=100m, V=18m/s)
    let mut tecs_sim = TecsController::default();
    let mut alt = 60.0f32;
    let mut v = 13.0f32;
    let mut climb = 0.0f32;
    for _ in 0..800 {
        let out = tecs_sim.update(dt, 100.0, 18.0, alt, climb, v);
        let gamma = out.pitch_rad;
        // 推阻近似模型：巡航油门 0.55 平衡 16 m/s 阻力
        let thrust_acc = (out.throttle - 0.55 * (v / 16.0) * (v / 16.0)) * 5.0;
        let v_dot = thrust_acc - GRAVITY_MPS2 * libm::sinf(gamma);
        v = clamp_f32(v + v_dot * dt, 5.0, 40.0);
        climb = v * libm::sinf(gamma);
        alt += climb * dt;
    }
    assert!(
        (alt - 100.0).abs() < 2.5,
        "TECS altitude failed to converge: {alt}"
    );
    assert!(
        (v - 18.0).abs() < 1.2,
        "TECS airspeed failed to converge: {v}"
    );
}

#[test]
fn fixed_wing_landing_runs_approach_flare_rollout_and_complete() {
    let mut landing = FixedWingLandingController {
        config: FixedWingLandingConfig {
            flare_altitude_m: 5.0,
            flare_time_s: 0.2,
            rollout_time_s: 0.2,
            ..FixedWingLandingConfig::default()
        },
        ..FixedWingLandingController::default()
    };
    assert_eq!(
        landing.update(0.05, 40.0, 14.0, 100.0).phase,
        FixedWingLandingPhase::Approach
    );
    assert_eq!(
        landing.update(0.05, 4.0, 12.0, 20.0).phase,
        FixedWingLandingPhase::Flare
    );
    let _ = landing.update(0.25, 1.0, 10.0, 5.0);
    assert_eq!(
        landing.update(0.25, 0.5, 8.0, 1.0).phase,
        FixedWingLandingPhase::Complete
    );
}

#[test]
fn vtol_transition_manager_blends_smoothly_and_protects_against_stall() {
    let mut vtol = VtolTransitionManager::default();
    assert_eq!(vtol.phase(), VtolPhase::Multicopter);

    // 请求前飞过渡：空速逐步从 0 -> 16 m/s 加速，权重应平滑递增到 1.0 并进入 FixedWing
    vtol.request_fixed_wing();
    assert_eq!(vtol.phase(), VtolPhase::TransitionToFw);
    let mut prev_w = 0.0f32;
    for step in 0..60 {
        let ias = (step as f32) * 0.3;
        let b = vtol.update(0.05, Some(ias));
        assert!(b.fw_weight >= prev_w - 1e-5);
        assert!((b.fw_weight + b.mc_weight - 1.0).abs() < 1e-5);
        prev_w = b.fw_weight;
    }
    assert_eq!(vtol.phase(), VtolPhase::FixedWing);
    assert!((vtol.fw_weight() - 1.0).abs() < 1e-5);

    // 请求回转多旋翼：减速回悬停
    vtol.request_multicopter();
    assert_eq!(vtol.phase(), VtolPhase::TransitionToMc);
    for step in 0..80 {
        let ias = (16.0 - (step as f32) * 0.25).max(0.0);
        let _ = vtol.update(0.05, Some(ias));
    }
    assert_eq!(vtol.phase(), VtolPhase::Multicopter);
    assert!(vtol.fw_weight() < 1e-5);

    // 失速保护：过渡超时但空速始终停留在 5 m/s -> 自动退回多旋翼
    vtol.request_fixed_wing();
    for _ in 0..200 {
        let _ = vtol.update(0.05, Some(5.0));
    }
    assert!(matches!(
        vtol.phase(),
        VtolPhase::TransitionToMc | VtolPhase::Multicopter
    ));
}
