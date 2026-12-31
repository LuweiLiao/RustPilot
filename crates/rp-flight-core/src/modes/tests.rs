//! Unit tests for the flight-mode facade.

use super::*;
use crate::mission::{MissionItem, RallyPoint};
use core::f32::consts::{FRAC_PI_2, PI};
use rp_math::Vec3;

fn healthy_state(pos: [f32; 3], vel: [f32; 3], pos_ok: bool) -> VehicleState {
    VehicleState {
        att_b2n: Quat::identity(),
        pos_ned: Vec3::new(pos[0], pos[1], pos[2]),
        vel_ned: Vec3::new(vel[0], vel[1], vel[2]),
        airspeed_mps: Some(libm::sqrtf(vel[0] * vel[0] + vel[1] * vel[1])),
        attitude_healthy: true,
        position_healthy: pos_ok,
        ..Default::default()
    }
}

#[test]
fn mode_prerequisites_guard_gps_modes_and_allow_non_gps_modes() {
    let mut mgr = FlightModeManager::new(FlightMode::Stabilize);
    let no_gps = healthy_state([0.0, 0.0, -5.0], [0.0; 3], false);
    let with_gps = healthy_state([0.0, 0.0, -5.0], [0.0; 3], true);

    // 无 GPS 时允许 AltHold / Acro / QHover，拒绝 Loiter / Auto / Rtl
    assert!(mgr.set_mode(FlightMode::AltHold, &no_gps));
    assert!(mgr.set_mode(FlightMode::QHover, &no_gps));
    assert!(!mgr.set_mode(FlightMode::Loiter, &no_gps));
    assert!(!mgr.set_mode(FlightMode::Auto, &no_gps));
    assert!(!mgr.set_mode(FlightMode::Rtl, &no_gps));

    // 位置健康后允许进入 Loiter / Auto / Rtl
    assert!(mgr.set_mode(FlightMode::Loiter, &with_gps));
    assert!(mgr.set_mode(FlightMode::Auto, &with_gps));
    assert!(mgr.set_mode(FlightMode::Rtl, &with_gps));
}

#[test]
fn rtl_failsafe_progresses_past_climb_without_resetting() {
    let params = CoreParams::default();
    let rc = RcInput::default();
    let mut mgr = FlightModeManager::new(FlightMode::Stabilize);
    let home = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
    mgr.set_home_from_state(&home, 0, 0, 0.0);
    let far = healthy_state([40.0, 0.0, -15.0], [0.0; 3], true);
    mgr.apply_failsafe_action(
        FailsafeAction::ReturnToLaunch,
        &far,
        VehicleClass::QuadCopter,
    );
    assert_eq!(mgr.mode(), FlightMode::Rtl);
    mgr.apply_failsafe_action(
        FailsafeAction::ReturnToLaunch,
        &far,
        VehicleClass::QuadCopter,
    );
    let _ = mgr.update(
        0.002,
        VehicleClass::QuadCopter,
        &rc,
        &far,
        &params,
        FailsafeAction::ReturnToLaunch,
    );
    assert_eq!(mgr.rtl_phase(), RtlPhase::Cruise);
    let near = healthy_state([0.0, 0.0, -15.0], [0.0; 3], true);
    for _ in 0..2 {
        mgr.apply_failsafe_action(
            FailsafeAction::ReturnToLaunch,
            &near,
            VehicleClass::QuadCopter,
        );
        let _ = mgr.update(
            0.002,
            VehicleClass::QuadCopter,
            &rc,
            &near,
            &params,
            FailsafeAction::ReturnToLaunch,
        );
    }
    assert_eq!(mgr.rtl_phase(), RtlPhase::DescendLand);
    let landed = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
    for _ in 0..600 {
        mgr.apply_failsafe_action(
            FailsafeAction::ReturnToLaunch,
            &landed,
            VehicleClass::QuadCopter,
        );
        let _ = mgr.update(
            0.002,
            VehicleClass::QuadCopter,
            &rc,
            &landed,
            &params,
            FailsafeAction::ReturnToLaunch,
        );
    }
    assert!(mgr.take_auto_disarm_request());
}

#[test]
fn throw_mode_latches_target_altitude_without_runaway() {
    let params = CoreParams::default();
    let rc = RcInput::default();
    let state = healthy_state([0.0, 0.0, -10.0], [4.0, 0.0, 0.0], true);
    let mut mgr = FlightModeManager::new(FlightMode::Throw);
    let _ = mgr.update(
        0.2,
        VehicleClass::QuadCopter,
        &rc,
        &state,
        &params,
        FailsafeAction::None,
    );
    let target = mgr.target_alt_m;
    assert!((target - 15.0).abs() < 1e-5);
    for _ in 0..10 {
        let _ = mgr.update(
            0.002,
            VehicleClass::QuadCopter,
            &rc,
            &state,
            &params,
            FailsafeAction::None,
        );
    }
    assert!((mgr.target_alt_m - target).abs() < 1e-5);
}

#[test]
fn flight_mode_manager_covers_stabilize_althold_loiter_auto_rtl_land_fbwa_qhover() {
    let params = CoreParams::default();
    let rc_neutral = RcInput {
        throttle: 0.5,
        ..Default::default()
    };

    // 1. Stabilize
    let mut mgr = FlightModeManager::new(FlightMode::Stabilize);
    let st = healthy_state([0.0, 0.0, -10.0], [0.0; 3], true);
    let rc_roll = RcInput {
        roll: 0.5,
        pitch: -0.25,
        throttle: 0.6,
        ..Default::default()
    };
    let sp_stab = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_roll,
        &st,
        &params,
        FailsafeAction::None,
    );
    let e_stab = sp_stab.target_euler_for_telemetry();
    assert!(e_stab.roll > 0.2);
    assert!(e_stab.pitch < -0.1);
    assert!((sp_stab.collective_thrust - 0.6).abs() < 1e-5);

    // 2. AltHold：载具掉高到 8m（目标 10m）-> 油门高于悬停 0.5
    assert!(mgr.set_mode(FlightMode::AltHold, &st));
    let st_low = healthy_state([0.0, 0.0, -8.0], [0.0; 3], true);
    let sp_alt = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &st_low,
        &params,
        FailsafeAction::None,
    );
    assert!(sp_alt.collective_thrust > 0.55);

    // 3. Loiter：载具漂移至南边 -5m -> 期望推力向量 (-body_z) 应指向北偏上
    assert!(mgr.set_mode(FlightMode::Loiter, &st));
    let st_drift = healthy_state([-5.0, 0.0, -10.0], [0.0; 3], true);
    let sp_loit = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &st_drift,
        &params,
        FailsafeAction::None,
    );
    assert!(
        sp_loit.target_att.body_z_in_to()[0] < -0.05,
        "thrust should tilt North"
    );
    assert!(sp_loit.target_euler_for_telemetry().pitch < -0.05);

    // 4. Auto：依次执行 WP0(20,0,15) -> WP1(20,20,15)
    let ground_home = healthy_state([0.0, 0.0, 0.0], [0.0; 3], true);
    mgr.set_home_from_state(&ground_home, 300_000_000, 1_200_000_000, 0.0);
    assert!(mgr.mission.set_expected_count(2));
    assert!(mgr
        .mission
        .set_item(MissionItem::local_ned_waypoint(0, 20.0, 0.0, 15.0)));
    assert!(mgr
        .mission
        .set_item(MissionItem::local_ned_waypoint(1, 20.0, 20.0, 15.0)));
    assert!(mgr.set_mode(FlightMode::Auto, &st));
    let sp_wp0 = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &st,
        &params,
        FailsafeAction::None,
    );
    assert!(
        sp_wp0.target_euler_for_telemetry().pitch < -0.05,
        "should pitch forward toward WP0"
    );
    // 到达 WP0 后自动推进至 WP1
    let at_wp0 = healthy_state([20.0, 0.0, -15.0], [0.0; 3], true);
    let _ = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &at_wp0,
        &params,
        FailsafeAction::None,
    );
    assert_eq!(mgr.mission.current_index(), 1);

    // 5. RTL（含备降点）：先爬升至 rtl_altitude -> 巡航返航 -> 到达后降落
    mgr.rally.add(RallyPoint::from_ned(100.0, 0.0, -15.0));
    let far_state = healthy_state([95.0, 0.0, -5.0], [0.0; 3], true);
    assert!(mgr.set_mode(FlightMode::Rtl, &far_state));
    assert_eq!(mgr.rtl_phase(), RtlPhase::Climb);
    let sp_climb = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &far_state,
        &params,
        FailsafeAction::None,
    );
    assert!(
        sp_climb.collective_thrust > 0.6,
        "RTL climb should command high thrust"
    );
    // 爬升到位后切入 Cruise，紧接着位于备降点附近切入 DescendLand
    let high_near_rally = healthy_state([99.5, 0.0, -16.0], [0.0; 3], true);
    let _ = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &high_near_rally,
        &params,
        FailsafeAction::None,
    );
    assert_eq!(mgr.rtl_phase(), RtlPhase::Cruise);
    let _ = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &high_near_rally,
        &params,
        FailsafeAction::None,
    );
    assert_eq!(mgr.rtl_phase(), RtlPhase::DescendLand);

    // 6. Land + Failsafe 无 GPS 降级
    let no_gps = healthy_state([0.0, 0.0, -5.0], [0.0; 3], false);
    let sp_land = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &no_gps,
        &params,
        FailsafeAction::ReturnToLaunch,
    );
    assert_eq!(mgr.mode(), FlightMode::Land);
    assert!(
        sp_land.collective_thrust < 0.5,
        "Land mode should descend below hover throttle"
    );

    // 7. FixedWing FBWA & Cruise
    let mut fw_mgr = FlightModeManager::new(FlightMode::Fbwa);
    let fw_st = healthy_state([0.0, 0.0, -50.0], [18.0, 0.0, 0.0], true);
    let sp_fbwa = fw_mgr.update(
        0.02,
        VehicleClass::FixedWing,
        &RcInput {
            roll: 0.5,
            pitch: 0.25,
            throttle: 0.7,
            ..Default::default()
        },
        &fw_st,
        &params,
        FailsafeAction::None,
    );
    assert!(sp_fbwa.target_euler_for_telemetry().roll > 0.3);
    assert!(sp_fbwa.forward_thrust > 0.65);
    assert!(sp_fbwa.collective_thrust.abs() < 1e-6);

    assert!(fw_mgr.set_mode(FlightMode::Cruise, &fw_st));
    let sp_cruise = fw_mgr.update(
        0.02,
        VehicleClass::FixedWing,
        &rc_neutral,
        &fw_st,
        &params,
        FailsafeAction::None,
    );
    assert!(sp_cruise.forward_thrust > 0.2);

    // 8. VTOL QHover & QLoiter & QRtl
    let mut vtol_mgr = FlightModeManager::new(FlightMode::QHover);
    let vtol_st = healthy_state([0.0, 0.0, -10.0], [0.0; 3], true);
    assert!(vtol_mgr.set_mode(FlightMode::QHover, &vtol_st));
    let sp_qhover = vtol_mgr.update(
        0.02,
        VehicleClass::VtolQuadPlane,
        &rc_neutral,
        &vtol_st,
        &params,
        FailsafeAction::None,
    );
    assert!(sp_qhover.collective_thrust > 0.3);
    assert!(sp_qhover.tilt_angle_rad < 0.05);

    assert!(vtol_mgr.set_mode(FlightMode::QLoiter, &vtol_st));
    let sp_qloiter = vtol_mgr.update(
        0.02,
        VehicleClass::VtolTiltrotor,
        &rc_neutral,
        &vtol_st,
        &params,
        FailsafeAction::None,
    );
    assert!(sp_qloiter.collective_thrust > 0.3);

    // 9. GeoFence 越界自动接管进入 RTL
    let mut fence_mgr = FlightModeManager::new(FlightMode::Stabilize);
    fence_mgr.fence.config.enabled = true;
    fence_mgr.fence.config.max_radius_m = 50.0;
    let outside = healthy_state([80.0, 0.0, -10.0], [0.0; 3], true);
    let _ = fence_mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc_neutral,
        &outside,
        &params,
        FailsafeAction::None,
    );
    assert!(fence_mgr.last_fence_breach().max_radius);
    assert_eq!(fence_mgr.mode(), FlightMode::Rtl);
}

#[test]
fn full_attitude_modes_have_zero_singularity_at_90deg_pitch_and_180deg_inverted() {
    let params = CoreParams::default();
    let rc = RcInput {
        roll: 0.2,
        pitch: 0.1,
        throttle: 0.5,
        ..Default::default()
    };

    // +90° 垂直仰角（传统欧拉角万向节锁奇点）
    let mut st_vert = healthy_state([0.0, 0.0, -15.0], [0.0; 3], true);
    st_vert.att_b2n = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);

    // 180° 倒飞态
    let mut st_inv = healthy_state([0.0, 0.0, -15.0], [0.0; 3], true);
    st_inv.att_b2n = Quat::from_axis_angle([1.0, 0.0, 0.0], PI);

    let mut mgr = FlightModeManager::new(FlightMode::Acro);
    let sp_acro = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc,
        &st_vert,
        &params,
        FailsafeAction::None,
    );
    assert_eq!(sp_acro.attitude_mode, AttitudeControlMode::RateOnly);
    assert!(sp_acro.target_att.is_finite());

    assert!(mgr.set_mode(FlightMode::Stabilize, &st_inv));
    let sp_stab = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc,
        &st_inv,
        &params,
        FailsafeAction::None,
    );
    assert!(sp_stab.target_att.is_finite());

    assert!(mgr.set_mode(FlightMode::Guided, &st_vert));
    let q_tailsitter = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
    mgr.set_guided_attitude(q_tailsitter, 0.55, AttitudeControlMode::GeometricSo3);
    let sp_g = mgr.update(
        0.02,
        VehicleClass::QuadCopter,
        &rc,
        &st_vert,
        &params,
        FailsafeAction::None,
    );
    assert_eq!(sp_g.attitude_mode, AttitudeControlMode::GeometricSo3);
    assert!(sp_g.target_att.angle_to(q_tailsitter) < 1e-5);

    let target_pose =
        DualQuat::from_rotation_translation(q_tailsitter, Vec3::new(10.0, -4.0, -20.0));
    mgr.set_guided_pose_se3(target_pose);
    let recovered = mgr.guided_pose_se3();
    assert!(recovered.real.angle_to(q_tailsitter) < 1e-5);
    assert!((recovered.translation() - target_pose.translation()).norm() < 1e-4);
}
