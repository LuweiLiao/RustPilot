use super::*;
use crate::RigidBodyPlant;
use rp_ap_compat::mavlink_ardupilot::MAV_CMD_NAV_TAKEOFF;
use rp_ap_compat::{
    encode_command_long, encode_mavlink_v2, CRC_EXTRA_SET_ATTITUDE_TARGET,
    CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED, MAV_CMD_COMPONENT_ARM_DISARM,
    MSG_ID_SET_ATTITUDE_TARGET, MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
};
use rp_vehicles::FlightMode;

#[test]
fn ardu_sitl_arms_takes_off_and_climbs_autonomously_in_guided_mode() {
    let mut sitl = ArduSitl::new(
        1,
        SitlHome::default(),
        PhysicsBackend::Internal(RigidBodyPlant::on_ground_level()),
    );
    // 1. 先稳定 0.5s
    for _ in 0..250 {
        sitl.step_once().unwrap();
    }
    // 2. 通过标准 MAVLink COMMAND_LONG 解锁 + 起飞到 12m
    let mut cmd = [0u8; 64];
    let n = encode_command_long(
        255,
        0,
        1,
        1,
        1,
        MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut cmd,
    )
    .unwrap();
    sitl.handle_inbound_frame(&cmd[..n]);
    assert!(sitl.is_armed());

    let n2 = encode_command_long(
        255,
        0,
        2,
        1,
        1,
        MAV_CMD_NAV_TAKEOFF,
        0,
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 12.0],
        &mut cmd,
    )
    .unwrap();
    sitl.handle_inbound_frame(&cmd[..n2]);
    assert_eq!(sitl.mode(), FlightMode::Guided);

    // 3. 推进 10 秒仿真（5000 步）
    for _ in 0..5000 {
        sitl.step_once().unwrap();
    }
    let alt = sitl.altitude_rel_m();
    assert!(
        (alt - 12.0).abs() < 2.5,
        "expected SITL Guided takeoff near 12m, got {alt:.2}m (truth z={:.2})",
        sitl.truth_pos_ned()[2]
    );
    // 验证 DataFlash 黑匣子包含有效 FMT 魔数头
    assert_eq!(&sitl.blackbox.ram_bytes()[0..3], &[0xA3, 0x95, 0x80]);
}

#[test]
fn common_offboard_messages_enter_quaternion_and_local_position_guidance() {
    let mut sitl = ArduSitl::new(
        1,
        SitlHome::default(),
        PhysicsBackend::Internal(RigidBodyPlant::on_ground_level()),
    );
    let mut payload = [0u8; 39];
    payload[0..4].copy_from_slice(&10u32.to_le_bytes());
    payload[4..8].copy_from_slice(&1.0f32.to_le_bytes());
    payload[8..12].copy_from_slice(&0.0f32.to_le_bytes());
    payload[12..16].copy_from_slice(&0.0f32.to_le_bytes());
    payload[16..20].copy_from_slice(&0.0f32.to_le_bytes());
    payload[32..36].copy_from_slice(&0.4f32.to_le_bytes());
    payload[36] = 1;
    payload[37] = 1;
    payload[38] = 0;
    let mut frame = [0u8; 80];
    let n = encode_mavlink_v2(
        255,
        190,
        1,
        MSG_ID_SET_ATTITUDE_TARGET,
        CRC_EXTRA_SET_ATTITUDE_TARGET,
        &payload,
        &mut frame,
    )
    .unwrap();
    sitl.handle_inbound_frame(&frame[..n]);
    assert_eq!(sitl.mode(), FlightMode::GuidedNoGps);
    sitl.step_once().unwrap();
    assert!((sitl.last_target.collective_thrust - 0.4).abs() < 0.05);

    let mut local = [0u8; 53];
    local[0..4].copy_from_slice(&20u32.to_le_bytes());
    local[4..8].copy_from_slice(&5.0f32.to_le_bytes());
    local[8..12].copy_from_slice(&(-2.0f32).to_le_bytes());
    local[12..16].copy_from_slice(&(-3.0f32).to_le_bytes());
    local[50] = 1;
    local[51] = 1;
    local[52] = 1;
    let n2 = encode_mavlink_v2(
        255,
        190,
        2,
        MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
        CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED,
        &local,
        &mut frame,
    )
    .unwrap();
    sitl.handle_inbound_frame(&frame[..n2]);
    assert_eq!(sitl.mode(), FlightMode::Guided);
    let target = sitl.mode_mgr.guided_pose_se3().translation().raw;
    assert!((target[0] - 5.0).abs() < 1e-5);
    assert!((target[1] + 2.0).abs() < 1e-5);
    assert!((target[2] + 3.0).abs() < 1e-5);
}
