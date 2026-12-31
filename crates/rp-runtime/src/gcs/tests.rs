//! Router integration tests against the in-memory `MockGcsHost`.

extern crate std;
use super::mock_host::MockGcsHost;
use super::*;
use crate::state::TonePattern;
use rp_ap_compat::mavlink_ardupilot::{
    MSG_ID_ATTITUDE_TARGET, MSG_ID_HOME_POSITION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::{
    mavlink_common::CommonInbound, mavlink_ext::*, mavlink_services::ServiceInbound,
};
use rp_flight_core::MissionItem;
use rp_vehicles::FlightMode;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};

struct NoopWake;
impl Wake for NoopWake {
    fn wake(self: Arc<Self>) {}
}
fn block_on<F: core::future::Future>(f: F) -> F::Output {
    let waker = Waker::from(Arc::new(NoopWake));
    let mut cx = Context::from_waker(&waker);
    let mut f = std::pin::pin!(f);
    loop {
        if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
    }
}
fn command(command: u16, target: u8, p0: f32) -> GcsInboundFrame {
    GcsInboundFrame::CommandLong(CommandLong {
        src_sys_id: 42,
        src_comp_id: 7,
        target_system: target,
        target_component: 1,
        command,
        confirmation: 0,
        params: [p0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    })
}
fn run(h: &mut MockGcsHost, f: GcsInboundFrame) {
    let mut seq = 0;
    block_on(handle_gcs_frame(h, f, &[], &mut seq, MavLinkSink::Usb));
}
#[test]
fn armed_reboot_is_denied_and_disarmed_reboot_succeeds() {
    let mut h = MockGcsHost::new();
    h.snapshot.armed = true;
    run(&mut h, command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1, 1.0));
    assert_eq!(h.reboot, None);
    assert!(h
        .texts
        .iter()
        .any(|x| x.1 == "Reboot denied: vehicle armed"));
    h.snapshot.armed = false;
    run(&mut h, command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1, 1.0));
    assert_eq!(h.reboot, Some(1));
}
#[test]
fn command_long_ignores_wrong_target_system() {
    let mut h = MockGcsHost::new();
    run(&mut h, command(MAV_CMD_COMPONENT_ARM_DISARM, 2, 1.0));
    assert!(h.replies.is_empty());
    assert_eq!(h.arm, None);
}
#[test]
fn non_mission_count_returns_unsupported_without_clearing_mission() {
    let mut h = MockGcsHost::new();
    assert!(h.mission.store.set_item(MissionItem::default()));
    run(
        &mut h,
        GcsInboundFrame::MissionCount(MissionCount {
            src_sys_id: 42,
            src_comp_id: 7,
            count: 2,
            target_system: 1,
            target_component: 1,
            mission_type: 1,
        }),
    );
    assert_eq!(h.mission.store.len(), 1);
    assert!(h.syncs.is_empty());
    assert!(!h.replies.is_empty());
}
#[test]
fn set_position_target_global_int_sets_guided_target_not_home() {
    let mut h = MockGcsHost::new();
    h.snapshot.home_valid = true;
    h.snapshot.home_lat_e7 = 100000000;
    h.snapshot.home_lon_e7 = 200000000;
    handle_common_offboard_frame(
        &mut h,
        CommonInbound::SetPositionTargetGlobalInt(
            rp_ap_compat::mavlink_common::SetPositionTargetGlobalInt {
                src_sys_id: 42,
                src_comp_id: 7,
                time_boot_ms: 0,
                target_system: 1,
                target_component: 1,
                coordinate_frame: 6,
                type_mask: 0,
                latitude_e7: 100001000,
                longitude_e7: 200001000,
                altitude_m: 5.0,
                velocity_ned: [0.0; 3],
                acceleration_ned: [0.0; 3],
                yaw_rad: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        ),
    );
    assert!(h.guided.is_some());
    assert_eq!(h.home, None);
}
#[test]
fn mission_upload_zero_count_out_of_sequence_and_clear_all() {
    let mut h = MockGcsHost::new();
    run(
        &mut h,
        GcsInboundFrame::MissionCount(MissionCount {
            src_sys_id: 42,
            src_comp_id: 7,
            count: 0,
            target_system: 1,
            target_component: 1,
            mission_type: 0,
        }),
    );
    run(
        &mut h,
        GcsInboundFrame::MissionItemInt(MissionItemInt {
            src_sys_id: 42,
            src_comp_id: 7,
            seq: 1,
            mission_type: 0,
            ..MissionItemInt::default()
        }),
    );
    run(
        &mut h,
        GcsInboundFrame::MissionClearAll(MissionClearAll {
            src_sys_id: 42,
            src_comp_id: 7,
            target_system: 1,
            target_component: 1,
            mission_type: 0,
        }),
    );
    assert!(!h.replies.is_empty());
}
#[test]
fn set_mode_and_do_set_mode_decode_ardupilot_custom_modes() {
    let mut h = MockGcsHost::new();
    let c = rp_vehicles::to_ardupilot_custom_mode(h.snapshot.vehicle_class, FlightMode::Stabilize);
    run(
        &mut h,
        GcsInboundFrame::SetMode(SetMode {
            src_sys_id: 42,
            src_comp_id: 7,
            custom_mode: c,
            target_system: 1,
            base_mode: 0,
        }),
    );
    assert_eq!(h.mode, Some(FlightMode::Stabilize));
    run(&mut h, command(MAV_CMD_DO_SET_MODE, 1, c as f32));
    assert_eq!(h.mode, Some(FlightMode::Stabilize));
}
#[test]
fn arm_disarm_denied_when_safety_engaged_and_accepted_when_ready() {
    let mut h = MockGcsHost::new();
    h.snapshot.prearm_mask = 0;
    h.control.rc.failsafe = false;
    h.safety = true;
    run(&mut h, command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 1.0));
    assert_eq!(h.arm, None);
    assert!(h.tones.contains(&TonePattern::CalFail));
    h.safety = false;
    run(&mut h, command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 1.0));
    assert_eq!(h.arm, Some(true));
}
#[test]
fn request_message_and_service_frames_emit_valid_v2_and_canonical_targets() {
    let mut h = MockGcsHost::new();
    for id in [
        MSG_ID_AUTOPILOT_VERSION_U32,
        MSG_ID_HOME_POSITION,
        MSG_ID_SENSOR_OFFSETS,
        MSG_ID_ATTITUDE_TARGET,
    ] {
        run(&mut h, command(512, 1, id as f32));
        assert!(h.replies.last().is_some_and(|x| x[0] == 0xfd));
    }
    handle_service_frame(
        &mut h,
        ServiceInbound::LandingTarget(rp_ap_compat::mavlink_services::LandingTargetMsg {
            src_sys_id: 42,
            src_comp_id: 7,
            time_usec: 3,
            angle_x_rad: 0.0,
            angle_y_rad: 0.0,
            distance_m: 2.0,
            size_x_rad: 0.1,
            size_y_rad: 0.1,
            target_num: 0,
            frame: 0,
            x: 1.0,
            y: 2.0,
            z: 2.0,
            target_type: 0,
            position_valid: 1,
        }),
    );
    assert!(h.landing.is_some());
    handle_service_frame(
        &mut h,
        ServiceInbound::AdsbVehicle(rp_ap_compat::mavlink_services::AdsbVehicleMsg {
            src_sys_id: 42,
            src_comp_id: 7,
            icao: 9,
            latitude_e7: 1,
            longitude_e7: 2,
            altitude_m: 3.0,
            heading_rad: 0.0,
            horizontal_speed_mps: 0.0,
            vertical_speed_mps: 0.0,
            flags: 0,
            squawk: 0,
            altitude_type: 0,
            emitter_type: 0,
            tslc_s: 0,
        }),
    );
    assert_eq!(h.adsb.map(|x| x.icao), Some(9));
}
#[test]
fn do_change_speed_converts_mps_to_wpnav_cm_s() {
    let mut h = MockGcsHost::new();
    let frame = GcsInboundFrame::CommandLong(CommandLong {
        src_sys_id: 42,
        src_comp_id: 7,
        target_system: 1,
        target_component: 1,
        command: MAV_CMD_DO_CHANGE_SPEED,
        confirmation: 0,
        params: [1.0, 8.5, 0.0, 0.0, 0.0, 0.0, 0.0],
    });
    run(&mut h, frame);
    assert!((h.core.wpnav_speed_mps - 8.5).abs() < 1e-4);
}
#[test]
fn command_int_ignores_wrong_target_system() {
    let mut h = MockGcsHost::new();
    let mut cmd = rp_ap_compat::mavlink_common::CommandInt {
        src_sys_id: 42,
        src_comp_id: 7,
        target_system: 2,
        target_component: 1,
        frame: 0,
        command: 20,
        current: 0,
        autocontinue: 0,
        params: [0.0; 4],
        x: 0,
        y: 0,
        z: 0.0,
    };
    handle_common_offboard_frame(&mut h, CommonInbound::CommandInt(cmd));
    assert_eq!(h.mode, None);
    cmd.target_system = 1;
    handle_common_offboard_frame(&mut h, CommonInbound::CommandInt(cmd));
    assert_eq!(h.mode, Some(FlightMode::Rtl));
}
#[test]
fn mission_out_of_sequence_emits_only_invalid_sequence_ack() {
    let mut h = MockGcsHost::new();
    run(
        &mut h,
        GcsInboundFrame::MissionCount(MissionCount {
            src_sys_id: 42,
            src_comp_id: 7,
            count: 2,
            target_system: 1,
            target_component: 1,
            mission_type: 0,
        }),
    );
    h.replies.clear();
    run(
        &mut h,
        GcsInboundFrame::MissionItemInt(MissionItemInt {
            src_sys_id: 42,
            src_comp_id: 7,
            seq: 1,
            mission_type: 0,
            ..MissionItemInt::default()
        }),
    );
    assert_eq!(h.replies.len(), 1);
    let msg_id = (h.replies[0][7] as u32)
        | ((h.replies[0][8] as u32) << 8)
        | ((h.replies[0][9] as u32) << 16);
    assert_eq!(msg_id, 47); // MISSION_ACK only, no duplicate MISSION_REQUEST_INT
}
