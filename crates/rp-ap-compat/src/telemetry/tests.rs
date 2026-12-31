//! 遥测发射器的帧校验与内容测试。

extern crate std;

use super::{
    emit_ardupilot_banner, emit_attitude_target, emit_home_position, emit_param_by_combined_index,
    emit_periodic_telemetry, frame_class_banner, heartbeat_sys_state, TelemetryBoardInfo,
    TelemetryLinkKind, TelemetrySnapshotInput,
};
use crate::mavlink_ardupilot::{
    CRC_EXTRA_AHRS, CRC_EXTRA_AHRS2, CRC_EXTRA_ATTITUDE_TARGET, CRC_EXTRA_BATTERY_STATUS,
    CRC_EXTRA_GPS_GLOBAL_ORIGIN, CRC_EXTRA_HOME_POSITION, CRC_EXTRA_HWSTATUS,
    CRC_EXTRA_LOCAL_POSITION_NED, CRC_EXTRA_MEMINFO, CRC_EXTRA_NAV_CONTROLLER_OUTPUT,
    CRC_EXTRA_PROTOCOL_VERSION, CRC_EXTRA_RAW_IMU, CRC_EXTRA_SCALED_IMU2, CRC_EXTRA_SCALED_IMU3,
    CRC_EXTRA_SCALED_PRESSURE2, CRC_EXTRA_SENSOR_OFFSETS, CRC_EXTRA_SYSTEM_TIME,
    CRC_EXTRA_VIBRATION,
};
use crate::mavlink_ext::{
    CRC_EXTRA_SCALED_IMU, CRC_EXTRA_SCALED_PRESSURE, CRC_EXTRA_SERVO_OUTPUT_RAW,
    CRC_EXTRA_STATUSTEXT, CRC_EXTRA_SYS_STATUS, MAV_SYS_STATUS_PREARM_CHECK,
};
use crate::mavlink_gcs::{
    CRC_EXTRA_EKF_STATUS_REPORT, CRC_EXTRA_GLOBAL_POSITION_INT, CRC_EXTRA_GPS_RAW_INT,
    CRC_EXTRA_POWER_STATUS, CRC_EXTRA_RC_CHANNELS, CRC_EXTRA_VFR_HUD,
};
use crate::{
    mavlink_crc_bytes, CRC_EXTRA_ATTITUDE, CRC_EXTRA_HEARTBEAT, MAVLINK_V2_STX, MAV_STATE_STANDBY,
};
use rp_params::{CoreParams, ExtendedParams};
use std::vec::Vec;

fn board() -> TelemetryBoardInfo {
    TelemetryBoardInfo {
        fw_banner: "ArduCopter V4.6.0-RustPilot (v1.0.0)",
        platform_banner: "ChibiOS-compat: RustPilot STM32H743 RevV 480MHz",
        board_name: "CUAV-X7Plus",
        uid_words: (0x1234_5678, 0x9abc_def0, 0x0102_0304),
        icm42688_ok: true,
        icm20689_1_ok: true,
        icm20689_2_ok: false,
        baro1_ok: true,
        baro2_ok: true,
        rm3100_spi1_ok: true,
        rm3100_spi2_ok: false,
        i2c_mag_kind: 0,
        fram_ok: true,
        sd_card_ok: true,
        renode_sim: false,
    }
}

fn crc_extra(msg_id: u32) -> u8 {
    match msg_id {
        0 => CRC_EXTRA_HEARTBEAT,
        1 => CRC_EXTRA_SYS_STATUS,
        2 => CRC_EXTRA_SYSTEM_TIME,
        24 => CRC_EXTRA_GPS_RAW_INT,
        26 => CRC_EXTRA_SCALED_IMU,
        27 => CRC_EXTRA_RAW_IMU,
        29 => CRC_EXTRA_SCALED_PRESSURE,
        30 => CRC_EXTRA_ATTITUDE,
        32 => CRC_EXTRA_LOCAL_POSITION_NED,
        33 => CRC_EXTRA_GLOBAL_POSITION_INT,
        36 => CRC_EXTRA_SERVO_OUTPUT_RAW,
        62 => CRC_EXTRA_NAV_CONTROLLER_OUTPUT,
        65 => CRC_EXTRA_RC_CHANNELS,
        74 => CRC_EXTRA_VFR_HUD,
        116 => CRC_EXTRA_SCALED_IMU2,
        129 => CRC_EXTRA_SCALED_IMU3,
        137 => CRC_EXTRA_SCALED_PRESSURE2,
        147 => CRC_EXTRA_BATTERY_STATUS,
        150 => CRC_EXTRA_SENSOR_OFFSETS,
        152 => CRC_EXTRA_MEMINFO,
        163 => CRC_EXTRA_AHRS,
        165 => CRC_EXTRA_HWSTATUS,
        178 => CRC_EXTRA_AHRS2,
        193 => CRC_EXTRA_EKF_STATUS_REPORT,
        241 => CRC_EXTRA_VIBRATION,
        242 => CRC_EXTRA_HOME_POSITION,
        253 => CRC_EXTRA_STATUSTEXT,
        83 => CRC_EXTRA_ATTITUDE_TARGET,
        49 => CRC_EXTRA_GPS_GLOBAL_ORIGIN,
        300 => CRC_EXTRA_PROTOCOL_VERSION,
        125 => CRC_EXTRA_POWER_STATUS,
        _ => panic!("unexpected message id {msg_id}"),
    }
}

fn assert_valid_frames(frames: &[Vec<u8>]) {
    assert!(!frames.is_empty());
    for frame in frames {
        assert_eq!(frame[0], MAVLINK_V2_STX);
        let len = frame[1] as usize;
        assert_eq!(frame.len(), 12 + len);
        let id = frame[7] as u32 | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
        let crc = mavlink_crc_bytes(&frame[1..10 + len], crc_extra(id));
        assert_eq!(u16::from_le_bytes([frame[10 + len], frame[11 + len]]), crc);
    }
}

#[test]
fn helper_values_are_stable() {
    assert_eq!(frame_class_banner(1), "QUAD/X");
    assert_eq!(heartbeat_sys_state(false, true, false), MAV_STATE_STANDBY);
}

#[test]
fn banner_frames_have_valid_v2_crc() {
    let mut frames = Vec::new();
    let mut seq = 0;
    emit_ardupilot_banner(&board(), &CoreParams::default(), 1, &mut seq, |f| {
        frames.push(f.to_vec())
    });
    assert_eq!(frames.len(), 8);
    assert_valid_frames(&frames);
}

#[test]
fn periodic_frames_have_valid_crc_on_both_links() {
    for kind in [TelemetryLinkKind::PrimaryUsb, TelemetryLinkKind::TelemRadio] {
        let mut frames = Vec::new();
        let mut seq = 0;
        let snap = TelemetrySnapshotInput {
            home_valid: true,
            gps_has_origin: true,
            imu2_ok: true,
            imu3_ok: true,
            ..Default::default()
        };
        for tick in 0..=20 {
            emit_periodic_telemetry(
                kind,
                tick,
                tick * 50,
                1,
                &mut seq,
                &snap,
                &CoreParams::default(),
                &board(),
                |f| frames.push(f.to_vec()),
            );
        }
        assert_valid_frames(&frames);
    }
}

#[test]
fn sys_status_prearm_bit_tracks_prearm_mask() {
    let mut seq = 0;
    let mut frame = Vec::new();
    let snap = TelemetrySnapshotInput {
        prearm_mask: 1,
        ..Default::default()
    };
    emit_periodic_telemetry(
        TelemetryLinkKind::PrimaryUsb,
        0,
        0,
        1,
        &mut seq,
        &snap,
        &CoreParams::default(),
        &board(),
        |f| {
            if f[7] == 1 {
                frame = f.to_vec();
            }
        },
    );
    assert_eq!(
        u32::from_le_bytes(frame[18..22].try_into().unwrap()) & MAV_SYS_STATUS_PREARM_CHECK,
        0
    );
    let mut seq = 0;
    let mut frame = Vec::new();
    emit_periodic_telemetry(
        TelemetryLinkKind::PrimaryUsb,
        0,
        0,
        1,
        &mut seq,
        &TelemetrySnapshotInput::default(),
        &CoreParams::default(),
        &board(),
        |f| {
            if f[7] == 1 {
                frame = f.to_vec();
            }
        },
    );
    assert_ne!(
        u32::from_le_bytes(frame[18..22].try_into().unwrap()) & MAV_SYS_STATUS_PREARM_CHECK,
        0
    );
}

#[test]
fn combined_parameter_indices_cover_core_and_extended() {
    let core = CoreParams::default();
    let ext = ExtendedParams::new();
    let mut seq = 0;
    assert!(emit_param_by_combined_index(
        1,
        &mut seq,
        &core,
        &ext,
        0,
        |_| {}
    ));
    assert!(emit_param_by_combined_index(
        1,
        &mut seq,
        &core,
        &ext,
        CoreParams::param_count(),
        |_| {}
    ));
    assert!(!emit_param_by_combined_index(
        1,
        &mut seq,
        &core,
        &ext,
        CoreParams::param_count() + ext.count(),
        |_| {}
    ));
}

#[test]
fn home_position_and_attitude_target_are_framed() {
    let snap = TelemetrySnapshotInput {
        home_valid: true,
        ..Default::default()
    };
    let mut seq = 0;
    let mut home = Vec::new();
    emit_home_position(1, &mut seq, &snap, |f| home.push(f.to_vec()));
    assert_eq!(home.len(), 2);
    assert_valid_frames(&home);
    let mut target = Vec::new();
    emit_attitude_target(1, &mut seq, 10, &snap, |f| target.push(f.to_vec()));
    assert_eq!(target.len(), 1);
    assert_valid_frames(&target);
}
