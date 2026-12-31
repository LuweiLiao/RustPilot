//! v0.4 校准与电机测试命令解析测试。

use super::super::{
    decode_gcs_mavlink_v2, parse_v04_command, GcsInboundFrame, V04Command,
    ACCELCAL_VEHICLE_POS_NOSEDOWN, MAV_CMD_ACCELCAL_VEHICLE_POS, MAV_CMD_DO_ACCEPT_MAG_CAL,
    MAV_CMD_DO_CANCEL_MAG_CAL, MAV_CMD_DO_MOTOR_TEST, MAV_CMD_DO_START_MAG_CAL,
    MAV_CMD_PREFLIGHT_CALIBRATION, MOTOR_TEST_ORDER_SEQUENCE, MOTOR_TEST_THROTTLE_PERCENT,
};
use crate::mavlink_ext::{encode_command_long, CommandLong, MAV_CMD_COMPONENT_ARM_DISARM};

#[test]
fn parse_v04_command_handles_all_calibration_and_motor_test_cmds() {
    let mut buf = [0u8; 64];

    let decode_cmd = |command: u16, params: [f32; 7], buf: &mut [u8]| -> CommandLong {
        let n = encode_command_long(255, 190, 1, 1, 1, command, 0, params, buf).unwrap();
        match decode_gcs_mavlink_v2(&buf[..n]).unwrap() {
            GcsInboundFrame::CommandLong(c) => c,
            other => panic!("expected CommandLong, got {other:?}"),
        }
    };

    // 1. MAV_CMD_DO_MOTOR_TEST (209)
    let cmd = decode_cmd(
        MAV_CMD_DO_MOTOR_TEST,
        [
            2.0,
            MOTOR_TEST_THROTTLE_PERCENT as f32,
            15.0,
            3.5,
            4.0,
            MOTOR_TEST_ORDER_SEQUENCE as f32,
            0.0,
        ],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::MotorTest {
            motor_seq: 2,
            throttle_type: MOTOR_TEST_THROTTLE_PERCENT,
            throttle_val: 15.0,
            timeout_s: 3.5,
            motor_count: 4,
            test_order: MOTOR_TEST_ORDER_SEQUENCE,
        })
    );

    // 2. MAV_CMD_PREFLIGHT_CALIBRATION (241): gyro + baro + 6-point accel
    let cmd = decode_cmd(
        MAV_CMD_PREFLIGHT_CALIBRATION,
        [1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::PreflightCalibration {
            gyro: true,
            mag: false,
            baro: true,
            accel_6pt: true,
            accel_simple: false,
        })
    );

    // 2b. MAV_CMD_PREFLIGHT_CALIBRATION (241): simple accel (param5=4) & level (param5=2)
    for p5 in [2.0f32, 4.0f32] {
        let cmd = decode_cmd(
            MAV_CMD_PREFLIGHT_CALIBRATION,
            [0.0, 1.0, 0.0, 0.0, p5, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::PreflightCalibration {
                gyro: false,
                mag: true,
                baro: false,
                accel_6pt: false,
                accel_simple: true,
            })
        );
    }

    // 3. MAV_CMD_ACCELCAL_VEHICLE_POS (42429)
    let cmd = decode_cmd(
        MAV_CMD_ACCELCAL_VEHICLE_POS,
        [
            ACCELCAL_VEHICLE_POS_NOSEDOWN as f32,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::AccelCalVehiclePos {
            pos: ACCELCAL_VEHICLE_POS_NOSEDOWN
        })
    );

    // 4. MAV_CMD_DO_START_MAG_CAL (42424)
    let cmd = decode_cmd(
        MAV_CMD_DO_START_MAG_CAL,
        [0x03 as f32, 1.0, 0.0, 2.0, 0.0, 0.0, 0.0],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::StartMagCal {
            mag_mask: 0x03,
            retry_on_fail: true,
            autosave: false,
        })
    );

    // 5. MAV_CMD_DO_ACCEPT_MAG_CAL (42425)
    let cmd = decode_cmd(
        MAV_CMD_DO_ACCEPT_MAG_CAL,
        [0x01 as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::AcceptMagCal { mag_mask: 0x01 })
    );

    // 6. MAV_CMD_DO_CANCEL_MAG_CAL (42426)
    let cmd = decode_cmd(
        MAV_CMD_DO_CANCEL_MAG_CAL,
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::CancelMagCal { mag_mask: 0 })
    );

    // 7. 非 v0.4 命令（如 ARM_DISARM）返回 None
    let cmd = decode_cmd(
        MAV_CMD_COMPONENT_ARM_DISARM,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut buf,
    );
    assert_eq!(parse_v04_command(&cmd), None);

    // 8. NaN 参数安全防御（不 panic、合理清零）
    let cmd = decode_cmd(
        MAV_CMD_DO_MOTOR_TEST,
        [1.0, 0.0, f32::NAN, -5.0, f32::NAN, f32::NAN, f32::NAN],
        &mut buf,
    );
    assert_eq!(
        parse_v04_command(&cmd),
        Some(V04Command::MotorTest {
            motor_seq: 1,
            throttle_type: 0,
            throttle_val: 0.0,
            timeout_s: 0.0,
            motor_count: 0,
            test_order: 0,
        })
    );
}
