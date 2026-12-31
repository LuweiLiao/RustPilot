//! `mavlink_ext` 编解码与 CRC_EXTRA 测试。

use super::{
    decode_command_long, decode_file_transfer_protocol, decode_mavlink_v2_frame,
    encode_command_ack, encode_command_long, encode_file_transfer_protocol, encode_scaled_imu,
    encode_scaled_pressure, encode_servo_output_raw, encode_statustext, encode_sys_status,
    FileTransferProtocol, InboundMavFrame, ParsedCommandLong, RebootAction, ScaledImu, SysStatus,
    CRC_EXTRA_COMMAND_ACK, CRC_EXTRA_COMMAND_LONG, CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
    CRC_EXTRA_SCALED_IMU, CRC_EXTRA_SCALED_PRESSURE, CRC_EXTRA_SERVO_OUTPUT_RAW,
    CRC_EXTRA_STATUSTEXT, CRC_EXTRA_SYS_STATUS, MAV_CMD_COMPONENT_ARM_DISARM,
    MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_ACCEPTED,
    MAV_RESULT_DENIED, MAV_SEVERITY_INFO, MAV_SYS_STATUS_SENSOR_3D_ACCEL,
    MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MSG_ID_COMMAND_ACK,
    MSG_ID_COMMAND_LONG, MSG_ID_FILE_TRANSFER_PROTOCOL, MSG_ID_SCALED_IMU, MSG_ID_SCALED_PRESSURE,
    MSG_ID_SERVO_OUTPUT_RAW, MSG_ID_STATUSTEXT, MSG_ID_SYS_STATUS,
};
use crate::{mavlink_crc_bytes, MAVLINK_V2_STX};

fn assert_valid_frame(frame: &[u8], expected_msg_id: u32, expected_crc_extra: u8) {
    assert!(frame.len() >= 12);
    assert_eq!(frame[0], MAVLINK_V2_STX);
    let len = frame[1] as usize;
    assert_eq!(frame.len(), 12 + len);
    let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
    assert_eq!(msg_id, expected_msg_id);
    let expected_crc = mavlink_crc_bytes(&frame[1..10 + len], expected_crc_extra);
    let actual_crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
    assert_eq!(actual_crc, expected_crc);
}

#[test]
fn sys_status_crc_and_wire_offsets() {
    let st = SysStatus {
        sensors_present: MAV_SYS_STATUS_SENSOR_3D_GYRO
            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
            | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE,
        sensors_enabled: MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,
        sensors_health: MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,
        load_dpercent: 320,
        voltage_battery_mv: 24_200,
        current_battery_ca: 150,
        battery_remaining_pct: 88,
        drop_rate_comm: 0,
        errors_comm: 0,
        errors_count: [0; 4],
    };
    let mut buf = [0u8; 64];
    let n = encode_sys_status(1, 1, 5, &st, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_SYS_STATUS, CRC_EXTRA_SYS_STATUS);
    assert_eq!(buf[1], 31); // battery_remaining = 88 != 0 -> full 31 bytes
    assert_eq!(u16::from_le_bytes([buf[22], buf[23]]), 320);
    assert_eq!(u16::from_le_bytes([buf[24], buf[25]]), 24_200);
    assert_eq!(i16::from_le_bytes([buf[26], buf[27]]), 150);
    assert_eq!(buf[40] as i8, 88);
}

#[test]
fn scaled_imu_crc_and_v2_temperature_extension() {
    let imu = ScaledImu {
        time_boot_ms: 12_345,
        acc_mg: [12, -34, -1000],
        gyro_mrad_s: [5, -6, 7],
        mag_mgauss: [220, -40, 410],
        temperature_cdegc: 3450,
    };
    let mut buf = [0u8; 64];
    let n = encode_scaled_imu(1, 1, 1, &imu, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_SCALED_IMU, CRC_EXTRA_SCALED_IMU);
    assert_eq!(buf[1], 24);
    assert_eq!(i16::from_le_bytes([buf[32], buf[33]]), 3450);

    // 温度为 0 时 MAVLink v2 尾零截断回 22 字节基础载荷
    let imu_no_temp = ScaledImu {
        temperature_cdegc: 0,
        ..imu
    };
    let n2 = encode_scaled_imu(1, 1, 2, &imu_no_temp, &mut buf).unwrap();
    assert_valid_frame(&buf[..n2], MSG_ID_SCALED_IMU, CRC_EXTRA_SCALED_IMU);
    assert_eq!(buf[1], 22);
}

#[test]
fn scaled_pressure_servo_output_and_statustext_crc() {
    let mut buf = [0u8; 96];

    let n = encode_scaled_pressure(1, 1, 10, 5000, 1013.25, 0.0, 2650, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_SCALED_PRESSURE, CRC_EXTRA_SCALED_PRESSURE);
    assert_eq!(buf[1], 14);
    assert!((f32::from_le_bytes(buf[14..18].try_into().unwrap()) - 1013.25).abs() < 1e-4);
    assert_eq!(i16::from_le_bytes([buf[22], buf[23]]), 2650);

    let pwm = [1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800];
    let n = encode_servo_output_raw(1, 1, 11, 999_000, 0, &pwm, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_SERVO_OUTPUT_RAW,
        CRC_EXTRA_SERVO_OUTPUT_RAW,
    );
    // port == 0 被 MAVLink v2 截断 -> 20 字节
    assert_eq!(buf[1], 20);
    assert_eq!(u16::from_le_bytes([buf[14], buf[15]]), 1100);
    assert_eq!(u16::from_le_bytes([buf[28], buf[29]]), 1800);

    let n = encode_statustext(1, 1, 12, MAV_SEVERITY_INFO, "RustPilot: Ready", &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_STATUSTEXT, CRC_EXTRA_STATUSTEXT);
    assert_eq!(buf[10], MAV_SEVERITY_INFO);
    assert_eq!(&buf[11..27], b"RustPilot: Ready");
    assert_eq!(buf[1], 17); // 1 severity + 16 chars (尾零全部截断)
}

#[test]
fn command_long_decode_and_command_ack_encode() {
    let mut buf = [0u8; 64];

    // 1. ARM (400, param1=1.0, param2=21196.0 force)
    let n = encode_command_long(
        255,
        190,
        1,
        1,
        1,
        MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        [1.0, 21_196.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut buf,
    )
    .unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_COMMAND_LONG, CRC_EXTRA_COMMAND_LONG);
    let cmd = decode_command_long(&buf[..n]).unwrap();
    assert_eq!(cmd.src_sys_id, 255);
    assert_eq!(cmd.src_comp_id, 190);
    assert_eq!(
        cmd.parse(),
        ParsedCommandLong::ArmDisarm {
            arm: true,
            force: true
        }
    );

    // 2. REBOOT (246, param1=1.0) & BOOTLOADER (246, param1=3.0)
    for (p1, expected) in [
        (1.0, RebootAction::RebootAutopilot),
        (3.0, RebootAction::RebootToBootloader),
    ] {
        let n = encode_command_long(
            255,
            0,
            2,
            1,
            1,
            MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            0,
            [p1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        )
        .unwrap();
        let decoded = match decode_mavlink_v2_frame(&buf[..n]).unwrap() {
            InboundMavFrame::CommandLong(c) => c,
            _ => panic!("expected CommandLong"),
        };
        assert_eq!(
            decoded.parse(),
            ParsedCommandLong::PreflightRebootShutdown {
                autopilot: expected,
                companion_param2: 0,
            }
        );
    }

    // 3. REQUEST_MESSAGE (512, param1=148 AUTOPILOT_VERSION)
    let n = encode_command_long(
        255,
        0,
        3,
        1,
        1,
        MAV_CMD_REQUEST_MESSAGE,
        0,
        [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut buf,
    )
    .unwrap();
    let cmd = decode_command_long(&buf[..n]).unwrap();
    assert_eq!(
        cmd.parse(),
        ParsedCommandLong::RequestMessage {
            message_id: 148,
            params: [0.0; 5],
            response_target: 0,
        }
    );

    // 4. COMMAND_ACK
    let n = encode_command_ack(
        1,
        1,
        4,
        MAV_CMD_COMPONENT_ARM_DISARM,
        MAV_RESULT_ACCEPTED,
        &mut buf,
    )
    .unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_COMMAND_ACK, CRC_EXTRA_COMMAND_ACK);
    assert_eq!(u16::from_le_bytes([buf[10], buf[11]]), 400);
    // result == 0 被 MAVLink v2 截断为 2 字节，若非零（如 DENIED=2）则保留 3 字节
    let n2 = encode_command_ack(
        1,
        1,
        5,
        MAV_CMD_COMPONENT_ARM_DISARM,
        MAV_RESULT_DENIED,
        &mut buf,
    )
    .unwrap();
    assert_valid_frame(&buf[..n2], MSG_ID_COMMAND_ACK, CRC_EXTRA_COMMAND_ACK);
    assert_eq!(buf[1], 3);
    assert_eq!(buf[12], MAV_RESULT_DENIED);
}

#[test]
fn file_transfer_protocol_roundtrip_handles_zero_trimming() {
    let mut ftp = FileTransferProtocol {
        target_network: 0,
        target_system: 1,
        target_component: 1,
        payload: [0u8; 251],
    };
    // seq=7, session=0, opcode=ListDirectory(3), size=1, data="/"
    ftp.payload[0..2].copy_from_slice(&7u16.to_le_bytes());
    ftp.payload[3] = 3;
    ftp.payload[4] = 1;
    ftp.payload[12] = b'/';

    let mut frame = [0u8; 280];
    let n = encode_file_transfer_protocol(255, 190, 9, &ftp, &mut frame).unwrap();
    assert_valid_frame(
        &frame[..n],
        MSG_ID_FILE_TRANSFER_PROTOCOL,
        CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
    );
    // 尾零截断使实际帧远小于 266 字节
    assert!(n < 40);

    let (src_sys, src_comp, decoded) = decode_file_transfer_protocol(&frame[..n]).unwrap();
    assert_eq!(src_sys, 255);
    assert_eq!(src_comp, 190);
    assert_eq!(decoded, ftp);
}

#[test]
fn crc_extra_constants_match_official_mavlink_xml_spec() {
    use crate::mavlink_crc_accumulate;

    fn compute_crc_extra(name: &str, fields: &[(&str, &str, u8)]) -> u8 {
        let mut crc = 0xFFFFu16;
        for &b in name.as_bytes() {
            crc = mavlink_crc_accumulate(b, crc);
        }
        crc = mavlink_crc_accumulate(b' ', crc);
        for &(ftype, fname, arr_len) in fields {
            for &b in ftype.as_bytes() {
                crc = mavlink_crc_accumulate(b, crc);
            }
            crc = mavlink_crc_accumulate(b' ', crc);
            for &b in fname.as_bytes() {
                crc = mavlink_crc_accumulate(b, crc);
            }
            crc = mavlink_crc_accumulate(b' ', crc);
            if arr_len > 0 {
                crc = mavlink_crc_accumulate(arr_len, crc);
            }
        }
        ((crc & 0xFF) ^ (crc >> 8)) as u8
    }

    assert_eq!(
        CRC_EXTRA_SYS_STATUS,
        compute_crc_extra(
            "SYS_STATUS",
            &[
                ("uint32_t", "onboard_control_sensors_present", 0),
                ("uint32_t", "onboard_control_sensors_enabled", 0),
                ("uint32_t", "onboard_control_sensors_health", 0),
                ("uint16_t", "load", 0),
                ("uint16_t", "voltage_battery", 0),
                ("int16_t", "current_battery", 0),
                ("uint16_t", "drop_rate_comm", 0),
                ("uint16_t", "errors_comm", 0),
                ("uint16_t", "errors_count1", 0),
                ("uint16_t", "errors_count2", 0),
                ("uint16_t", "errors_count3", 0),
                ("uint16_t", "errors_count4", 0),
                ("int8_t", "battery_remaining", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_SCALED_IMU,
        compute_crc_extra(
            "SCALED_IMU",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("int16_t", "xacc", 0),
                ("int16_t", "yacc", 0),
                ("int16_t", "zacc", 0),
                ("int16_t", "xgyro", 0),
                ("int16_t", "ygyro", 0),
                ("int16_t", "zgyro", 0),
                ("int16_t", "xmag", 0),
                ("int16_t", "ymag", 0),
                ("int16_t", "zmag", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_SCALED_PRESSURE,
        compute_crc_extra(
            "SCALED_PRESSURE",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("float", "press_abs", 0),
                ("float", "press_diff", 0),
                ("int16_t", "temperature", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_SERVO_OUTPUT_RAW,
        compute_crc_extra(
            "SERVO_OUTPUT_RAW",
            &[
                ("uint32_t", "time_usec", 0),
                ("uint16_t", "servo1_raw", 0),
                ("uint16_t", "servo2_raw", 0),
                ("uint16_t", "servo3_raw", 0),
                ("uint16_t", "servo4_raw", 0),
                ("uint16_t", "servo5_raw", 0),
                ("uint16_t", "servo6_raw", 0),
                ("uint16_t", "servo7_raw", 0),
                ("uint16_t", "servo8_raw", 0),
                ("uint8_t", "port", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_COMMAND_LONG,
        compute_crc_extra(
            "COMMAND_LONG",
            &[
                ("float", "param1", 0),
                ("float", "param2", 0),
                ("float", "param3", 0),
                ("float", "param4", 0),
                ("float", "param5", 0),
                ("float", "param6", 0),
                ("float", "param7", 0),
                ("uint16_t", "command", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
                ("uint8_t", "confirmation", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_COMMAND_ACK,
        compute_crc_extra(
            "COMMAND_ACK",
            &[("uint16_t", "command", 0), ("uint8_t", "result", 0)]
        )
    );
    assert_eq!(
        CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
        compute_crc_extra(
            "FILE_TRANSFER_PROTOCOL",
            &[
                ("uint8_t", "target_network", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
                ("uint8_t", "payload", 251),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_STATUSTEXT,
        compute_crc_extra(
            "STATUSTEXT",
            &[("uint8_t", "severity", 0), ("char", "text", 50)]
        )
    );
}
