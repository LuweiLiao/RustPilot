//! `mavlink_ardupilot` 扩展消息编解码测试。

mod crc_extra;

use super::{
    decode_request_data_stream, encode_battery_status, encode_hwstatus, encode_meminfo,
    encode_protocol_version, encode_raw_imu, encode_system_time, encode_vibration,
    unpack_mavlink_v1_or_v2, MavBatteryStatus, RawImu, VibrationReport, CRC_EXTRA_BATTERY_STATUS,
    CRC_EXTRA_HWSTATUS, CRC_EXTRA_MEMINFO, CRC_EXTRA_PROTOCOL_VERSION, CRC_EXTRA_RAW_IMU,
    CRC_EXTRA_REQUEST_DATA_STREAM, CRC_EXTRA_SYSTEM_TIME, CRC_EXTRA_VIBRATION, MAVLINK_V1_STX,
    MSG_ID_REQUEST_DATA_STREAM,
};
use crate::mavlink_crc_bytes;

#[test]
fn encodes_all_extended_ardupilot_messages_and_decodes_v1_and_v2_inbound() {
    let mut buf = [0u8; 128];
    let n = encode_system_time(1, 1, 1, 0, 1234, &mut buf).unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_SYSTEM_TIME).is_some());

    let n = encode_raw_imu(
        1,
        1,
        2,
        &RawImu {
            time_usec: 1000,
            acc_mg: [1, -2, -1000],
            gyro_mrad_s: [0, 0, 0],
            mag_mgauss: [100, -500, 200],
            id: 0,
            temperature_cdegc: 3500,
        },
        &mut buf,
    )
    .unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_RAW_IMU).is_some());

    let n = encode_vibration(
        1,
        1,
        3,
        &VibrationReport {
            time_usec: 2000,
            vibration_mps2: [0.1, 0.2, 0.3],
            clipping: [0, 0, 0],
        },
        &mut buf,
    )
    .unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_VIBRATION).is_some());

    let n = encode_battery_status(1, 1, 4, &MavBatteryStatus::default(), &mut buf).unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_BATTERY_STATUS).is_some());

    let n = encode_meminfo(1, 1, 5, 0, 65535, 410_000, &mut buf).unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_MEMINFO).is_some());

    let n = encode_hwstatus(1, 1, 6, 4580, 0, &mut buf).unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_HWSTATUS).is_some());

    let n = encode_protocol_version(1, 1, 7, &mut buf).unwrap();
    assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_PROTOCOL_VERSION).is_some());

    // 构造一帧 MAVLink v1 (0xFE) REQUEST_DATA_STREAM 并验证解包
    let mut v1 = [0u8; 8 + 6];
    v1[0] = MAVLINK_V1_STX;
    v1[1] = 6;
    v1[2] = 7;
    v1[3] = 255;
    v1[4] = 190;
    v1[5] = MSG_ID_REQUEST_DATA_STREAM as u8;
    v1[6..8].copy_from_slice(&10u16.to_le_bytes());
    v1[8] = 1;
    v1[9] = 1;
    v1[10] = 0; // ALL
    v1[11] = 1; // start
    let crc = mavlink_crc_bytes(&v1[1..12], CRC_EXTRA_REQUEST_DATA_STREAM);
    v1[12..14].copy_from_slice(&crc.to_le_bytes());
    let rds = decode_request_data_stream(&v1).expect("v1 REQUEST_DATA_STREAM");
    assert_eq!(rds.req_message_rate, 10);
    assert_eq!(rds.start_stop, 1);
}
