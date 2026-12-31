//! 按官方 XML 字段表复算 ArduPilot 扩展消息的 CRC_EXTRA。

use super::super::{
    CRC_EXTRA_AHRS, CRC_EXTRA_AHRS2, CRC_EXTRA_ATTITUDE_TARGET, CRC_EXTRA_BATTERY_STATUS,
    CRC_EXTRA_GPS_GLOBAL_ORIGIN, CRC_EXTRA_HOME_POSITION, CRC_EXTRA_HWSTATUS,
    CRC_EXTRA_LOCAL_POSITION_NED, CRC_EXTRA_LOG_DATA, CRC_EXTRA_LOG_ENTRY, CRC_EXTRA_LOG_ERASE,
    CRC_EXTRA_LOG_REQUEST_DATA, CRC_EXTRA_LOG_REQUEST_END, CRC_EXTRA_LOG_REQUEST_LIST,
    CRC_EXTRA_MEMINFO, CRC_EXTRA_NAV_CONTROLLER_OUTPUT, CRC_EXTRA_PROTOCOL_VERSION,
    CRC_EXTRA_RAW_IMU, CRC_EXTRA_RC_CHANNELS_OVERRIDE, CRC_EXTRA_REQUEST_DATA_STREAM,
    CRC_EXTRA_SCALED_IMU2, CRC_EXTRA_SCALED_IMU3, CRC_EXTRA_SCALED_PRESSURE2,
    CRC_EXTRA_SENSOR_OFFSETS, CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN, CRC_EXTRA_SYSTEM_TIME,
    CRC_EXTRA_TIMESYNC, CRC_EXTRA_VIBRATION,
};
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

#[test]
fn all_17_ardupilot_crc_extra_values_match_official_mavlink_xml() {
    assert_eq!(
        CRC_EXTRA_SYSTEM_TIME,
        compute_crc_extra(
            "SYSTEM_TIME",
            &[
                ("uint64_t", "time_unix_usec", 0),
                ("uint32_t", "time_boot_ms", 0)
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_RAW_IMU,
        compute_crc_extra(
            "RAW_IMU",
            &[
                ("uint64_t", "time_usec", 0),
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
        CRC_EXTRA_LOCAL_POSITION_NED,
        compute_crc_extra(
            "LOCAL_POSITION_NED",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("float", "x", 0),
                ("float", "y", 0),
                ("float", "z", 0),
                ("float", "vx", 0),
                ("float", "vy", 0),
                ("float", "vz", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_NAV_CONTROLLER_OUTPUT,
        compute_crc_extra(
            "NAV_CONTROLLER_OUTPUT",
            &[
                ("float", "nav_roll", 0),
                ("float", "nav_pitch", 0),
                ("float", "alt_error", 0),
                ("float", "aspd_error", 0),
                ("float", "xtrack_error", 0),
                ("int16_t", "nav_bearing", 0),
                ("int16_t", "target_bearing", 0),
                ("uint16_t", "wp_dist", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_REQUEST_DATA_STREAM,
        compute_crc_extra(
            "REQUEST_DATA_STREAM",
            &[
                ("uint16_t", "req_message_rate", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
                ("uint8_t", "req_stream_id", 0),
                ("uint8_t", "start_stop", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_RC_CHANNELS_OVERRIDE,
        compute_crc_extra(
            "RC_CHANNELS_OVERRIDE",
            &[
                ("uint16_t", "chan1_raw", 0),
                ("uint16_t", "chan2_raw", 0),
                ("uint16_t", "chan3_raw", 0),
                ("uint16_t", "chan4_raw", 0),
                ("uint16_t", "chan5_raw", 0),
                ("uint16_t", "chan6_raw", 0),
                ("uint16_t", "chan7_raw", 0),
                ("uint16_t", "chan8_raw", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    for (crc, name) in [
        (CRC_EXTRA_SCALED_IMU2, "SCALED_IMU2"),
        (CRC_EXTRA_SCALED_IMU3, "SCALED_IMU3"),
    ] {
        assert_eq!(
            crc,
            compute_crc_extra(
                name,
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
    }
    assert_eq!(
        CRC_EXTRA_SCALED_PRESSURE2,
        compute_crc_extra(
            "SCALED_PRESSURE2",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("float", "press_abs", 0),
                ("float", "press_diff", 0),
                ("int16_t", "temperature", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_BATTERY_STATUS,
        compute_crc_extra(
            "BATTERY_STATUS",
            &[
                ("int32_t", "current_consumed", 0),
                ("int32_t", "energy_consumed", 0),
                ("int16_t", "temperature", 0),
                ("uint16_t", "voltages", 10),
                ("int16_t", "current_battery", 0),
                ("uint8_t", "id", 0),
                ("uint8_t", "battery_function", 0),
                ("uint8_t", "type", 0),
                ("int8_t", "battery_remaining", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MEMINFO,
        compute_crc_extra(
            "MEMINFO",
            &[("uint16_t", "brkval", 0), ("uint16_t", "freemem", 0)]
        )
    );
    assert_eq!(
        CRC_EXTRA_AHRS,
        compute_crc_extra(
            "AHRS",
            &[
                ("float", "omegaIx", 0),
                ("float", "omegaIy", 0),
                ("float", "omegaIz", 0),
                ("float", "accel_weight", 0),
                ("float", "renorm_val", 0),
                ("float", "error_rp", 0),
                ("float", "error_yaw", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_HWSTATUS,
        compute_crc_extra(
            "HWSTATUS",
            &[("uint16_t", "Vcc", 0), ("uint8_t", "I2Cerr", 0)]
        )
    );
    assert_eq!(
        CRC_EXTRA_AHRS2,
        compute_crc_extra(
            "AHRS2",
            &[
                ("float", "roll", 0),
                ("float", "pitch", 0),
                ("float", "yaw", 0),
                ("float", "altitude", 0),
                ("int32_t", "lat", 0),
                ("int32_t", "lng", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_VIBRATION,
        compute_crc_extra(
            "VIBRATION",
            &[
                ("uint64_t", "time_usec", 0),
                ("float", "vibration_x", 0),
                ("float", "vibration_y", 0),
                ("float", "vibration_z", 0),
                ("uint32_t", "clipping_0", 0),
                ("uint32_t", "clipping_1", 0),
                ("uint32_t", "clipping_2", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_HOME_POSITION,
        compute_crc_extra(
            "HOME_POSITION",
            &[
                ("int32_t", "latitude", 0),
                ("int32_t", "longitude", 0),
                ("int32_t", "altitude", 0),
                ("float", "x", 0),
                ("float", "y", 0),
                ("float", "z", 0),
                ("float", "q", 4),
                ("float", "approach_x", 0),
                ("float", "approach_y", 0),
                ("float", "approach_z", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_PROTOCOL_VERSION,
        compute_crc_extra(
            "PROTOCOL_VERSION",
            &[
                ("uint16_t", "version", 0),
                ("uint16_t", "min_version", 0),
                ("uint16_t", "max_version", 0),
                ("uint8_t", "spec_version_hash", 8),
                ("uint8_t", "library_version_hash", 8),
            ]
        )
    );
    // v0.8 Mission Planner 交互消息 CRC_EXTRA 全量校验
    assert_eq!(
        CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN,
        compute_crc_extra(
            "SET_GPS_GLOBAL_ORIGIN",
            &[
                ("int32_t", "latitude", 0),
                ("int32_t", "longitude", 0),
                ("int32_t", "altitude", 0),
                ("uint8_t", "target_system", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_GPS_GLOBAL_ORIGIN,
        compute_crc_extra(
            "GPS_GLOBAL_ORIGIN",
            &[
                ("int32_t", "latitude", 0),
                ("int32_t", "longitude", 0),
                ("int32_t", "altitude", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_ATTITUDE_TARGET,
        compute_crc_extra(
            "ATTITUDE_TARGET",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("float", "q", 4),
                ("float", "body_roll_rate", 0),
                ("float", "body_pitch_rate", 0),
                ("float", "body_yaw_rate", 0),
                ("float", "thrust", 0),
                ("uint8_t", "type_mask", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_TIMESYNC,
        compute_crc_extra("TIMESYNC", &[("int64_t", "tc1", 0), ("int64_t", "ts1", 0)])
    );
    assert_eq!(
        CRC_EXTRA_LOG_REQUEST_LIST,
        compute_crc_extra(
            "LOG_REQUEST_LIST",
            &[
                ("uint16_t", "start", 0),
                ("uint16_t", "end", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_LOG_ENTRY,
        compute_crc_extra(
            "LOG_ENTRY",
            &[
                ("uint32_t", "time_utc", 0),
                ("uint32_t", "size", 0),
                ("uint16_t", "id", 0),
                ("uint16_t", "num_logs", 0),
                ("uint16_t", "last_log_num", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_LOG_REQUEST_DATA,
        compute_crc_extra(
            "LOG_REQUEST_DATA",
            &[
                ("uint32_t", "ofs", 0),
                ("uint32_t", "count", 0),
                ("uint16_t", "id", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_LOG_DATA,
        compute_crc_extra(
            "LOG_DATA",
            &[
                ("uint32_t", "ofs", 0),
                ("uint16_t", "id", 0),
                ("uint8_t", "count", 0),
                ("uint8_t", "data", 90),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_LOG_ERASE,
        compute_crc_extra(
            "LOG_ERASE",
            &[
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0)
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_LOG_REQUEST_END,
        compute_crc_extra(
            "LOG_REQUEST_END",
            &[
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0)
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_SENSOR_OFFSETS,
        compute_crc_extra(
            "SENSOR_OFFSETS",
            &[
                ("float", "mag_declination", 0),
                ("int32_t", "raw_press", 0),
                ("int32_t", "raw_temp", 0),
                ("float", "gyro_cal_x", 0),
                ("float", "gyro_cal_y", 0),
                ("float", "gyro_cal_z", 0),
                ("float", "accel_cal_x", 0),
                ("float", "accel_cal_y", 0),
                ("float", "accel_cal_z", 0),
                ("int16_t", "mag_ofs_x", 0),
                ("int16_t", "mag_ofs_y", 0),
                ("int16_t", "mag_ofs_z", 0),
            ]
        )
    );
}
