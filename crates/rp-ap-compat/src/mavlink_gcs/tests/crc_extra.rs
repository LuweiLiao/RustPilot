//! 按官方 XML 字段表复算 GCS 消息的 CRC_EXTRA。

use super::super::{
    CRC_EXTRA_AUTOPILOT_VERSION, CRC_EXTRA_EKF_STATUS_REPORT, CRC_EXTRA_GLOBAL_POSITION_INT,
    CRC_EXTRA_GPS_RAW_INT, CRC_EXTRA_MAG_CAL_PROGRESS, CRC_EXTRA_MAG_CAL_REPORT,
    CRC_EXTRA_MISSION_ACK, CRC_EXTRA_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_COUNT,
    CRC_EXTRA_MISSION_CURRENT, CRC_EXTRA_MISSION_ITEM_INT, CRC_EXTRA_MISSION_REQUEST_INT,
    CRC_EXTRA_MISSION_REQUEST_LIST, CRC_EXTRA_PARAM_REQUEST_READ, CRC_EXTRA_POWER_STATUS,
    CRC_EXTRA_RC_CHANNELS, CRC_EXTRA_SET_MODE, CRC_EXTRA_VFR_HUD,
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
fn all_gcs_crc_extra_values_match_official_xml_spec() {
    assert_eq!(
        CRC_EXTRA_AUTOPILOT_VERSION,
        compute_crc_extra(
            "AUTOPILOT_VERSION",
            &[
                ("uint64_t", "capabilities", 0),
                ("uint64_t", "uid", 0),
                ("uint32_t", "flight_sw_version", 0),
                ("uint32_t", "middleware_sw_version", 0),
                ("uint32_t", "os_sw_version", 0),
                ("uint32_t", "board_version", 0),
                ("uint16_t", "vendor_id", 0),
                ("uint16_t", "product_id", 0),
                ("uint8_t", "flight_custom_version", 8),
                ("uint8_t", "middleware_custom_version", 8),
                ("uint8_t", "os_custom_version", 8),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_GLOBAL_POSITION_INT,
        compute_crc_extra(
            "GLOBAL_POSITION_INT",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("int32_t", "lat", 0),
                ("int32_t", "lon", 0),
                ("int32_t", "alt", 0),
                ("int32_t", "relative_alt", 0),
                ("int16_t", "vx", 0),
                ("int16_t", "vy", 0),
                ("int16_t", "vz", 0),
                ("uint16_t", "hdg", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_VFR_HUD,
        compute_crc_extra(
            "VFR_HUD",
            &[
                ("float", "airspeed", 0),
                ("float", "groundspeed", 0),
                ("float", "alt", 0),
                ("float", "climb", 0),
                ("int16_t", "heading", 0),
                ("uint16_t", "throttle", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_GPS_RAW_INT,
        compute_crc_extra(
            "GPS_RAW_INT",
            &[
                ("uint64_t", "time_usec", 0),
                ("int32_t", "lat", 0),
                ("int32_t", "lon", 0),
                ("int32_t", "alt", 0),
                ("uint16_t", "eph", 0),
                ("uint16_t", "epv", 0),
                ("uint16_t", "vel", 0),
                ("uint16_t", "cog", 0),
                ("uint8_t", "fix_type", 0),
                ("uint8_t", "satellites_visible", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_RC_CHANNELS,
        compute_crc_extra(
            "RC_CHANNELS",
            &[
                ("uint32_t", "time_boot_ms", 0),
                ("uint16_t", "chan1_raw", 0),
                ("uint16_t", "chan2_raw", 0),
                ("uint16_t", "chan3_raw", 0),
                ("uint16_t", "chan4_raw", 0),
                ("uint16_t", "chan5_raw", 0),
                ("uint16_t", "chan6_raw", 0),
                ("uint16_t", "chan7_raw", 0),
                ("uint16_t", "chan8_raw", 0),
                ("uint16_t", "chan9_raw", 0),
                ("uint16_t", "chan10_raw", 0),
                ("uint16_t", "chan11_raw", 0),
                ("uint16_t", "chan12_raw", 0),
                ("uint16_t", "chan13_raw", 0),
                ("uint16_t", "chan14_raw", 0),
                ("uint16_t", "chan15_raw", 0),
                ("uint16_t", "chan16_raw", 0),
                ("uint16_t", "chan17_raw", 0),
                ("uint16_t", "chan18_raw", 0),
                ("uint8_t", "chancount", 0),
                ("uint8_t", "rssi", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_EKF_STATUS_REPORT,
        compute_crc_extra(
            "EKF_STATUS_REPORT",
            &[
                ("float", "velocity_variance", 0),
                ("float", "pos_horiz_variance", 0),
                ("float", "pos_vert_variance", 0),
                ("float", "compass_variance", 0),
                ("float", "terrain_alt_variance", 0),
                ("uint16_t", "flags", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_SET_MODE,
        compute_crc_extra(
            "SET_MODE",
            &[
                ("uint32_t", "custom_mode", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "base_mode", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_PARAM_REQUEST_READ,
        compute_crc_extra(
            "PARAM_REQUEST_READ",
            &[
                ("int16_t", "param_index", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
                ("char", "param_id", 16),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MISSION_CURRENT,
        compute_crc_extra("MISSION_CURRENT", &[("uint16_t", "seq", 0)])
    );
    assert_eq!(
        CRC_EXTRA_MISSION_REQUEST_LIST,
        compute_crc_extra(
            "MISSION_REQUEST_LIST",
            &[
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MISSION_COUNT,
        compute_crc_extra(
            "MISSION_COUNT",
            &[
                ("uint16_t", "count", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MISSION_CLEAR_ALL,
        compute_crc_extra(
            "MISSION_CLEAR_ALL",
            &[
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MISSION_ACK,
        compute_crc_extra(
            "MISSION_ACK",
            &[
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
                ("uint8_t", "type", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MISSION_REQUEST_INT,
        compute_crc_extra(
            "MISSION_REQUEST_INT",
            &[
                ("uint16_t", "seq", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MISSION_ITEM_INT,
        compute_crc_extra(
            "MISSION_ITEM_INT",
            &[
                ("float", "param1", 0),
                ("float", "param2", 0),
                ("float", "param3", 0),
                ("float", "param4", 0),
                ("int32_t", "x", 0),
                ("int32_t", "y", 0),
                ("float", "z", 0),
                ("uint16_t", "seq", 0),
                ("uint16_t", "command", 0),
                ("uint8_t", "target_system", 0),
                ("uint8_t", "target_component", 0),
                ("uint8_t", "frame", 0),
                ("uint8_t", "current", 0),
                ("uint8_t", "autocontinue", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_POWER_STATUS,
        compute_crc_extra(
            "POWER_STATUS",
            &[
                ("uint16_t", "Vcc", 0),
                ("uint16_t", "Vservo", 0),
                ("uint16_t", "flags", 0),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MAG_CAL_PROGRESS,
        compute_crc_extra(
            "MAG_CAL_PROGRESS",
            &[
                ("float", "direction_x", 0),
                ("float", "direction_y", 0),
                ("float", "direction_z", 0),
                ("uint8_t", "compass_id", 0),
                ("uint8_t", "cal_mask", 0),
                ("uint8_t", "cal_status", 0),
                ("uint8_t", "attempt", 0),
                ("uint8_t", "completion_pct", 0),
                ("uint8_t", "completion_mask", 10),
            ]
        )
    );
    assert_eq!(
        CRC_EXTRA_MAG_CAL_REPORT,
        compute_crc_extra(
            "MAG_CAL_REPORT",
            &[
                ("float", "fitness", 0),
                ("float", "ofs_x", 0),
                ("float", "ofs_y", 0),
                ("float", "ofs_z", 0),
                ("float", "diag_x", 0),
                ("float", "diag_y", 0),
                ("float", "diag_z", 0),
                ("float", "offdiag_x", 0),
                ("float", "offdiag_y", 0),
                ("float", "offdiag_z", 0),
                ("uint8_t", "compass_id", 0),
                ("uint8_t", "cal_mask", 0),
                ("uint8_t", "cal_status", 0),
                ("uint8_t", "autosaved", 0),
            ]
        )
    );
}
