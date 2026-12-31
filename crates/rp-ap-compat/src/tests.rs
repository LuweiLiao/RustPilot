//! crate 根部 MAVLink v2 基础编解码测试。

use crate::dataflash::{df_encode_fmt, DF_MSG_FMT};
use crate::{
    decode_mavlink_v2_command, encode_heartbeat, encode_mavlink_v2, mavlink_crc_bytes,
    InboundMavCommand, CRC_EXTRA_HEARTBEAT, CRC_EXTRA_PARAM_SET, MAVLINK_V2_STX,
    MAV_PARAM_TYPE_REAL32, MSG_ID_PARAM_SET,
};
use rp_vehicles::{FlightMode, VehicleClass};

#[test]
fn heartbeat_roundtrip_crc_is_valid() {
    let mut buf = [0u8; 64];
    let n = encode_heartbeat(
        1,
        1,
        0,
        VehicleClass::QuadCopter,
        FlightMode::Stabilize,
        false,
        &mut buf,
    )
    .unwrap();
    assert_eq!(buf[0], MAVLINK_V2_STX);
    let len = buf[1] as usize;
    assert_eq!(n, 12 + len);
    let expected_crc = mavlink_crc_bytes(&buf[1..10 + len], CRC_EXTRA_HEARTBEAT);
    let actual_crc = u16::from_le_bytes([buf[10 + len], buf[11 + len]]);
    assert_eq!(actual_crc, expected_crc);
}

#[test]
fn param_set_decode_handles_mavlink_v2_zero_truncation() {
    let mut payload = [0u8; 23];
    payload[0..4].copy_from_slice(&650.0f32.to_le_bytes());
    payload[4] = 1; // target_system
    payload[5] = 1; // target_component
    payload[6..17].copy_from_slice(b"WPNAV_SPEED");
    payload[22] = MAV_PARAM_TYPE_REAL32;

    let mut frame = [0u8; 64];
    let n = encode_mavlink_v2(
        255,
        0,
        7,
        MSG_ID_PARAM_SET,
        CRC_EXTRA_PARAM_SET,
        &payload,
        &mut frame,
    )
    .unwrap();
    match decode_mavlink_v2_command(&frame[..n]).unwrap() {
        InboundMavCommand::ParamSet {
            name_buf,
            name_len,
            value,
        } => {
            assert_eq!(&name_buf[..name_len], b"WPNAV_SPEED");
            assert!((value - 650.0).abs() < 1e-5);
        }
        _ => panic!("expected ParamSet"),
    }
}

#[test]
fn dataflash_fmt_header_matches_ardupilot_magic() {
    let mut fmt = [0u8; 89];
    df_encode_fmt(
        DF_MSG_FMT,
        89,
        "FMT",
        "BBnNZ",
        "Type,Length,Name,Format,Columns",
        &mut fmt,
    );
    assert_eq!(&fmt[0..3], &[0xA3, 0x95, 0x80]);
    assert_eq!(&fmt[5..8], b"FMT");
}
