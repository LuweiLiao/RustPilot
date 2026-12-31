//! `mavlink_gcs` 单元测试入口与公共断言。

mod crc_extra;
mod inbound;
mod messages;
mod v04;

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
