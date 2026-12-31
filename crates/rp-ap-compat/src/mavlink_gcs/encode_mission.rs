//! 航点任务协议消息的编码器。

use super::{
    MissionItemInt, CRC_EXTRA_MISSION_ACK, CRC_EXTRA_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_COUNT,
    CRC_EXTRA_MISSION_CURRENT, CRC_EXTRA_MISSION_ITEM_INT, CRC_EXTRA_MISSION_REQUEST_INT,
    CRC_EXTRA_MISSION_REQUEST_LIST, MSG_ID_MISSION_ACK, MSG_ID_MISSION_CLEAR_ALL,
    MSG_ID_MISSION_COUNT, MSG_ID_MISSION_CURRENT, MSG_ID_MISSION_ITEM_INT,
    MSG_ID_MISSION_REQUEST_INT, MSG_ID_MISSION_REQUEST_LIST,
};
use crate::encode_mavlink_v2;

/// 编码 `MISSION_REQUEST_LIST`（msg_id = 43, CRC_EXTRA = 132）
pub fn encode_mission_request_list(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    mission_type: u8,
    out: &mut [u8],
) -> Option<usize> {
    let payload = [target_system, target_component, mission_type];
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MISSION_REQUEST_LIST,
        CRC_EXTRA_MISSION_REQUEST_LIST,
        &payload,
        out,
    )
}

/// 编码 `MISSION_COUNT`（msg_id = 44, CRC_EXTRA = 221）
#[allow(clippy::too_many_arguments)]
pub fn encode_mission_count(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    count: u16,
    target_system: u8,
    target_component: u8,
    mission_type: u8,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 5];
    payload[0..2].copy_from_slice(&count.to_le_bytes());
    payload[2] = target_system;
    payload[3] = target_component;
    payload[4] = mission_type;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MISSION_COUNT,
        CRC_EXTRA_MISSION_COUNT,
        &payload,
        out,
    )
}

/// 编码 `MISSION_CLEAR_ALL`（msg_id = 45, CRC_EXTRA = 232）
pub fn encode_mission_clear_all(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    mission_type: u8,
    out: &mut [u8],
) -> Option<usize> {
    let payload = [target_system, target_component, mission_type];
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MISSION_CLEAR_ALL,
        CRC_EXTRA_MISSION_CLEAR_ALL,
        &payload,
        out,
    )
}

/// 编码 `MISSION_REQUEST_INT`（msg_id = 51, CRC_EXTRA = 196）
#[allow(clippy::too_many_arguments)]
pub fn encode_mission_request_int(
    sys_id: u8,
    comp_id: u8,
    mav_seq: u8,
    mission_seq: u16,
    target_system: u8,
    target_component: u8,
    mission_type: u8,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 5];
    payload[0..2].copy_from_slice(&mission_seq.to_le_bytes());
    payload[2] = target_system;
    payload[3] = target_component;
    payload[4] = mission_type;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        mav_seq,
        MSG_ID_MISSION_REQUEST_INT,
        CRC_EXTRA_MISSION_REQUEST_INT,
        &payload,
        out,
    )
}

/// 编码 `MISSION_ITEM_INT`（msg_id = 73, CRC_EXTRA = 38，37 字节基础 + 1 字节 `mission_type`）
pub fn encode_mission_item_int(
    sys_id: u8,
    comp_id: u8,
    mav_seq: u8,
    item: &MissionItemInt,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 38];
    payload[0..4].copy_from_slice(&item.param1.to_le_bytes());
    payload[4..8].copy_from_slice(&item.param2.to_le_bytes());
    payload[8..12].copy_from_slice(&item.param3.to_le_bytes());
    payload[12..16].copy_from_slice(&item.param4.to_le_bytes());
    payload[16..20].copy_from_slice(&item.x.to_le_bytes());
    payload[20..24].copy_from_slice(&item.y.to_le_bytes());
    payload[24..28].copy_from_slice(&item.z.to_le_bytes());
    payload[28..30].copy_from_slice(&item.seq.to_le_bytes());
    payload[30..32].copy_from_slice(&item.command.to_le_bytes());
    payload[32] = item.target_system;
    payload[33] = item.target_component;
    payload[34] = item.frame;
    payload[35] = item.current;
    payload[36] = item.autocontinue;
    payload[37] = item.mission_type;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        mav_seq,
        MSG_ID_MISSION_ITEM_INT,
        CRC_EXTRA_MISSION_ITEM_INT,
        &payload,
        out,
    )
}

/// 编码 `MISSION_ACK`（msg_id = 47, CRC_EXTRA = 153，3 字节基础 + 1 字节 `mission_type`）
#[allow(clippy::too_many_arguments)]
pub fn encode_mission_ack(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    ack_type: u8,
    mission_type: u8,
    out: &mut [u8],
) -> Option<usize> {
    let payload = [target_system, target_component, ack_type, mission_type];
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MISSION_ACK,
        CRC_EXTRA_MISSION_ACK,
        &payload,
        out,
    )
}

/// 编码 `MISSION_CURRENT`（msg_id = 42, CRC_EXTRA = 28，2 字节基础载荷 `seq`）
pub fn encode_mission_current(
    sys_id: u8,
    comp_id: u8,
    mav_seq: u8,
    mission_seq: u16,
    out: &mut [u8],
) -> Option<usize> {
    let payload = mission_seq.to_le_bytes();
    encode_mavlink_v2(
        sys_id,
        comp_id,
        mav_seq,
        MSG_ID_MISSION_CURRENT,
        CRC_EXTRA_MISSION_CURRENT,
        &payload,
        out,
    )
}
