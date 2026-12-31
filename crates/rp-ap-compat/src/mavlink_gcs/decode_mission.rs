//! 航点任务协议单条消息的解码器。

use super::decode::validate_frame;
use super::{
    MissionAck, MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt,
    MissionRequestList, CRC_EXTRA_MISSION_ACK, CRC_EXTRA_MISSION_CLEAR_ALL,
    CRC_EXTRA_MISSION_COUNT, CRC_EXTRA_MISSION_CURRENT, CRC_EXTRA_MISSION_ITEM_INT,
    CRC_EXTRA_MISSION_REQUEST_INT, CRC_EXTRA_MISSION_REQUEST_LIST, MSG_ID_MISSION_ACK,
    MSG_ID_MISSION_CLEAR_ALL, MSG_ID_MISSION_COUNT, MSG_ID_MISSION_CURRENT,
    MSG_ID_MISSION_ITEM_INT, MSG_ID_MISSION_REQUEST_INT, MSG_ID_MISSION_REQUEST_LIST,
};

pub(super) fn decode_mission_request_list_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> MissionRequestList {
    let mut full = [0u8; 3];
    let cpy = payload.len().min(3);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    MissionRequestList {
        src_sys_id,
        src_comp_id,
        target_system: full[0],
        target_component: full[1],
        mission_type: full[2],
    }
}

/// 解码 `MISSION_REQUEST_LIST`（msg_id = 43, CRC_EXTRA = 132）
pub fn decode_mission_request_list(frame: &[u8]) -> Option<MissionRequestList> {
    let (src_sys, src_comp, payload) = validate_frame(
        frame,
        MSG_ID_MISSION_REQUEST_LIST,
        CRC_EXTRA_MISSION_REQUEST_LIST,
    )?;
    Some(decode_mission_request_list_payload(
        src_sys, src_comp, payload,
    ))
}

pub(super) fn decode_mission_count_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> MissionCount {
    let mut full = [0u8; 5];
    let cpy = payload.len().min(5);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    MissionCount {
        src_sys_id,
        src_comp_id,
        count: u16::from_le_bytes([full[0], full[1]]),
        target_system: full[2],
        target_component: full[3],
        mission_type: full[4],
    }
}

/// 解码 `MISSION_COUNT`（msg_id = 44, CRC_EXTRA = 221）
pub fn decode_mission_count(frame: &[u8]) -> Option<MissionCount> {
    let (src_sys, src_comp, payload) =
        validate_frame(frame, MSG_ID_MISSION_COUNT, CRC_EXTRA_MISSION_COUNT)?;
    Some(decode_mission_count_payload(src_sys, src_comp, payload))
}

pub(super) fn decode_mission_clear_all_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> MissionClearAll {
    let mut full = [0u8; 3];
    let cpy = payload.len().min(3);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    MissionClearAll {
        src_sys_id,
        src_comp_id,
        target_system: full[0],
        target_component: full[1],
        mission_type: full[2],
    }
}

/// 解码 `MISSION_CLEAR_ALL`（msg_id = 45, CRC_EXTRA = 232）
pub fn decode_mission_clear_all(frame: &[u8]) -> Option<MissionClearAll> {
    let (src_sys, src_comp, payload) =
        validate_frame(frame, MSG_ID_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_CLEAR_ALL)?;
    Some(decode_mission_clear_all_payload(src_sys, src_comp, payload))
}

pub(super) fn decode_mission_request_int_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> MissionRequestInt {
    let mut full = [0u8; 5];
    let cpy = payload.len().min(5);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    MissionRequestInt {
        src_sys_id,
        src_comp_id,
        seq: u16::from_le_bytes([full[0], full[1]]),
        target_system: full[2],
        target_component: full[3],
        mission_type: full[4],
    }
}

/// 解码 `MISSION_REQUEST_INT`（msg_id = 51, CRC_EXTRA = 196）
pub fn decode_mission_request_int(frame: &[u8]) -> Option<MissionRequestInt> {
    let (src_sys, src_comp, payload) = validate_frame(
        frame,
        MSG_ID_MISSION_REQUEST_INT,
        CRC_EXTRA_MISSION_REQUEST_INT,
    )?;
    Some(decode_mission_request_int_payload(
        src_sys, src_comp, payload,
    ))
}

pub(super) fn decode_mission_item_int_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> MissionItemInt {
    let mut full = [0u8; 38];
    let cpy = payload.len().min(38);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    MissionItemInt {
        src_sys_id,
        src_comp_id,
        param1: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        param2: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        param3: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        param4: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        x: i32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        y: i32::from_le_bytes([full[20], full[21], full[22], full[23]]),
        z: f32::from_le_bytes([full[24], full[25], full[26], full[27]]),
        seq: u16::from_le_bytes([full[28], full[29]]),
        command: u16::from_le_bytes([full[30], full[31]]),
        target_system: full[32],
        target_component: full[33],
        frame: full[34],
        current: full[35],
        autocontinue: full[36],
        mission_type: full[37],
    }
}

/// 解码 `MISSION_ITEM_INT`（msg_id = 73, CRC_EXTRA = 38）
pub fn decode_mission_item_int(frame: &[u8]) -> Option<MissionItemInt> {
    let (src_sys, src_comp, payload) =
        validate_frame(frame, MSG_ID_MISSION_ITEM_INT, CRC_EXTRA_MISSION_ITEM_INT)?;
    Some(decode_mission_item_int_payload(src_sys, src_comp, payload))
}

/// 解码 `MISSION_ACK`
pub fn decode_mission_ack(frame: &[u8]) -> Option<MissionAck> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_MISSION_ACK, CRC_EXTRA_MISSION_ACK)?;
    let mut full = [0u8; 4];
    let cpy = payload.len().min(4);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(MissionAck {
        target_system: full[0],
        target_component: full[1],
        ack_type: full[2],
        mission_type: full[3],
    })
}

/// 解码 `MISSION_CURRENT` 的基础 `seq` 字段
pub fn decode_mission_current(frame: &[u8]) -> Option<u16> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_MISSION_CURRENT, CRC_EXTRA_MISSION_CURRENT)?;
    let mut full = [0u8; 2];
    let cpy = payload.len().min(2);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(u16::from_le_bytes(full))
}
