//! 常用 MAVLink common.xml 入站控制消息。
//!
//! 重点覆盖 ArduPilot 外部控制最常用的四类消息，所有姿态输入直接保留四元数，
//! 不在协议层把姿态拆成欧拉角。

use crate::{mavlink_crc_bytes, MAVLINK_V2_STX};

pub const MSG_ID_MISSION_ITEM: u32 = 39;
pub const MSG_ID_MISSION_REQUEST: u32 = 40;
pub const MSG_ID_MISSION_SET_CURRENT: u32 = 41;
pub const MSG_ID_COMMAND_INT: u32 = 75;
pub const MSG_ID_SET_ATTITUDE_TARGET: u32 = 82;
pub const MSG_ID_SET_POSITION_TARGET_LOCAL_NED: u32 = 84;
pub const MSG_ID_SET_POSITION_TARGET_GLOBAL_INT: u32 = 86;

pub const CRC_EXTRA_MISSION_ITEM: u8 = 254;
pub const CRC_EXTRA_MISSION_REQUEST: u8 = 230;
pub const CRC_EXTRA_MISSION_SET_CURRENT: u8 = 28;
pub const CRC_EXTRA_COMMAND_INT: u8 = 158;
pub const CRC_EXTRA_SET_ATTITUDE_TARGET: u8 = 49;
pub const CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED: u8 = 143;
pub const CRC_EXTRA_SET_POSITION_TARGET_GLOBAL_INT: u8 = 5;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SetAttitudeTarget {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub time_boot_ms: u32,
    pub target_system: u8,
    pub target_component: u8,
    pub type_mask: u8,
    pub q: [f32; 4],
    pub body_roll_rate: f32,
    pub body_pitch_rate: f32,
    pub body_yaw_rate: f32,
    pub thrust: f32,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SetPositionTargetLocalNed {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub time_boot_ms: u32,
    pub target_system: u8,
    pub target_component: u8,
    pub coordinate_frame: u8,
    pub type_mask: u16,
    pub position_ned: [f32; 3],
    pub velocity_ned: [f32; 3],
    pub acceleration_ned: [f32; 3],
    pub yaw_rad: f32,
    pub yaw_rate_rad_s: f32,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SetPositionTargetGlobalInt {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub time_boot_ms: u32,
    pub target_system: u8,
    pub target_component: u8,
    pub coordinate_frame: u8,
    pub type_mask: u16,
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_m: f32,
    pub velocity_ned: [f32; 3],
    pub acceleration_ned: [f32; 3],
    pub yaw_rad: f32,
    pub yaw_rate_rad_s: f32,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CommandInt {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub frame: u8,
    pub command: u16,
    pub current: u8,
    pub autocontinue: u8,
    pub params: [f32; 4],
    pub x: i32,
    pub y: i32,
    pub z: f32,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MissionRequest {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub seq: u16,
    pub mission_type: u8,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MissionSetCurrent {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub seq: u16,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MissionItemLegacy {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub seq: u16,
    pub frame: u8,
    pub command: u16,
    pub current: u8,
    pub autocontinue: u8,
    pub params: [f32; 4],
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub mission_type: u8,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub enum CommonInbound {
    SetAttitudeTarget(SetAttitudeTarget),
    SetPositionTargetLocalNed(SetPositionTargetLocalNed),
    SetPositionTargetGlobalInt(SetPositionTargetGlobalInt),
    CommandInt(CommandInt),
    MissionRequest(MissionRequest),
    MissionSetCurrent(MissionSetCurrent),
    MissionItemLegacy(MissionItemLegacy),
}

fn payload_padded<const N: usize>(
    frame: &[u8],
    msg_id_expected: u32,
    crc_extra: u8,
) -> Option<(u8, u8, [u8; N])> {
    if frame.len() < 12 || frame[0] != MAVLINK_V2_STX {
        return None;
    }
    let len = frame[1] as usize;
    if len == 0 || len > N || frame.len() < 12 + len {
        return None;
    }
    let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
    if msg_id != msg_id_expected {
        return None;
    }
    let crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
    if mavlink_crc_bytes(&frame[1..10 + len], crc_extra) != crc {
        return None;
    }
    let mut out = [0u8; N];
    out[..len].copy_from_slice(&frame[10..10 + len]);
    Some((frame[5], frame[6], out))
}

#[inline]
fn u16_at(p: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([p[o], p[o + 1]])
}

#[inline]
fn i32_at(p: &[u8], o: usize) -> i32 {
    i32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]])
}

#[inline]
fn f32_at(p: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]])
}

pub fn decode_set_attitude_target(frame: &[u8]) -> Option<SetAttitudeTarget> {
    let (src_sys_id, src_comp_id, p) = payload_padded::<39>(
        frame,
        MSG_ID_SET_ATTITUDE_TARGET,
        CRC_EXTRA_SET_ATTITUDE_TARGET,
    )?;
    Some(SetAttitudeTarget {
        src_sys_id,
        src_comp_id,
        time_boot_ms: u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
        q: [f32_at(&p, 4), f32_at(&p, 8), f32_at(&p, 12), f32_at(&p, 16)],
        body_roll_rate: f32_at(&p, 20),
        body_pitch_rate: f32_at(&p, 24),
        body_yaw_rate: f32_at(&p, 28),
        thrust: f32_at(&p, 32),
        target_system: p[36],
        target_component: p[37],
        type_mask: p[38],
    })
}

pub fn decode_set_position_target_local_ned(frame: &[u8]) -> Option<SetPositionTargetLocalNed> {
    let (src_sys_id, src_comp_id, p) = payload_padded::<53>(
        frame,
        MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
        CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED,
    )?;
    Some(SetPositionTargetLocalNed {
        src_sys_id,
        src_comp_id,
        time_boot_ms: u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
        position_ned: [f32_at(&p, 4), f32_at(&p, 8), f32_at(&p, 12)],
        velocity_ned: [f32_at(&p, 16), f32_at(&p, 20), f32_at(&p, 24)],
        acceleration_ned: [f32_at(&p, 28), f32_at(&p, 32), f32_at(&p, 36)],
        yaw_rad: f32_at(&p, 40),
        yaw_rate_rad_s: f32_at(&p, 44),
        type_mask: u16_at(&p, 48),
        target_system: p[50],
        target_component: p[51],
        coordinate_frame: p[52],
    })
}

pub fn decode_set_position_target_global_int(frame: &[u8]) -> Option<SetPositionTargetGlobalInt> {
    let (src_sys_id, src_comp_id, p) = payload_padded::<53>(
        frame,
        MSG_ID_SET_POSITION_TARGET_GLOBAL_INT,
        CRC_EXTRA_SET_POSITION_TARGET_GLOBAL_INT,
    )?;
    Some(SetPositionTargetGlobalInt {
        src_sys_id,
        src_comp_id,
        time_boot_ms: u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
        latitude_e7: i32_at(&p, 4),
        longitude_e7: i32_at(&p, 8),
        altitude_m: f32_at(&p, 12),
        velocity_ned: [f32_at(&p, 16), f32_at(&p, 20), f32_at(&p, 24)],
        acceleration_ned: [f32_at(&p, 28), f32_at(&p, 32), f32_at(&p, 36)],
        yaw_rad: f32_at(&p, 40),
        yaw_rate_rad_s: f32_at(&p, 44),
        type_mask: u16_at(&p, 48),
        target_system: p[50],
        target_component: p[51],
        coordinate_frame: p[52],
    })
}

pub fn decode_command_int(frame: &[u8]) -> Option<CommandInt> {
    let (src_sys_id, src_comp_id, p) =
        payload_padded::<35>(frame, MSG_ID_COMMAND_INT, CRC_EXTRA_COMMAND_INT)?;
    Some(CommandInt {
        src_sys_id,
        src_comp_id,
        params: [f32_at(&p, 0), f32_at(&p, 4), f32_at(&p, 8), f32_at(&p, 12)],
        x: i32_at(&p, 16),
        y: i32_at(&p, 20),
        z: f32_at(&p, 24),
        command: u16_at(&p, 28),
        target_system: p[30],
        target_component: p[31],
        frame: p[32],
        current: p[33],
        autocontinue: p[34],
    })
}

pub fn decode_mission_request(frame: &[u8]) -> Option<MissionRequest> {
    let (src_sys_id, src_comp_id, p) =
        payload_padded::<5>(frame, MSG_ID_MISSION_REQUEST, CRC_EXTRA_MISSION_REQUEST)?;
    Some(MissionRequest {
        src_sys_id,
        src_comp_id,
        seq: u16_at(&p, 0),
        target_system: p[2],
        target_component: p[3],
        mission_type: if p.len() > 4 { p[4] } else { 0 },
    })
}

pub fn decode_mission_set_current(frame: &[u8]) -> Option<MissionSetCurrent> {
    let (src_sys_id, src_comp_id, p) = payload_padded::<4>(
        frame,
        MSG_ID_MISSION_SET_CURRENT,
        CRC_EXTRA_MISSION_SET_CURRENT,
    )?;
    Some(MissionSetCurrent {
        src_sys_id,
        src_comp_id,
        seq: u16_at(&p, 0),
        target_system: p[2],
        target_component: p[3],
    })
}

pub fn decode_mission_item_legacy(frame: &[u8]) -> Option<MissionItemLegacy> {
    let (src_sys_id, src_comp_id, p) =
        payload_padded::<38>(frame, MSG_ID_MISSION_ITEM, CRC_EXTRA_MISSION_ITEM)?;
    Some(MissionItemLegacy {
        src_sys_id,
        src_comp_id,
        params: [f32_at(&p, 0), f32_at(&p, 4), f32_at(&p, 8), f32_at(&p, 12)],
        x: f32_at(&p, 16),
        y: f32_at(&p, 20),
        z: f32_at(&p, 24),
        seq: u16_at(&p, 28),
        command: u16_at(&p, 30),
        target_system: p[32],
        target_component: p[33],
        frame: p[34],
        current: p[35],
        autocontinue: p[36],
        mission_type: p[37],
    })
}

pub fn decode_common_inbound(frame: &[u8]) -> Option<CommonInbound> {
    if let Some(v) = decode_set_attitude_target(frame) {
        return Some(CommonInbound::SetAttitudeTarget(v));
    }
    if let Some(v) = decode_set_position_target_local_ned(frame) {
        return Some(CommonInbound::SetPositionTargetLocalNed(v));
    }
    if let Some(v) = decode_set_position_target_global_int(frame) {
        return Some(CommonInbound::SetPositionTargetGlobalInt(v));
    }
    if let Some(v) = decode_command_int(frame) {
        return Some(CommonInbound::CommandInt(v));
    }
    if let Some(v) = decode_mission_request(frame) {
        return Some(CommonInbound::MissionRequest(v));
    }
    if let Some(v) = decode_mission_set_current(frame) {
        return Some(CommonInbound::MissionSetCurrent(v));
    }
    decode_mission_item_legacy(frame).map(CommonInbound::MissionItemLegacy)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::encode_mavlink_v2;

    #[test]
    fn set_attitude_target_keeps_quaternion_and_rates_exact() {
        let mut payload = [0u8; 39];
        payload[0..4].copy_from_slice(&123u32.to_le_bytes());
        for (i, v) in [0.5f32, 0.5, -0.5, 0.5].iter().enumerate() {
            payload[4 + i * 4..8 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        payload[20..24].copy_from_slice(&0.1f32.to_le_bytes());
        payload[24..28].copy_from_slice(&(-0.2f32).to_le_bytes());
        payload[28..32].copy_from_slice(&0.3f32.to_le_bytes());
        payload[32..36].copy_from_slice(&0.7f32.to_le_bytes());
        payload[36] = 1;
        payload[37] = 1;
        payload[38] = 0;
        let mut frame = [0u8; 80];
        let n = encode_mavlink_v2(
            42,
            1,
            7,
            MSG_ID_SET_ATTITUDE_TARGET,
            CRC_EXTRA_SET_ATTITUDE_TARGET,
            &payload,
            &mut frame,
        )
        .unwrap();
        let decoded = decode_set_attitude_target(&frame[..n]).unwrap();
        assert_eq!(decoded.q, [0.5, 0.5, -0.5, 0.5]);
        assert!((decoded.thrust - 0.7).abs() < 1e-6);
    }
}
