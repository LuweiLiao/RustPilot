//! 入站帧解包（MAVLink v1/v2）与 ArduPilot 扩展消息解码器。

use super::{
    LogRequestData, LogRequestList, RcChannelsOverride, RequestDataStream, SetGpsGlobalOrigin,
    TimesyncMsg, CRC_EXTRA_LOG_REQUEST_DATA, CRC_EXTRA_LOG_REQUEST_LIST,
    CRC_EXTRA_RC_CHANNELS_OVERRIDE, CRC_EXTRA_REQUEST_DATA_STREAM, CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN,
    CRC_EXTRA_TIMESYNC, MAVLINK_V1_STX, MSG_ID_LOG_REQUEST_DATA, MSG_ID_LOG_REQUEST_LIST,
    MSG_ID_RC_CHANNELS_OVERRIDE, MSG_ID_REQUEST_DATA_STREAM, MSG_ID_SET_GPS_GLOBAL_ORIGIN,
    MSG_ID_TIMESYNC,
};
use crate::{mavlink_crc_bytes, MAVLINK_V2_STX};

/// 统一校验 MAVLink v2 (`0xFD`) 或 MAVLink v1 (`0xFE`) 单帧并返回 `(src_sys, src_comp, msg_id, payload)`
pub fn unpack_mavlink_v1_or_v2(
    frame: &[u8],
    expected_crc_extra: u8,
) -> Option<(u8, u8, u32, &[u8])> {
    if frame.is_empty() {
        return None;
    }
    match frame[0] {
        MAVLINK_V2_STX => {
            if frame.len() < 12 {
                return None;
            }
            let len = frame[1] as usize;
            let sig = if (frame[2] & 0x01) != 0 { 13 } else { 0 };
            if frame.len() != 12 + len + sig {
                return None;
            }
            let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
            let expect = mavlink_crc_bytes(&frame[1..10 + len], expected_crc_extra);
            let actual = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
            if actual != expect {
                return None;
            }
            Some((frame[5], frame[6], msg_id, &frame[10..10 + len]))
        }
        MAVLINK_V1_STX => {
            if frame.len() < 8 {
                return None;
            }
            let len = frame[1] as usize;
            if frame.len() != 8 + len {
                return None;
            }
            let msg_id = frame[5] as u32;
            let expect = mavlink_crc_bytes(&frame[1..6 + len], expected_crc_extra);
            let actual = u16::from_le_bytes([frame[6 + len], frame[7 + len]]);
            if actual != expect {
                return None;
            }
            Some((frame[3], frame[4], msg_id, &frame[6..6 + len]))
        }
        _ => None,
    }
}

pub fn decode_request_data_stream(frame: &[u8]) -> Option<RequestDataStream> {
    let (sys, comp, msg_id, payload) =
        unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_REQUEST_DATA_STREAM)?;
    if msg_id != MSG_ID_REQUEST_DATA_STREAM {
        return None;
    }
    let mut full = [0u8; 6];
    let n = payload.len().min(6);
    full[..n].copy_from_slice(&payload[..n]);
    Some(RequestDataStream {
        src_sys_id: sys,
        src_comp_id: comp,
        req_message_rate: u16::from_le_bytes([full[0], full[1]]),
        target_system: full[2],
        target_component: full[3],
        req_stream_id: full[4],
        start_stop: full[5],
    })
}

pub fn decode_rc_channels_override(frame: &[u8]) -> Option<RcChannelsOverride> {
    let (sys, comp, msg_id, payload) =
        unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_RC_CHANNELS_OVERRIDE)?;
    if msg_id != MSG_ID_RC_CHANNELS_OVERRIDE {
        return None;
    }
    let mut full = [0u8; 18];
    let n = payload.len().min(18);
    full[..n].copy_from_slice(&payload[..n]);
    let mut chan_raw = [0u16; 8];
    for i in 0..8 {
        chan_raw[i] = u16::from_le_bytes([full[i * 2], full[i * 2 + 1]]);
    }
    Some(RcChannelsOverride {
        src_sys_id: sys,
        src_comp_id: comp,
        chan_raw,
        target_system: full[16],
        target_component: full[17],
    })
}

pub fn decode_set_gps_global_origin(frame: &[u8]) -> Option<SetGpsGlobalOrigin> {
    let (sys, comp, msg_id, payload) =
        unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN)?;
    if msg_id != MSG_ID_SET_GPS_GLOBAL_ORIGIN {
        return None;
    }
    let mut full = [0u8; 13];
    let n = payload.len().min(13);
    full[..n].copy_from_slice(&payload[..n]);
    Some(SetGpsGlobalOrigin {
        src_sys_id: sys,
        src_comp_id: comp,
        latitude_e7: i32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        longitude_e7: i32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        altitude_mm: i32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        target_system: full[12],
    })
}

pub fn decode_timesync(frame: &[u8]) -> Option<TimesyncMsg> {
    let (sys, comp, msg_id, payload) = unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_TIMESYNC)?;
    if msg_id != MSG_ID_TIMESYNC {
        return None;
    }
    let mut full = [0u8; 16];
    let n = payload.len().min(16);
    full[..n].copy_from_slice(&payload[..n]);
    Some(TimesyncMsg {
        src_sys_id: sys,
        src_comp_id: comp,
        tc1: i64::from_le_bytes(full[0..8].try_into().unwrap()),
        ts1: i64::from_le_bytes(full[8..16].try_into().unwrap()),
    })
}

pub fn decode_log_request_list(frame: &[u8]) -> Option<LogRequestList> {
    let (sys, comp, msg_id, payload) = unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_LOG_REQUEST_LIST)?;
    if msg_id != MSG_ID_LOG_REQUEST_LIST {
        return None;
    }
    let mut full = [0u8; 6];
    let n = payload.len().min(6);
    full[..n].copy_from_slice(&payload[..n]);
    Some(LogRequestList {
        src_sys_id: sys,
        src_comp_id: comp,
        start: u16::from_le_bytes([full[0], full[1]]),
        end: u16::from_le_bytes([full[2], full[3]]),
        target_system: full[4],
        target_component: full[5],
    })
}

pub fn decode_log_request_data(frame: &[u8]) -> Option<LogRequestData> {
    let (sys, comp, msg_id, payload) = unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_LOG_REQUEST_DATA)?;
    if msg_id != MSG_ID_LOG_REQUEST_DATA {
        return None;
    }
    let mut full = [0u8; 12];
    let n = payload.len().min(12);
    full[..n].copy_from_slice(&payload[..n]);
    Some(LogRequestData {
        src_sys_id: sys,
        src_comp_id: comp,
        ofs: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        count: u32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        id: u16::from_le_bytes([full[8], full[9]]),
        target_system: full[10],
        target_component: full[11],
    })
}
