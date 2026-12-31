//! 扩展入站帧校验、解码与分发。

use super::{
    CommandLong, FileTransferProtocol, InboundMavFrame, CRC_EXTRA_COMMAND_LONG,
    CRC_EXTRA_FILE_TRANSFER_PROTOCOL, MSG_ID_COMMAND_LONG, MSG_ID_FILE_TRANSFER_PROTOCOL,
};
use crate::{
    mavlink_crc_bytes, CRC_EXTRA_PARAM_REQUEST_LIST, CRC_EXTRA_PARAM_SET, MAVLINK_V2_STX,
    MSG_ID_PARAM_REQUEST_LIST, MSG_ID_PARAM_SET,
};

/// 从已校验帧的载荷解析 `COMMAND_LONG`（自动补齐 MAVLink v2 尾零截断）
fn decode_command_long_payload(src_sys_id: u8, src_comp_id: u8, payload: &[u8]) -> CommandLong {
    let mut full = [0u8; 33];
    let cpy = payload.len().min(33);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut params = [0.0f32; 7];
    for (i, slot) in params.iter_mut().enumerate() {
        let off = i * 4;
        *slot = f32::from_le_bytes([full[off], full[off + 1], full[off + 2], full[off + 3]]);
    }
    CommandLong {
        src_sys_id,
        src_comp_id,
        target_system: full[30],
        target_component: full[31],
        command: u16::from_le_bytes([full[28], full[29]]),
        confirmation: full[32],
        params,
    }
}

/// 解码完整 MAVLink v2 `COMMAND_LONG` 帧（校验 STX、长度与 CRC_EXTRA=152）
pub fn decode_command_long(frame: &[u8]) -> Option<CommandLong> {
    let (src_sys, src_comp, msg_id, payload) =
        validate_frame(frame, MSG_ID_COMMAND_LONG, CRC_EXTRA_COMMAND_LONG)?;
    let _ = msg_id;
    Some(decode_command_long_payload(src_sys, src_comp, payload))
}

fn decode_ftp_payload(payload: &[u8]) -> FileTransferProtocol {
    let mut wire = [0u8; 254];
    let cpy = payload.len().min(254);
    wire[..cpy].copy_from_slice(&payload[..cpy]);
    let mut ftp_payload = [0u8; 251];
    ftp_payload.copy_from_slice(&wire[3..254]);
    FileTransferProtocol {
        target_network: wire[0],
        target_system: wire[1],
        target_component: wire[2],
        payload: ftp_payload,
    }
}

/// 解码完整 MAVLink v2 `FILE_TRANSFER_PROTOCOL` 帧，返回 `(src_sys_id, src_comp_id, msg)`
pub fn decode_file_transfer_protocol(frame: &[u8]) -> Option<(u8, u8, FileTransferProtocol)> {
    let (src_sys, src_comp, _, payload) = validate_frame(
        frame,
        MSG_ID_FILE_TRANSFER_PROTOCOL,
        CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
    )?;
    Some((src_sys, src_comp, decode_ftp_payload(payload)))
}

fn validate_frame(
    frame: &[u8],
    expected_msg_id: u32,
    crc_extra: u8,
) -> Option<(u8, u8, u32, &[u8])> {
    if frame.len() < 12 || frame[0] != MAVLINK_V2_STX {
        return None;
    }
    let len = frame[1] as usize;
    if frame.len() < 12 + len {
        return None;
    }
    let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
    if msg_id != expected_msg_id {
        return None;
    }
    let rx_crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
    if mavlink_crc_bytes(&frame[1..10 + len], crc_extra) != rx_crc {
        return None;
    }
    Some((frame[5], frame[6], msg_id, &frame[10..10 + len]))
}

/// 统一解码入站 MAVLink v2 帧（PARAM / COMMAND_LONG / FILE_TRANSFER_PROTOCOL）
pub fn decode_mavlink_v2_frame(frame: &[u8]) -> Option<InboundMavFrame> {
    if frame.len() < 12 || frame[0] != MAVLINK_V2_STX {
        return None;
    }
    let len = frame[1] as usize;
    if frame.len() < 12 + len {
        return None;
    }
    let src_sys_id = frame[5];
    let src_comp_id = frame[6];
    let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
    let rx_crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
    let payload = &frame[10..10 + len];

    match msg_id {
        MSG_ID_PARAM_REQUEST_LIST => {
            if mavlink_crc_bytes(&frame[1..10 + len], CRC_EXTRA_PARAM_REQUEST_LIST) != rx_crc {
                return None;
            }
            Some(InboundMavFrame::ParamRequestList {
                src_sys_id,
                src_comp_id,
            })
        }
        MSG_ID_PARAM_SET => {
            if mavlink_crc_bytes(&frame[1..10 + len], CRC_EXTRA_PARAM_SET) != rx_crc {
                return None;
            }
            let mut full = [0u8; 23];
            let cpy = len.min(23);
            full[..cpy].copy_from_slice(&payload[..cpy]);
            let value = f32::from_le_bytes([full[0], full[1], full[2], full[3]]);
            let mut name_buf = [0u8; 16];
            name_buf.copy_from_slice(&full[6..22]);
            let name_len = name_buf.iter().position(|&b| b == 0).unwrap_or(16);
            Some(InboundMavFrame::ParamSet {
                src_sys_id,
                src_comp_id,
                name_buf,
                name_len,
                value,
            })
        }
        MSG_ID_COMMAND_LONG => {
            if mavlink_crc_bytes(&frame[1..10 + len], CRC_EXTRA_COMMAND_LONG) != rx_crc {
                return None;
            }
            Some(InboundMavFrame::CommandLong(decode_command_long_payload(
                src_sys_id,
                src_comp_id,
                payload,
            )))
        }
        MSG_ID_FILE_TRANSFER_PROTOCOL => {
            if mavlink_crc_bytes(&frame[1..10 + len], CRC_EXTRA_FILE_TRANSFER_PROTOCOL) != rx_crc {
                return None;
            }
            Some(InboundMavFrame::FileTransferProtocol {
                src_sys_id,
                src_comp_id,
                msg: decode_ftp_payload(payload),
            })
        }
        _ => None,
    }
}
