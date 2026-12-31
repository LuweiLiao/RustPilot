//! 入站帧校验与分发、v0.4 高层命令解析。

use super::decode_mission::{
    decode_mission_clear_all_payload, decode_mission_count_payload,
    decode_mission_item_int_payload, decode_mission_request_int_payload,
    decode_mission_request_list_payload,
};
use super::decode_telemetry::{decode_param_request_read_payload, decode_set_mode_payload};
use super::{
    GcsInboundFrame, V04Command, CRC_EXTRA_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_COUNT,
    CRC_EXTRA_MISSION_ITEM_INT, CRC_EXTRA_MISSION_REQUEST_INT, CRC_EXTRA_MISSION_REQUEST_LIST,
    CRC_EXTRA_PARAM_REQUEST_READ, CRC_EXTRA_SET_MODE, MAV_CMD_ACCELCAL_VEHICLE_POS,
    MAV_CMD_DO_ACCEPT_MAG_CAL, MAV_CMD_DO_CANCEL_MAG_CAL, MAV_CMD_DO_MOTOR_TEST,
    MAV_CMD_DO_START_MAG_CAL, MAV_CMD_PREFLIGHT_CALIBRATION, MSG_ID_MISSION_CLEAR_ALL,
    MSG_ID_MISSION_COUNT, MSG_ID_MISSION_ITEM_INT, MSG_ID_MISSION_REQUEST_INT,
    MSG_ID_MISSION_REQUEST_LIST, MSG_ID_PARAM_REQUEST_READ, MSG_ID_SET_MODE,
};
use crate::mavlink_ardupilot::{
    decode_log_request_data, decode_log_request_list, decode_rc_channels_override,
    decode_request_data_stream, decode_set_gps_global_origin, decode_timesync,
    unpack_mavlink_v1_or_v2, CRC_EXTRA_LOG_ERASE, CRC_EXTRA_LOG_REQUEST_DATA,
    CRC_EXTRA_LOG_REQUEST_END, CRC_EXTRA_LOG_REQUEST_LIST, CRC_EXTRA_RC_CHANNELS_OVERRIDE,
    CRC_EXTRA_REQUEST_DATA_STREAM, CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN, CRC_EXTRA_TIMESYNC,
    MAVLINK_V1_STX, MSG_ID_LOG_ERASE, MSG_ID_LOG_REQUEST_DATA, MSG_ID_LOG_REQUEST_END,
    MSG_ID_LOG_REQUEST_LIST, MSG_ID_RC_CHANNELS_OVERRIDE, MSG_ID_REQUEST_DATA_STREAM,
    MSG_ID_SET_GPS_GLOBAL_ORIGIN, MSG_ID_TIMESYNC,
};
use crate::mavlink_ext::{
    decode_mavlink_v2_frame, CommandLong, InboundMavFrame, CRC_EXTRA_COMMAND_ACK,
    CRC_EXTRA_COMMAND_LONG, MSG_ID_COMMAND_ACK, MSG_ID_COMMAND_LONG,
};
use crate::{
    mavlink_crc_bytes, CRC_EXTRA_HEARTBEAT, CRC_EXTRA_PARAM_REQUEST_LIST, CRC_EXTRA_PARAM_SET,
    MAVLINK_V2_STX, MSG_ID_HEARTBEAT, MSG_ID_PARAM_REQUEST_LIST, MSG_ID_PARAM_SET,
};

pub(super) fn validate_frame(
    frame: &[u8],
    expected_msg_id: u32,
    crc_extra: u8,
) -> Option<(u8, u8, &[u8])> {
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
    Some((frame[5], frame[6], &frame[10..10 + len]))
}

/// 统一解码全部入站 GCS MAVLink v2 帧：
/// 包含全部既有 [`InboundMavFrame`] 变体，以及 `SET_MODE`、`PARAM_REQUEST_READ`、
/// `MISSION_REQUEST_LIST`、`MISSION_COUNT`、`MISSION_REQUEST_INT`、`MISSION_ITEM_INT`、
/// `MISSION_CLEAR_ALL`。
pub fn decode_gcs_mavlink_v2(frame: &[u8]) -> Option<GcsInboundFrame> {
    if let Some(legacy) = decode_mavlink_v2_frame(frame) {
        return Some(match legacy {
            InboundMavFrame::ParamRequestList {
                src_sys_id,
                src_comp_id,
            } => GcsInboundFrame::ParamRequestList {
                src_sys_id,
                src_comp_id,
            },
            InboundMavFrame::ParamSet {
                src_sys_id,
                src_comp_id,
                name_buf,
                name_len,
                value,
            } => GcsInboundFrame::ParamSet {
                src_sys_id,
                src_comp_id,
                name_buf,
                name_len,
                value,
            },
            InboundMavFrame::CommandLong(cmd) => GcsInboundFrame::CommandLong(cmd),
            InboundMavFrame::FileTransferProtocol {
                src_sys_id,
                src_comp_id,
                msg,
            } => GcsInboundFrame::FileTransferProtocol {
                src_sys_id,
                src_comp_id,
                msg,
            },
        });
    }

    if frame.is_empty() {
        return None;
    }
    let (src_sys_id, src_comp_id, msg_id, payload) = if frame[0] == MAVLINK_V2_STX {
        if frame.len() < 12 {
            return None;
        }
        let len = frame[1] as usize;
        if frame.len() < 12 + len {
            return None;
        }
        let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
        let crc_extra = match msg_id {
            MSG_ID_HEARTBEAT => CRC_EXTRA_HEARTBEAT,
            MSG_ID_SET_MODE => CRC_EXTRA_SET_MODE,
            MSG_ID_PARAM_REQUEST_READ => CRC_EXTRA_PARAM_REQUEST_READ,
            MSG_ID_MISSION_REQUEST_LIST => CRC_EXTRA_MISSION_REQUEST_LIST,
            MSG_ID_MISSION_COUNT => CRC_EXTRA_MISSION_COUNT,
            MSG_ID_MISSION_REQUEST_INT => CRC_EXTRA_MISSION_REQUEST_INT,
            MSG_ID_MISSION_ITEM_INT => CRC_EXTRA_MISSION_ITEM_INT,
            MSG_ID_MISSION_CLEAR_ALL => CRC_EXTRA_MISSION_CLEAR_ALL,
            MSG_ID_SET_GPS_GLOBAL_ORIGIN => CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN,
            MSG_ID_REQUEST_DATA_STREAM => CRC_EXTRA_REQUEST_DATA_STREAM,
            MSG_ID_RC_CHANNELS_OVERRIDE => CRC_EXTRA_RC_CHANNELS_OVERRIDE,
            MSG_ID_COMMAND_ACK => CRC_EXTRA_COMMAND_ACK,
            MSG_ID_TIMESYNC => CRC_EXTRA_TIMESYNC,
            MSG_ID_LOG_REQUEST_LIST => CRC_EXTRA_LOG_REQUEST_LIST,
            MSG_ID_LOG_REQUEST_DATA => CRC_EXTRA_LOG_REQUEST_DATA,
            MSG_ID_LOG_ERASE => CRC_EXTRA_LOG_ERASE,
            MSG_ID_LOG_REQUEST_END => CRC_EXTRA_LOG_REQUEST_END,
            _ => return None,
        };
        let rx_crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
        if mavlink_crc_bytes(&frame[1..10 + len], crc_extra) != rx_crc {
            return None;
        }
        (frame[5], frame[6], msg_id, &frame[10..10 + len])
    } else if frame[0] == MAVLINK_V1_STX {
        if frame.len() < 8 {
            return None;
        }
        let msg_id = frame[5] as u32;
        let crc_extra = match msg_id {
            MSG_ID_HEARTBEAT => CRC_EXTRA_HEARTBEAT,
            MSG_ID_SET_MODE => CRC_EXTRA_SET_MODE,
            MSG_ID_PARAM_REQUEST_READ => CRC_EXTRA_PARAM_REQUEST_READ,
            MSG_ID_PARAM_REQUEST_LIST => CRC_EXTRA_PARAM_REQUEST_LIST,
            MSG_ID_PARAM_SET => CRC_EXTRA_PARAM_SET,
            MSG_ID_MISSION_REQUEST_LIST => CRC_EXTRA_MISSION_REQUEST_LIST,
            MSG_ID_MISSION_COUNT => CRC_EXTRA_MISSION_COUNT,
            MSG_ID_MISSION_REQUEST_INT => CRC_EXTRA_MISSION_REQUEST_INT,
            MSG_ID_MISSION_ITEM_INT => CRC_EXTRA_MISSION_ITEM_INT,
            MSG_ID_MISSION_CLEAR_ALL => CRC_EXTRA_MISSION_CLEAR_ALL,
            MSG_ID_SET_GPS_GLOBAL_ORIGIN => CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN,
            MSG_ID_REQUEST_DATA_STREAM => CRC_EXTRA_REQUEST_DATA_STREAM,
            MSG_ID_RC_CHANNELS_OVERRIDE => CRC_EXTRA_RC_CHANNELS_OVERRIDE,
            MSG_ID_COMMAND_LONG => CRC_EXTRA_COMMAND_LONG,
            MSG_ID_COMMAND_ACK => CRC_EXTRA_COMMAND_ACK,
            MSG_ID_TIMESYNC => CRC_EXTRA_TIMESYNC,
            MSG_ID_LOG_REQUEST_LIST => CRC_EXTRA_LOG_REQUEST_LIST,
            MSG_ID_LOG_REQUEST_DATA => CRC_EXTRA_LOG_REQUEST_DATA,
            MSG_ID_LOG_ERASE => CRC_EXTRA_LOG_ERASE,
            MSG_ID_LOG_REQUEST_END => CRC_EXTRA_LOG_REQUEST_END,
            _ => return None,
        };
        unpack_mavlink_v1_or_v2(frame, crc_extra)?
    } else {
        return None;
    };

    match msg_id {
        MSG_ID_HEARTBEAT => Some(GcsInboundFrame::Heartbeat {
            src_sys_id,
            src_comp_id,
        }),
        MSG_ID_PARAM_REQUEST_LIST => Some(GcsInboundFrame::ParamRequestList {
            src_sys_id,
            src_comp_id,
        }),
        MSG_ID_PARAM_SET => {
            let mut full = [0u8; 23];
            let cpy = payload.len().min(23);
            full[..cpy].copy_from_slice(&payload[..cpy]);
            let value = f32::from_le_bytes([full[0], full[1], full[2], full[3]]);
            let mut name_buf = [0u8; 16];
            name_buf.copy_from_slice(&full[6..22]);
            let name_len = name_buf.iter().position(|&b| b == 0).unwrap_or(16);
            Some(GcsInboundFrame::ParamSet {
                src_sys_id,
                src_comp_id,
                name_buf,
                name_len,
                value,
            })
        }
        MSG_ID_COMMAND_LONG => {
            let mut full = [0u8; 33];
            let cpy = payload.len().min(33);
            full[..cpy].copy_from_slice(&payload[..cpy]);
            let mut params = [0.0f32; 7];
            for (i, slot) in params.iter_mut().enumerate() {
                let off = i * 4;
                *slot =
                    f32::from_le_bytes([full[off], full[off + 1], full[off + 2], full[off + 3]]);
            }
            Some(GcsInboundFrame::CommandLong(CommandLong {
                src_sys_id,
                src_comp_id,
                target_system: full[30],
                target_component: full[31],
                command: u16::from_le_bytes([full[28], full[29]]),
                confirmation: full[32],
                params,
            }))
        }
        MSG_ID_SET_MODE => Some(GcsInboundFrame::SetMode(decode_set_mode_payload(
            src_sys_id,
            src_comp_id,
            payload,
        ))),
        MSG_ID_PARAM_REQUEST_READ => Some(GcsInboundFrame::ParamRequestRead(
            decode_param_request_read_payload(src_sys_id, src_comp_id, payload),
        )),
        MSG_ID_MISSION_REQUEST_LIST => Some(GcsInboundFrame::MissionRequestList(
            decode_mission_request_list_payload(src_sys_id, src_comp_id, payload),
        )),
        MSG_ID_MISSION_COUNT => Some(GcsInboundFrame::MissionCount(decode_mission_count_payload(
            src_sys_id,
            src_comp_id,
            payload,
        ))),
        MSG_ID_MISSION_REQUEST_INT => Some(GcsInboundFrame::MissionRequestInt(
            decode_mission_request_int_payload(src_sys_id, src_comp_id, payload),
        )),
        MSG_ID_MISSION_ITEM_INT => Some(GcsInboundFrame::MissionItemInt(
            decode_mission_item_int_payload(src_sys_id, src_comp_id, payload),
        )),
        MSG_ID_MISSION_CLEAR_ALL => Some(GcsInboundFrame::MissionClearAll(
            decode_mission_clear_all_payload(src_sys_id, src_comp_id, payload),
        )),
        MSG_ID_REQUEST_DATA_STREAM => {
            decode_request_data_stream(frame).map(GcsInboundFrame::RequestDataStream)
        }
        MSG_ID_RC_CHANNELS_OVERRIDE => {
            decode_rc_channels_override(frame).map(GcsInboundFrame::RcChannelsOverride)
        }
        MSG_ID_COMMAND_ACK => {
            let mut full = [0u8; 3];
            let cpy = payload.len().min(3);
            full[..cpy].copy_from_slice(&payload[..cpy]);
            Some(GcsInboundFrame::CommandAck {
                src_sys_id,
                src_comp_id,
                command: u16::from_le_bytes([full[0], full[1]]),
                result: full[2],
            })
        }
        MSG_ID_SET_GPS_GLOBAL_ORIGIN => {
            decode_set_gps_global_origin(frame).map(GcsInboundFrame::SetGpsGlobalOrigin)
        }
        MSG_ID_TIMESYNC => decode_timesync(frame).map(GcsInboundFrame::Timesync),
        MSG_ID_LOG_REQUEST_LIST => {
            decode_log_request_list(frame).map(GcsInboundFrame::LogRequestList)
        }
        MSG_ID_LOG_REQUEST_DATA => {
            decode_log_request_data(frame).map(GcsInboundFrame::LogRequestData)
        }
        MSG_ID_LOG_ERASE => Some(GcsInboundFrame::LogErase {
            src_sys_id,
            src_comp_id,
        }),
        MSG_ID_LOG_REQUEST_END => Some(GcsInboundFrame::LogRequestEnd {
            src_sys_id,
            src_comp_id,
        }),
        _ => None,
    }
}

#[inline]
fn param_to_u8(val: f32) -> u8 {
    if !val.is_finite() || val < 0.0 {
        return 0;
    }
    let rounded = val + 0.5;
    if rounded >= u8::MAX as f32 {
        u8::MAX
    } else {
        rounded as u8
    }
}

/// 将 `COMMAND_LONG` 解析为 v0.4 校准 / 电机测试高层命令；非目标命令返回 `None`。
pub fn parse_v04_command(cmd: &CommandLong) -> Option<V04Command> {
    match cmd.command {
        MAV_CMD_DO_MOTOR_TEST => Some(V04Command::MotorTest {
            motor_seq: param_to_u8(cmd.params[0]),
            throttle_type: param_to_u8(cmd.params[1]),
            throttle_val: if cmd.params[2].is_finite() {
                cmd.params[2]
            } else {
                0.0
            },
            timeout_s: if cmd.params[3].is_finite() && cmd.params[3] >= 0.0 {
                cmd.params[3]
            } else {
                0.0
            },
            motor_count: param_to_u8(cmd.params[4]),
            test_order: param_to_u8(cmd.params[5]),
        }),
        MAV_CMD_PREFLIGHT_CALIBRATION => {
            let p5 = param_to_u8(cmd.params[4]);
            Some(V04Command::PreflightCalibration {
                gyro: param_to_u8(cmd.params[0]) == 1,
                mag: param_to_u8(cmd.params[1]) == 1,
                baro: param_to_u8(cmd.params[2]) == 1,
                accel_6pt: p5 == 1,
                accel_simple: p5 == 2 || p5 == 4,
            })
        }
        MAV_CMD_ACCELCAL_VEHICLE_POS => Some(V04Command::AccelCalVehiclePos {
            pos: param_to_u8(cmd.params[0]),
        }),
        MAV_CMD_DO_START_MAG_CAL => Some(V04Command::StartMagCal {
            mag_mask: param_to_u8(cmd.params[0]),
            retry_on_fail: cmd.params[1].is_finite() && cmd.params[1] >= 0.5,
            autosave: cmd.params[2].is_finite() && cmd.params[2] >= 0.5,
        }),
        MAV_CMD_DO_ACCEPT_MAG_CAL => Some(V04Command::AcceptMagCal {
            mag_mask: param_to_u8(cmd.params[0]),
        }),
        MAV_CMD_DO_CANCEL_MAG_CAL => Some(V04Command::CancelMagCal {
            mag_mask: param_to_u8(cmd.params[0]),
        }),
        _ => None,
    }
}
