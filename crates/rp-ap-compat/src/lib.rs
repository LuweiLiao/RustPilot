#![no_std]
#![forbid(unsafe_code)]

//! ArduPilot 外部生态兼容层（纯 `no_std`，零堆分配）：
//! 1. 标准 MAVLink v2 封包/解包（含 X.25 CRC-16/MCRF4XX、CRC_EXTRA 与尾零截断）
//! 2. 扩展 MAVLink v2 遥测/命令/文件传输（`SYS_STATUS` / `SCALED_IMU` / `SCALED_PRESSURE` /
//!    `SERVO_OUTPUT_RAW` / `STATUSTEXT` / `COMMAND_LONG` / `COMMAND_ACK` / `FILE_TRANSFER_PROTOCOL`）
//! 3. 完整 ArduPilot/QGC 地面站协议扩展（`mavlink_gcs`：`AUTOPILOT_VERSION` / `GLOBAL_POSITION_INT` /
//!    `VFR_HUD` / `GPS_RAW_INT` / `RC_CHANNELS` / `EKF_STATUS_REPORT` / `SET_MODE` /
//!    `PARAM_REQUEST_READ` / Mission v2 INT 航点协议）
//! 4. 纯 `no_std` MAVFTP 服务端状态机（`mavftp`）
//! 5. 纯 `no_std` MSP DisplayPort OSD 渲染器（`osd`：兼容 DJI O3 / Walksnail / HDZero）
//! 6. 原生 ArduPilot DataFlash `.bin` 自描述黑匣子编码器（`FMT`/`PARM`/`ATT`/`IMU`/`RCOU`/`BARO`/`MAG`/`MSG`/`GPS`/`MODE`/`EV`/`VIBE`/`XKF1`）

pub mod dataflash;
pub mod mavftp;
pub mod mavlink_ardupilot;
pub mod mavlink_common;
pub mod mavlink_ext;
pub mod mavlink_gcs;
pub mod mavlink_services;
pub mod osd;
pub mod telemetry;

use rp_params::{CoreParams, ParamMeta};
use rp_vehicles::{to_ardupilot_custom_mode, FlightMode, VehicleClass};

// 向后兼容重导出全部 DataFlash 常量与函数
pub use dataflash::{
    df_encode_att, df_encode_baro, df_encode_ev, df_encode_fmt, df_encode_fmt_spec, df_encode_gps,
    df_encode_imu, df_encode_mag, df_encode_mode, df_encode_msg, df_encode_parm, df_encode_rcou,
    df_encode_vibe, df_encode_xkf1, df_format_char_size, df_format_total_len, DfFmtSpec,
    DF_EV_ARMED, DF_EV_AUTO_ARMED, DF_EV_DISARMED, DF_EV_EKF_ALT_RESET, DF_EV_LAND_COMPLETE,
    DF_EV_LAND_COMPLETE_MAYBE, DF_EV_NOT_LANDED, DF_EV_SET_HOME, DF_HEAD1, DF_HEAD2, DF_LEN_ATT,
    DF_LEN_BARO, DF_LEN_EV, DF_LEN_FMT, DF_LEN_GPS, DF_LEN_IMU, DF_LEN_MAG, DF_LEN_MODE,
    DF_LEN_MSG, DF_LEN_PARM, DF_LEN_RCOU, DF_LEN_VIBE, DF_LEN_XKF1, DF_MSG_ATT, DF_MSG_BARO,
    DF_MSG_EV, DF_MSG_FMT, DF_MSG_GPS, DF_MSG_IMU, DF_MSG_MAG, DF_MSG_MODE, DF_MSG_MSG,
    DF_MSG_PARM, DF_MSG_RCOU, DF_MSG_VIBE, DF_MSG_XKF1, DF_STANDARD_FMTS,
};

// 重导出完整 GCS MAVLink v2 协议扩展与 MSP DisplayPort OSD 渲染器
pub use mavlink_gcs::{
    decode_autopilot_version, decode_ekf_status_report, decode_gcs_mavlink_v2,
    decode_global_position_int, decode_gps_raw_int, decode_mission_ack, decode_mission_clear_all,
    decode_mission_count, decode_mission_current, decode_mission_item_int,
    decode_mission_request_int, decode_mission_request_list, decode_param_request_read,
    decode_rc_channels, decode_set_mode, decode_vfr_hud, encode_autopilot_version,
    encode_ekf_status_report, encode_global_position_int, encode_gps_raw_int, encode_mission_ack,
    encode_mission_clear_all, encode_mission_count, encode_mission_current,
    encode_mission_item_int, encode_mission_request_int, encode_mission_request_list,
    encode_param_request_read, encode_rc_channels, encode_set_mode, encode_vfr_hud,
    AutopilotVersion, EkfStatusReport, GcsInboundFrame, GlobalPositionInt, GpsRawInt, MissionAck,
    MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt, MissionRequestList,
    ParamRequestRead, RcChannels, SetMode, VfrHud, CRC_EXTRA_AUTOPILOT_VERSION,
    CRC_EXTRA_EKF_STATUS_REPORT, CRC_EXTRA_GLOBAL_POSITION_INT, CRC_EXTRA_GPS_RAW_INT,
    CRC_EXTRA_MISSION_ACK, CRC_EXTRA_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_COUNT,
    CRC_EXTRA_MISSION_CURRENT, CRC_EXTRA_MISSION_ITEM_INT, CRC_EXTRA_MISSION_REQUEST_INT,
    CRC_EXTRA_MISSION_REQUEST_LIST, CRC_EXTRA_PARAM_REQUEST_READ, CRC_EXTRA_RC_CHANNELS,
    CRC_EXTRA_SET_MODE, CRC_EXTRA_VFR_HUD, EKF_ATTITUDE, EKF_CONST_POS_MODE, EKF_POS_HORIZ_ABS,
    EKF_POS_HORIZ_REL, EKF_POS_VERT_ABS, EKF_POS_VERT_AGL, EKF_PRED_POS_HORIZ_ABS,
    EKF_PRED_POS_HORIZ_REL, EKF_UNINITIALIZED, EKF_VELOCITY_HORIZ, EKF_VELOCITY_VERT,
    GPS_FIX_TYPE_2D_FIX, GPS_FIX_TYPE_3D_FIX, GPS_FIX_TYPE_DGPS, GPS_FIX_TYPE_NO_FIX,
    GPS_FIX_TYPE_NO_GPS, GPS_FIX_TYPE_RTK_FIXED, GPS_FIX_TYPE_RTK_FLOAT, MAV_MISSION_ACCEPTED,
    MAV_MISSION_DENIED, MAV_MISSION_ERROR, MAV_MISSION_INVALID, MAV_MISSION_INVALID_SEQUENCE,
    MAV_MISSION_NO_SPACE, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_ALL,
    MAV_MISSION_TYPE_FENCE, MAV_MISSION_TYPE_MISSION, MAV_MISSION_TYPE_RALLY,
    MAV_MISSION_UNSUPPORTED, MAV_MISSION_UNSUPPORTED_FRAME, MAV_PROTOCOL_CAPABILITY_COMMAND_INT,
    MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION, MAV_PROTOCOL_CAPABILITY_FTP,
    MAV_PROTOCOL_CAPABILITY_MAVLINK2, MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT,
    MAV_PROTOCOL_CAPABILITY_MISSION_INT, MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE,
    MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT, MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET,
    MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT,
    MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED, MAV_PROTOCOL_CAPABILITY_TERRAIN,
    MSG_ID_AUTOPILOT_VERSION, MSG_ID_EKF_STATUS_REPORT, MSG_ID_GLOBAL_POSITION_INT,
    MSG_ID_GPS_RAW_INT, MSG_ID_MISSION_ACK, MSG_ID_MISSION_CLEAR_ALL, MSG_ID_MISSION_COUNT,
    MSG_ID_MISSION_CURRENT, MSG_ID_MISSION_ITEM_INT, MSG_ID_MISSION_REQUEST_INT,
    MSG_ID_MISSION_REQUEST_LIST, MSG_ID_PARAM_REQUEST_READ, MSG_ID_RC_CHANNELS, MSG_ID_SET_MODE,
    MSG_ID_VFR_HUD, RUSTPILOT_CAPABILITIES,
};

pub use mavlink_common::{
    decode_command_int, decode_common_inbound, decode_mission_item_legacy, decode_mission_request,
    decode_mission_set_current, decode_set_attitude_target, decode_set_position_target_global_int,
    decode_set_position_target_local_ned, CommandInt, CommonInbound, MissionItemLegacy,
    MissionRequest, MissionSetCurrent, SetAttitudeTarget, SetPositionTargetGlobalInt,
    SetPositionTargetLocalNed, CRC_EXTRA_COMMAND_INT, CRC_EXTRA_MISSION_ITEM,
    CRC_EXTRA_MISSION_REQUEST, CRC_EXTRA_MISSION_SET_CURRENT, CRC_EXTRA_SET_ATTITUDE_TARGET,
    CRC_EXTRA_SET_POSITION_TARGET_GLOBAL_INT, CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED,
    MSG_ID_COMMAND_INT, MSG_ID_MISSION_ITEM, MSG_ID_MISSION_REQUEST, MSG_ID_MISSION_SET_CURRENT,
    MSG_ID_SET_ATTITUDE_TARGET, MSG_ID_SET_POSITION_TARGET_GLOBAL_INT,
    MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
};
pub use mavlink_services::{
    decode_adsb_vehicle, decode_distance_sensor, decode_landing_target, decode_obstacle_distance,
    decode_service_inbound, decode_terrain_data, AdsbVehicleMsg, DistanceSensorMsg,
    LandingTargetMsg, ObstacleDistanceMsg, ServiceInbound, TerrainDataMsg, CRC_EXTRA_ADSB_VEHICLE,
    CRC_EXTRA_DISTANCE_SENSOR, CRC_EXTRA_LANDING_TARGET, CRC_EXTRA_OBSTACLE_DISTANCE,
    CRC_EXTRA_TERRAIN_DATA, MSG_ID_ADSB_VEHICLE, MSG_ID_DISTANCE_SENSOR, MSG_ID_LANDING_TARGET,
    MSG_ID_OBSTACLE_DISTANCE, MSG_ID_TERRAIN_DATA,
};

pub use osd::{
    encode_dp_clear_screen, encode_dp_draw_screen, encode_dp_heartbeat, encode_dp_options,
    encode_dp_release, encode_dp_write_string, encode_msp_v1_frame, msp_v1_checksum,
    render_displayport_frame, OsdCanvas, OsdTelemetry, DP_ATTR_BLINK, DP_ATTR_NORMAL,
    DP_OPTION_HD_30X16, DP_OPTION_HD_50X18, DP_OPTION_HD_60X22, DP_OPTION_SD_30X16,
    DP_SUBCMD_CLEAR_SCREEN, DP_SUBCMD_DRAW_SCREEN, DP_SUBCMD_HEARTBEAT, DP_SUBCMD_OPTIONS,
    DP_SUBCMD_RELEASE, DP_SUBCMD_WRITE_STRING, MSP_DISPLAYPORT, MSP_V1_HEADER, OSD_DEFAULT_COLS,
    OSD_DEFAULT_ROWS,
};

// 重导出扩展 MAVLink v2 常用项
pub use mavlink_ext::{
    decode_command_long, decode_file_transfer_protocol, decode_mavlink_v2_frame,
    encode_command_ack, encode_command_ack_targeted, encode_command_long,
    encode_file_transfer_protocol, encode_scaled_imu, encode_scaled_pressure,
    encode_servo_output_raw, encode_statustext, encode_sys_status, CommandLong,
    FileTransferProtocol, InboundMavFrame, ParsedCommandLong, RebootAction, ScaledImu, SysStatus,
    CRC_EXTRA_COMMAND_ACK, CRC_EXTRA_COMMAND_LONG, CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
    CRC_EXTRA_SCALED_IMU, CRC_EXTRA_SCALED_PRESSURE, CRC_EXTRA_SERVO_OUTPUT_RAW,
    CRC_EXTRA_STATUSTEXT, CRC_EXTRA_SYS_STATUS, MAV_CMD_COMPONENT_ARM_DISARM,
    MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_ACCEPTED,
    MAV_RESULT_CANCELLED, MAV_RESULT_DENIED, MAV_RESULT_FAILED, MAV_RESULT_IN_PROGRESS,
    MAV_RESULT_TEMPORARILY_REJECTED, MAV_RESULT_UNSUPPORTED, MAV_SEVERITY_ALERT,
    MAV_SEVERITY_CRITICAL, MAV_SEVERITY_DEBUG, MAV_SEVERITY_EMERGENCY, MAV_SEVERITY_ERROR,
    MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE, MAV_SEVERITY_WARNING, MAV_SYS_STATUS_PREARM_CHECK,
    MAV_SYS_STATUS_SENSOR_3D_ACCEL, MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_AHRS,
    MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_BATTERY, MAV_SYS_STATUS_SENSOR_GPS, MAV_SYS_STATUS_SENSOR_LOGGING,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS, MAV_SYS_STATUS_SENSOR_RC_RECEIVER,
    MAV_SYS_STATUS_SENSOR_YAW_POSITION, MSG_ID_COMMAND_ACK, MSG_ID_COMMAND_LONG,
    MSG_ID_FILE_TRANSFER_PROTOCOL, MSG_ID_SCALED_IMU, MSG_ID_SCALED_PRESSURE,
    MSG_ID_SERVO_OUTPUT_RAW, MSG_ID_STATUSTEXT, MSG_ID_SYS_STATUS,
};

// ============================================================================
// 1. MAVLink v2 精简纯 no_std 编解码器（严格符合 MAVLink v2 线缆规范）
// ============================================================================

pub const MAVLINK_V2_STX: u8 = 0xFD;
pub const MAV_AUTOPILOT_ARDUPILOTMEGA: u8 = 3;
pub const MAV_PARAM_TYPE_REAL32: u8 = 9;

pub const MSG_ID_HEARTBEAT: u32 = 0;
pub const MSG_ID_PARAM_REQUEST_LIST: u32 = 21;
pub const MSG_ID_PARAM_VALUE: u32 = 22;
pub const MSG_ID_PARAM_SET: u32 = 23;
pub const MSG_ID_ATTITUDE: u32 = 30;

pub const CRC_EXTRA_HEARTBEAT: u8 = 50;
pub const CRC_EXTRA_PARAM_REQUEST_LIST: u8 = 159;
pub const CRC_EXTRA_PARAM_VALUE: u8 = 220;
pub const CRC_EXTRA_PARAM_SET: u8 = 168;
pub const CRC_EXTRA_ATTITUDE: u8 = 39;

/// MAVLink X.25 CRC-16/MCRF4XX 增量更新
#[inline(always)]
pub fn mavlink_crc_accumulate(byte: u8, mut crc: u16) -> u16 {
    let mut tmp = byte ^ (crc as u8);
    tmp ^= tmp << 4;
    crc = (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4);
    crc
}

pub fn mavlink_crc_bytes(bytes: &[u8], crc_extra: u8) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in bytes {
        crc = mavlink_crc_accumulate(b, crc);
    }
    mavlink_crc_accumulate(crc_extra, crc)
}

/// 将给定载荷封装为标准 MAVLink v2 字节帧（含尾零截断与 X.25 校验）
pub fn encode_mavlink_v2(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    msg_id: u32,
    crc_extra: u8,
    payload: &[u8],
    out: &mut [u8],
) -> Option<usize> {
    // MAVLink v2 规则：截断尾部 0x00（至少保留 1 字节）
    let mut len = payload.len();
    while len > 1 && payload[len - 1] == 0 {
        len -= 1;
    }
    let total = 10 + len + 2;
    if out.len() < total || len > 255 {
        return None;
    }
    out[0] = MAVLINK_V2_STX;
    out[1] = len as u8;
    out[2] = 0; // incompat_flags
    out[3] = 0; // compat_flags
    out[4] = seq;
    out[5] = sys_id;
    out[6] = comp_id;
    out[7] = (msg_id & 0xFF) as u8;
    out[8] = ((msg_id >> 8) & 0xFF) as u8;
    out[9] = ((msg_id >> 16) & 0xFF) as u8;
    out[10..10 + len].copy_from_slice(&payload[..len]);

    let crc = mavlink_crc_bytes(&out[1..10 + len], crc_extra);
    out[10 + len] = (crc & 0xFF) as u8;
    out[10 + len + 1] = (crc >> 8) as u8;
    Some(total)
}

pub const MAV_STATE_CALIBRATING: u8 = 2;
pub const MAV_STATE_STANDBY: u8 = 3;
pub const MAV_STATE_ACTIVE: u8 = 4;

/// 编码 ArduPilot 兼容 `HEARTBEAT`（Mission Planner / QGC 首包握手核心）
pub fn encode_heartbeat(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    vehicle: VehicleClass,
    mode: FlightMode,
    armed: bool,
    out: &mut [u8],
) -> Option<usize> {
    let sys_state = if armed {
        MAV_STATE_ACTIVE
    } else {
        MAV_STATE_STANDBY
    };
    encode_heartbeat_with_state(sys_id, comp_id, seq, vehicle, mode, armed, sys_state, out)
}

/// 编码带显式 `MAV_STATE_*` 的 ArduPilot 兼容 `HEARTBEAT`（支持标定态 `MAV_STATE_CALIBRATING`）
#[allow(clippy::too_many_arguments)]
pub fn encode_heartbeat_with_state(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    vehicle: VehicleClass,
    mode: FlightMode,
    armed: bool,
    system_status: u8,
    out: &mut [u8],
) -> Option<usize> {
    let custom_mode = to_ardupilot_custom_mode(vehicle, mode);
    // CUSTOM(0x01) | GUIDED(0x08) | STABILIZE(0x10) | MANUAL(0x40) = 0x59 (ArduCopter 标准)
    let mut base_mode = 0x01u8 | 0x08 | 0x10 | 0x40;
    if armed {
        base_mode |= 0x80; // MAV_MODE_FLAG_SAFETY_ARMED (0xD9)
    }
    let mut payload = [0u8; 9];
    payload[0..4].copy_from_slice(&custom_mode.to_le_bytes());
    payload[4] = vehicle.mav_type();
    payload[5] = MAV_AUTOPILOT_ARDUPILOTMEGA;
    payload[6] = base_mode;
    payload[7] = system_status;
    payload[8] = 3; // mavlink_version
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_HEARTBEAT,
        CRC_EXTRA_HEARTBEAT,
        &payload,
        out,
    )
}

/// 编码 `ATTITUDE`（msg_id = 30）
#[allow(clippy::too_many_arguments)]
pub fn encode_attitude(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_boot_ms: u32,
    roll: f32,
    pitch: f32,
    yaw: f32,
    rollspeed: f32,
    pitchspeed: f32,
    yawspeed: f32,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 28];
    payload[0..4].copy_from_slice(&time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&roll.to_le_bytes());
    payload[8..12].copy_from_slice(&pitch.to_le_bytes());
    payload[12..16].copy_from_slice(&yaw.to_le_bytes());
    payload[16..20].copy_from_slice(&rollspeed.to_le_bytes());
    payload[20..24].copy_from_slice(&pitchspeed.to_le_bytes());
    payload[24..28].copy_from_slice(&yawspeed.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_ATTITUDE,
        CRC_EXTRA_ATTITUDE,
        &payload,
        out,
    )
}

/// 编码 `PARAM_VALUE`（msg_id = 22），自动输出 ArduPilot 兼容名称与数值
pub fn encode_param_value(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    params: &CoreParams,
    index: usize,
    out: &mut [u8],
) -> Option<usize> {
    let (meta, ap_val) = params.get_ap_by_index(index)?;
    encode_param_value_raw(
        sys_id,
        comp_id,
        seq,
        meta,
        ap_val,
        CoreParams::param_count(),
        index,
        out,
    )
}

/// 编码任意参数目录条目。
///
/// `PARAM_VALUE` 的线缆格式只关心名称、值、总数和索引。扩展参数因此可以
/// 和核心 `CoreParams` 使用同一套 MAVLink 编码，而不会复制一份协议实现。
#[allow(clippy::too_many_arguments)]
pub fn encode_param_value_raw(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    meta: &ParamMeta,
    ap_val: f32,
    total_count: usize,
    index: usize,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 25];
    payload[0..4].copy_from_slice(&ap_val.to_le_bytes());
    payload[4..6].copy_from_slice(&(total_count as u16).to_le_bytes());
    payload[6..8].copy_from_slice(&(index as u16).to_le_bytes());
    let name_bytes = meta.ap_name.as_bytes();
    let copy_len = name_bytes.len().min(16);
    payload[8..8 + copy_len].copy_from_slice(&name_bytes[..copy_len]);
    payload[24] = MAV_PARAM_TYPE_REAL32;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_PARAM_VALUE,
        CRC_EXTRA_PARAM_VALUE,
        &payload,
        out,
    )
}

/// 解析入站 MAVLink v2 关键地面站请求（PARAM_REQUEST_LIST / PARAM_SET）
///
/// 保持原有枚举变体稳定以向后兼容 `rp-sim` 与旧版板级入口；
/// 如需同时解析 `COMMAND_LONG` 与 `FILE_TRANSFER_PROTOCOL`，请使用 [`decode_mavlink_v2_frame`]。
#[derive(Copy, Clone, Debug)]
pub enum InboundMavCommand {
    ParamRequestList,
    ParamSet {
        name_buf: [u8; 16],
        name_len: usize,
        value: f32,
    },
}

pub fn decode_mavlink_v2_command(frame: &[u8]) -> Option<InboundMavCommand> {
    if frame.len() < 12 || frame[0] != MAVLINK_V2_STX {
        return None;
    }
    let len = frame[1] as usize;
    if frame.len() < 12 + len {
        return None;
    }
    let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
    let rx_crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
    let payload = &frame[10..10 + len];

    match msg_id {
        MSG_ID_PARAM_REQUEST_LIST => {
            if mavlink_crc_bytes(&frame[1..10 + len], CRC_EXTRA_PARAM_REQUEST_LIST) != rx_crc {
                return None;
            }
            Some(InboundMavCommand::ParamRequestList)
        }
        MSG_ID_PARAM_SET => {
            if mavlink_crc_bytes(&frame[1..10 + len], CRC_EXTRA_PARAM_SET) != rx_crc {
                return None;
            }
            // 解码并补齐被 MAVLink v2 尾零截断的 23 字节载荷
            let mut full = [0u8; 23];
            let cpy = len.min(23);
            full[..cpy].copy_from_slice(&payload[..cpy]);
            let value = f32::from_le_bytes([full[0], full[1], full[2], full[3]]);
            let mut name_buf = [0u8; 16];
            name_buf.copy_from_slice(&full[6..22]);
            let name_len = name_buf.iter().position(|&b| b == 0).unwrap_or(16);
            Some(InboundMavCommand::ParamSet {
                name_buf,
                name_len,
                value,
            })
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
