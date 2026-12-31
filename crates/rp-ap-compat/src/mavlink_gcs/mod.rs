//! 完整 ArduPilot / QGC 地面站 MAVLink v2 协议扩展（纯 `no_std`，零堆分配）。
//!
//! 严格对齐官方 MAVLink `common.xml` / `ardupilotmega.xml` 线缆字段排序
//! （按基础字段类型宽度降序，v2 扩展字段置于基础载荷之后）、载荷字节长度、
//! MAVLink v2 尾零截断与 `CRC_EXTRA`：
//! - 遥测与握手：`AUTOPILOT_VERSION` (148)、`GLOBAL_POSITION_INT` (33)、`VFR_HUD` (74)、
//!   `GPS_RAW_INT` (24)、`RC_CHANNELS` (65)、`POWER_STATUS` (125)、`MAG_CAL_PROGRESS` (191)、
//!   `MAG_CAL_REPORT` (192)、`EKF_STATUS_REPORT` (193)
//! - 模式与单参数读取：`SET_MODE` (11)、`PARAM_REQUEST_READ` (20)
//! - 航点任务协议 v2 INT：`MISSION_CURRENT` (42)、`MISSION_REQUEST_LIST` (43)、
//!   `MISSION_COUNT` (44)、`MISSION_CLEAR_ALL` (45)、`MISSION_ACK` (47)、
//!   `MISSION_REQUEST_INT` (51)、`MISSION_ITEM_INT` (73)
//! - v0.4 校准与电机测试高层指令：`V04Command` / `parse_v04_command`（`DO_MOTOR_TEST` 209、
//!   `PREFLIGHT_CALIBRATION` 241、`DO_START/ACCEPT/CANCEL_MAG_CAL` 42424..42426、
//!   `ACCELCAL_VEHICLE_POS` 42429）

mod decode;
mod decode_mission;
mod decode_telemetry;
mod encode_control;
mod encode_mission;
mod encode_telemetry;
mod inbound;
#[cfg(test)]
mod tests;
mod types;

pub use decode::{decode_gcs_mavlink_v2, parse_v04_command};
pub use decode_mission::{
    decode_mission_ack, decode_mission_clear_all, decode_mission_count, decode_mission_current,
    decode_mission_item_int, decode_mission_request_int, decode_mission_request_list,
};
pub use decode_telemetry::{
    decode_autopilot_version, decode_ekf_status_report, decode_global_position_int,
    decode_gps_raw_int, decode_mag_cal_progress, decode_mag_cal_report, decode_param_request_read,
    decode_power_status, decode_rc_channels, decode_set_mode, decode_vfr_hud,
};
pub use encode_control::{encode_param_request_read, encode_set_mode};
pub use encode_mission::{
    encode_mission_ack, encode_mission_clear_all, encode_mission_count, encode_mission_current,
    encode_mission_item_int, encode_mission_request_int, encode_mission_request_list,
};
pub use encode_telemetry::{
    encode_autopilot_version, encode_ekf_status_report, encode_global_position_int,
    encode_gps_raw_int, encode_mag_cal_progress, encode_mag_cal_report, encode_power_status,
    encode_rc_channels, encode_vfr_hud,
};
pub use inbound::{GcsInboundFrame, V04Command};
pub use types::{
    AutopilotVersion, EkfStatusReport, GlobalPositionInt, GpsRawInt, MagCalProgress, MagCalReport,
    MissionAck, MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt,
    MissionRequestList, ParamRequestRead, PowerStatus, RcChannels, SetMode, VfrHud,
};

// 官方 MAVLink 消息 ID 与 CRC_EXTRA 常量
pub const MSG_ID_SET_MODE: u32 = 11;

pub const MSG_ID_PARAM_REQUEST_READ: u32 = 20;

pub const MSG_ID_GPS_RAW_INT: u32 = 24;

pub const MSG_ID_GLOBAL_POSITION_INT: u32 = 33;

pub const MSG_ID_MISSION_CURRENT: u32 = 42;

pub const MSG_ID_MISSION_REQUEST_LIST: u32 = 43;

pub const MSG_ID_MISSION_COUNT: u32 = 44;

pub const MSG_ID_MISSION_CLEAR_ALL: u32 = 45;

pub const MSG_ID_MISSION_ACK: u32 = 47;

pub const MSG_ID_MISSION_REQUEST_INT: u32 = 51;

pub const MSG_ID_RC_CHANNELS: u32 = 65;

pub const MSG_ID_MISSION_ITEM_INT: u32 = 73;

pub const MSG_ID_VFR_HUD: u32 = 74;

pub const MSG_ID_POWER_STATUS: u32 = 125;

pub const MSG_ID_AUTOPILOT_VERSION: u32 = 148;

pub const MSG_ID_MAG_CAL_PROGRESS: u32 = 191;

pub const MSG_ID_MAG_CAL_REPORT: u32 = 192;

pub const MSG_ID_EKF_STATUS_REPORT: u32 = 193;

pub const CRC_EXTRA_SET_MODE: u8 = 89;

pub const CRC_EXTRA_PARAM_REQUEST_READ: u8 = 214;

pub const CRC_EXTRA_GPS_RAW_INT: u8 = 24;

pub const CRC_EXTRA_GLOBAL_POSITION_INT: u8 = 104;

pub const CRC_EXTRA_MISSION_CURRENT: u8 = 28;

pub const CRC_EXTRA_MISSION_REQUEST_LIST: u8 = 132;

pub const CRC_EXTRA_MISSION_COUNT: u8 = 221;

pub const CRC_EXTRA_MISSION_CLEAR_ALL: u8 = 232;

pub const CRC_EXTRA_MISSION_ACK: u8 = 153;

pub const CRC_EXTRA_MISSION_REQUEST_INT: u8 = 196;

pub const CRC_EXTRA_RC_CHANNELS: u8 = 118;

pub const CRC_EXTRA_MISSION_ITEM_INT: u8 = 38;

pub const CRC_EXTRA_VFR_HUD: u8 = 20;

pub const CRC_EXTRA_POWER_STATUS: u8 = 203;

pub const CRC_EXTRA_AUTOPILOT_VERSION: u8 = 178;

pub const CRC_EXTRA_MAG_CAL_PROGRESS: u8 = 92;

pub const CRC_EXTRA_MAG_CAL_REPORT: u8 = 36;

pub const CRC_EXTRA_EKF_STATUS_REPORT: u8 = 71;

// v0.4 校准与电机测试 MAV_CMD 常量
pub const MAV_CMD_DO_MOTOR_TEST: u16 = 209;

pub const MAV_CMD_PREFLIGHT_CALIBRATION: u16 = 241;

pub const MAV_CMD_DO_START_MAG_CAL: u16 = 42424;

pub const MAV_CMD_DO_ACCEPT_MAG_CAL: u16 = 42425;

pub const MAV_CMD_DO_CANCEL_MAG_CAL: u16 = 42426;

pub const MAV_CMD_ACCELCAL_VEHICLE_POS: u16 = 42429;

// 官方枚举位掩码常量（Capabilities / EKF / Mission / GPS Fix）
pub const MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT: u64 = 1 << 0;

pub const MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT: u64 = 1 << 1;

pub const MAV_PROTOCOL_CAPABILITY_MISSION_INT: u64 = 1 << 2;

pub const MAV_PROTOCOL_CAPABILITY_COMMAND_INT: u64 = 1 << 3;

pub const MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE: u64 = 1 << 4;

pub const MAV_PROTOCOL_CAPABILITY_FTP: u64 = 1 << 5;

pub const MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET: u64 = 1 << 6;

pub const MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED: u64 = 1 << 7;

pub const MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT: u64 = 1 << 8;

pub const MAV_PROTOCOL_CAPABILITY_TERRAIN: u64 = 1 << 9;

pub const MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION: u64 = 1 << 12;

pub const MAV_PROTOCOL_CAPABILITY_MAVLINK2: u64 = 1 << 13;

/// RustPilot 默认通告的飞控协议能力位掩码
pub const RUSTPILOT_CAPABILITIES: u64 = MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT
    | MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
    | MAV_PROTOCOL_CAPABILITY_MISSION_INT
    | MAV_PROTOCOL_CAPABILITY_COMMAND_INT
    | MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET
    | MAV_PROTOCOL_CAPABILITY_FTP
    | MAV_PROTOCOL_CAPABILITY_COMPASS_CALIBRATION
    | MAV_PROTOCOL_CAPABILITY_MAVLINK2;

pub const EKF_ATTITUDE: u16 = 1 << 0;

pub const EKF_VELOCITY_HORIZ: u16 = 1 << 1;

pub const EKF_VELOCITY_VERT: u16 = 1 << 2;

pub const EKF_POS_HORIZ_REL: u16 = 1 << 3;

pub const EKF_POS_HORIZ_ABS: u16 = 1 << 4;

pub const EKF_POS_VERT_ABS: u16 = 1 << 5;

pub const EKF_POS_VERT_AGL: u16 = 1 << 6;

pub const EKF_CONST_POS_MODE: u16 = 1 << 7;

pub const EKF_PRED_POS_HORIZ_REL: u16 = 1 << 8;

pub const EKF_PRED_POS_HORIZ_ABS: u16 = 1 << 9;

pub const EKF_UNINITIALIZED: u16 = 1 << 10;

pub const MAV_MISSION_TYPE_MISSION: u8 = 0;

pub const MAV_MISSION_TYPE_FENCE: u8 = 1;

pub const MAV_MISSION_TYPE_RALLY: u8 = 2;

pub const MAV_MISSION_TYPE_ALL: u8 = 255;

pub const MAV_MISSION_ACCEPTED: u8 = 0;

pub const MAV_MISSION_ERROR: u8 = 1;

pub const MAV_MISSION_UNSUPPORTED_FRAME: u8 = 2;

pub const MAV_MISSION_UNSUPPORTED: u8 = 3;

pub const MAV_MISSION_NO_SPACE: u8 = 4;

pub const MAV_MISSION_INVALID: u8 = 5;

pub const MAV_MISSION_INVALID_SEQUENCE: u8 = 13;

pub const MAV_MISSION_DENIED: u8 = 14;

pub const MAV_MISSION_OPERATION_CANCELLED: u8 = 15;

pub const GPS_FIX_TYPE_NO_GPS: u8 = 0;

pub const GPS_FIX_TYPE_NO_FIX: u8 = 1;

pub const GPS_FIX_TYPE_2D_FIX: u8 = 2;

pub const GPS_FIX_TYPE_3D_FIX: u8 = 3;

pub const GPS_FIX_TYPE_DGPS: u8 = 4;

pub const GPS_FIX_TYPE_RTK_FLOAT: u8 = 5;

pub const GPS_FIX_TYPE_RTK_FIXED: u8 = 6;

pub const MAV_POWER_STATUS_BRICK_VALID: u16 = 1 << 0;

pub const MAV_POWER_STATUS_SERVO_VALID: u16 = 1 << 1;

pub const MAV_POWER_STATUS_USB_CONNECTED: u16 = 1 << 2;

pub const MAV_POWER_STATUS_PERIPH_OVERCURRENT: u16 = 1 << 3;

pub const MAV_POWER_STATUS_PERIPH_HIPOWER_OVERCURRENT: u16 = 1 << 4;

pub const MAV_POWER_STATUS_CHANGED: u16 = 1 << 5;

pub const MAG_CAL_NOT_STARTED: u8 = 0;

pub const MAG_CAL_WAITING_TO_START: u8 = 1;

pub const MAG_CAL_RUNNING_STEP_ONE: u8 = 2;

pub const MAG_CAL_RUNNING_STEP_TWO: u8 = 3;

pub const MAG_CAL_SUCCESS: u8 = 4;

pub const MAG_CAL_FAILED: u8 = 5;

pub const MAG_CAL_BAD_ORIENTATION: u8 = 6;

pub const MAG_CAL_BAD_RADIUS: u8 = 7;

pub const MOTOR_TEST_THROTTLE_PERCENT: u8 = 0;

pub const MOTOR_TEST_THROTTLE_PWM: u8 = 1;

pub const MOTOR_TEST_THROTTLE_PILOT: u8 = 2;

pub const MOTOR_TEST_COMPASS_CAL: u8 = 3;

pub const MOTOR_TEST_ORDER_DEFAULT: u8 = 0;

pub const MOTOR_TEST_ORDER_SEQUENCE: u8 = 1;

pub const MOTOR_TEST_ORDER_BOARD: u8 = 2;

pub const ACCELCAL_VEHICLE_POS_LEVEL: u8 = 1;

pub const ACCELCAL_VEHICLE_POS_LEFT: u8 = 2;

pub const ACCELCAL_VEHICLE_POS_RIGHT: u8 = 3;

pub const ACCELCAL_VEHICLE_POS_NOSEDOWN: u8 = 4;

pub const ACCELCAL_VEHICLE_POS_NOSEUP: u8 = 5;

pub const ACCELCAL_VEHICLE_POS_BACK: u8 = 6;
