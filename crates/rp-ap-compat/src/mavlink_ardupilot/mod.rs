//! ArduPilot 全量常用 MAVLink v2 遥测与握手消息扩展（纯 `no_std`，零堆分配）。
//!
//! 补齐 Mission Planner / QGroundControl / MAVProxy 在连接 ArduPilot 飞控时
//! 标准读取与展示的全部核心消息（严格对齐 `common.xml` & `ardupilotmega.xml` 线缆排序与 `CRC_EXTRA`）：
//! - `SYSTEM_TIME` (2), `RAW_IMU` (27), `LOCAL_POSITION_NED` (32), `NAV_CONTROLLER_OUTPUT` (62)
//! - `REQUEST_DATA_STREAM` (66, 入站), `RC_CHANNELS_OVERRIDE` (70, 入站)
//! - `SCALED_IMU2` (116), `SCALED_IMU3` (129), `SCALED_PRESSURE2` (137)
//! - `BATTERY_STATUS` (147), `MEMINFO` (152), `AHRS` (163), `HWSTATUS` (165), `AHRS2` (178)
//! - `VIBRATION` (241), `HOME_POSITION` (242), `PROTOCOL_VERSION` (300)

mod decode;
mod encode_nav;
mod encode_sensors;
mod encode_system;
#[cfg(test)]
mod tests;
mod types;

pub use decode::{
    decode_log_request_data, decode_log_request_list, decode_rc_channels_override,
    decode_request_data_stream, decode_set_gps_global_origin, decode_timesync,
    unpack_mavlink_v1_or_v2,
};
pub use encode_nav::{
    encode_attitude_target, encode_gps_global_origin, encode_home_position,
    encode_local_position_ned, encode_nav_controller_output,
};
pub use encode_sensors::{
    encode_ahrs, encode_ahrs2, encode_battery_status, encode_hwstatus, encode_meminfo,
    encode_raw_imu, encode_scaled_imu2, encode_scaled_imu3, encode_scaled_pressure2,
    encode_sensor_offsets, encode_vibration,
};
pub use encode_system::{
    encode_log_data, encode_log_entry, encode_protocol_version, encode_system_time, encode_timesync,
};
pub use types::{
    Ahrs2Status, AhrsStatus, AttitudeTargetMsg, LocalPositionNed, LogEntryMsg, LogRequestData,
    LogRequestList, MavBatteryStatus, MavHomePosition, NavControllerOutput, RawImu,
    RcChannelsOverride, RequestDataStream, SensorOffsets, SetGpsGlobalOrigin, TimesyncMsg,
    VibrationReport,
};

pub const MAVLINK_V1_STX: u8 = 0xFE;

// 官方 MAVLink 消息 ID 与 CRC_EXTRA（均由单测按 XML 字段表自动复算校验）
pub const MSG_ID_SYSTEM_TIME: u32 = 2;

pub const MSG_ID_RAW_IMU: u32 = 27;

pub const MSG_ID_LOCAL_POSITION_NED: u32 = 32;

pub const MSG_ID_SET_GPS_GLOBAL_ORIGIN: u32 = 48;

pub const MSG_ID_GPS_GLOBAL_ORIGIN: u32 = 49;

pub const MSG_ID_NAV_CONTROLLER_OUTPUT: u32 = 62;

pub const MSG_ID_REQUEST_DATA_STREAM: u32 = 66;

pub const MSG_ID_RC_CHANNELS_OVERRIDE: u32 = 70;

pub const MSG_ID_ATTITUDE_TARGET: u32 = 83;

pub const MSG_ID_TIMESYNC: u32 = 111;

pub const MSG_ID_SCALED_IMU2: u32 = 116;

pub const MSG_ID_LOG_REQUEST_LIST: u32 = 117;

pub const MSG_ID_LOG_ENTRY: u32 = 118;

pub const MSG_ID_LOG_REQUEST_DATA: u32 = 119;

pub const MSG_ID_LOG_DATA: u32 = 120;

pub const MSG_ID_LOG_ERASE: u32 = 121;

pub const MSG_ID_LOG_REQUEST_END: u32 = 122;

pub const MSG_ID_SCALED_IMU3: u32 = 129;

pub const MSG_ID_SCALED_PRESSURE2: u32 = 137;

pub const MSG_ID_BATTERY_STATUS: u32 = 147;

pub const MSG_ID_SENSOR_OFFSETS: u32 = 150;

pub const MSG_ID_MEMINFO: u32 = 152;

pub const MSG_ID_AHRS: u32 = 163;

pub const MSG_ID_HWSTATUS: u32 = 165;

pub const MSG_ID_AHRS2: u32 = 178;

pub const MSG_ID_VIBRATION: u32 = 241;

pub const MSG_ID_HOME_POSITION: u32 = 242;

pub const MSG_ID_PROTOCOL_VERSION: u32 = 300;

pub const CRC_EXTRA_SYSTEM_TIME: u8 = 137;

pub const CRC_EXTRA_RAW_IMU: u8 = 144;

pub const CRC_EXTRA_LOCAL_POSITION_NED: u8 = 185;

pub const CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN: u8 = 41;

pub const CRC_EXTRA_GPS_GLOBAL_ORIGIN: u8 = 39;

pub const CRC_EXTRA_NAV_CONTROLLER_OUTPUT: u8 = 183;

pub const CRC_EXTRA_REQUEST_DATA_STREAM: u8 = 148;

pub const CRC_EXTRA_RC_CHANNELS_OVERRIDE: u8 = 124;

pub const CRC_EXTRA_ATTITUDE_TARGET: u8 = 22;

pub const CRC_EXTRA_TIMESYNC: u8 = 34;

pub const CRC_EXTRA_SCALED_IMU2: u8 = 76;

pub const CRC_EXTRA_LOG_REQUEST_LIST: u8 = 128;

pub const CRC_EXTRA_LOG_ENTRY: u8 = 56;

pub const CRC_EXTRA_LOG_REQUEST_DATA: u8 = 116;

pub const CRC_EXTRA_LOG_DATA: u8 = 134;

pub const CRC_EXTRA_LOG_ERASE: u8 = 237;

pub const CRC_EXTRA_LOG_REQUEST_END: u8 = 203;

pub const CRC_EXTRA_SCALED_IMU3: u8 = 46;

pub const CRC_EXTRA_SCALED_PRESSURE2: u8 = 195;

pub const CRC_EXTRA_BATTERY_STATUS: u8 = 154;

pub const CRC_EXTRA_SENSOR_OFFSETS: u8 = 134;

pub const CRC_EXTRA_MEMINFO: u8 = 208;

pub const CRC_EXTRA_AHRS: u8 = 127;

pub const CRC_EXTRA_HWSTATUS: u8 = 21;

pub const CRC_EXTRA_AHRS2: u8 = 47;

pub const CRC_EXTRA_VIBRATION: u8 = 90;

pub const CRC_EXTRA_HOME_POSITION: u8 = 104;

pub const CRC_EXTRA_PROTOCOL_VERSION: u8 = 217;

pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;

pub const MAV_CMD_NAV_LAND: u16 = 21;

pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;

pub const MAV_CMD_DO_CHANGE_SPEED: u16 = 178;

pub const MAV_CMD_DO_SET_HOME: u16 = 179;

pub const MAV_CMD_DO_SET_SERVO: u16 = 183;

pub const MAV_CMD_PREFLIGHT_STORAGE: u16 = 245;

pub const MAV_CMD_MISSION_START: u16 = 300;

pub const MAV_CMD_SET_MESSAGE_INTERVAL: u16 = 511;

pub const MAV_CMD_DO_SEND_BANNER: u16 = 42428;
