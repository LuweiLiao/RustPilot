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

use crate::mavlink_ardupilot::{
    decode_log_request_data, decode_log_request_list, decode_rc_channels_override,
    decode_request_data_stream, decode_set_gps_global_origin, decode_timesync,
    unpack_mavlink_v1_or_v2, LogRequestData, LogRequestList, RcChannelsOverride,
    RequestDataStream, SetGpsGlobalOrigin, TimesyncMsg, CRC_EXTRA_LOG_ERASE,
    CRC_EXTRA_LOG_REQUEST_DATA, CRC_EXTRA_LOG_REQUEST_END, CRC_EXTRA_LOG_REQUEST_LIST,
    CRC_EXTRA_RC_CHANNELS_OVERRIDE, CRC_EXTRA_REQUEST_DATA_STREAM,
    CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN, CRC_EXTRA_TIMESYNC, MAVLINK_V1_STX, MSG_ID_LOG_ERASE,
    MSG_ID_LOG_REQUEST_DATA, MSG_ID_LOG_REQUEST_END, MSG_ID_LOG_REQUEST_LIST,
    MSG_ID_RC_CHANNELS_OVERRIDE, MSG_ID_REQUEST_DATA_STREAM, MSG_ID_SET_GPS_GLOBAL_ORIGIN,
    MSG_ID_TIMESYNC,
};
use crate::mavlink_ext::{
    decode_mavlink_v2_frame, CommandLong, FileTransferProtocol, InboundMavFrame,
    CRC_EXTRA_COMMAND_ACK, CRC_EXTRA_COMMAND_LONG, MSG_ID_COMMAND_ACK, MSG_ID_COMMAND_LONG,
};
use crate::{
    encode_mavlink_v2, mavlink_crc_bytes, CRC_EXTRA_HEARTBEAT, CRC_EXTRA_PARAM_REQUEST_LIST,
    CRC_EXTRA_PARAM_SET, MAVLINK_V2_STX, MSG_ID_HEARTBEAT, MSG_ID_PARAM_REQUEST_LIST,
    MSG_ID_PARAM_SET,
};

// ============================================================================
// 官方 MAVLink 消息 ID 与 CRC_EXTRA 常量
// ============================================================================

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

// ============================================================================
// v0.4 校准与电机测试 MAV_CMD 常量
// ============================================================================

pub const MAV_CMD_DO_MOTOR_TEST: u16 = 209;
pub const MAV_CMD_PREFLIGHT_CALIBRATION: u16 = 241;
pub const MAV_CMD_DO_START_MAG_CAL: u16 = 42424;
pub const MAV_CMD_DO_ACCEPT_MAG_CAL: u16 = 42425;
pub const MAV_CMD_DO_CANCEL_MAG_CAL: u16 = 42426;
pub const MAV_CMD_ACCELCAL_VEHICLE_POS: u16 = 42429;

// ============================================================================
// 官方枚举位掩码常量（Capabilities / EKF / Mission / GPS Fix）
// ============================================================================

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

// ============================================================================
// 1. AUTOPILOT_VERSION (msg 148, CRC_EXTRA=178, 60B 基础 + 18B uid2 = 78B)
// ============================================================================

/// `AUTOPILOT_VERSION` (msg 148) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AutopilotVersion {
    pub capabilities: u64,
    pub flight_sw_version: u32,
    pub middleware_sw_version: u32,
    pub os_sw_version: u32,
    pub board_version: u32,
    pub flight_custom_version: [u8; 8],
    pub middleware_custom_version: [u8; 8],
    pub os_custom_version: [u8; 8],
    pub vendor_id: u16,
    pub product_id: u16,
    pub uid: u64,
    /// MAVLink v2 扩展字段 `uid2[18]`（全零时自动尾零截断至基础 60 字节内）
    pub uid2: [u8; 18],
}

impl AutopilotVersion {
    /// 构造标准 RustPilot 固件版本描述（ArduPilot 版本编码格式：`major<<24 | minor<<16 | patch<<8 | type`）
    pub const fn rustpilot(
        major: u8,
        minor: u8,
        patch: u8,
        vendor_id: u16,
        product_id: u16,
        uid: u64,
    ) -> Self {
        let sw = ((major as u32) << 24)
            | ((minor as u32) << 16)
            | ((patch as u32) << 8)
            | 255; // FIRMWARE_VERSION_TYPE_OFFICIAL
        Self {
            capabilities: RUSTPILOT_CAPABILITIES,
            flight_sw_version: sw,
            middleware_sw_version: sw,
            os_sw_version: 0,
            board_version: 0,
            flight_custom_version: *b"rustpilo",
            middleware_custom_version: [0u8; 8],
            os_custom_version: [0u8; 8],
            vendor_id,
            product_id,
            uid,
            uid2: [0u8; 18],
        }
    }

    /// 填充 ArduPilot 标准板型 `APJ_BOARD_ID`（置于 `board_version` 高 16 位）与 96-bit MCU `uid2`
    pub const fn with_board_and_uid2(
        mut self,
        apj_board_id: u16,
        uid_words: (u32, u32, u32),
    ) -> Self {
        self.board_version = (apj_board_id as u32) << 16;
        let b0 = uid_words.0.to_le_bytes();
        let b1 = uid_words.1.to_le_bytes();
        let b2 = uid_words.2.to_le_bytes();
        self.uid2[0] = b0[0];
        self.uid2[1] = b0[1];
        self.uid2[2] = b0[2];
        self.uid2[3] = b0[3];
        self.uid2[4] = b1[0];
        self.uid2[5] = b1[1];
        self.uid2[6] = b1[2];
        self.uid2[7] = b1[3];
        self.uid2[8] = b2[0];
        self.uid2[9] = b2[1];
        self.uid2[10] = b2[2];
        self.uid2[11] = b2[3];
        self
    }
}

/// 编码 `AUTOPILOT_VERSION`（msg_id = 148, CRC_EXTRA = 178，基础 60 字节 + 扩展 `uid2` 18 字节 = 78 字节）
pub fn encode_autopilot_version(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    ver: &AutopilotVersion,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 78];
    payload[0..8].copy_from_slice(&ver.capabilities.to_le_bytes());
    payload[8..16].copy_from_slice(&ver.uid.to_le_bytes());
    payload[16..20].copy_from_slice(&ver.flight_sw_version.to_le_bytes());
    payload[20..24].copy_from_slice(&ver.middleware_sw_version.to_le_bytes());
    payload[24..28].copy_from_slice(&ver.os_sw_version.to_le_bytes());
    payload[28..32].copy_from_slice(&ver.board_version.to_le_bytes());
    payload[32..34].copy_from_slice(&ver.vendor_id.to_le_bytes());
    payload[34..36].copy_from_slice(&ver.product_id.to_le_bytes());
    payload[36..44].copy_from_slice(&ver.flight_custom_version);
    payload[44..52].copy_from_slice(&ver.middleware_custom_version);
    payload[52..60].copy_from_slice(&ver.os_custom_version);
    payload[60..78].copy_from_slice(&ver.uid2);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_AUTOPILOT_VERSION,
        CRC_EXTRA_AUTOPILOT_VERSION,
        &payload,
        out,
    )
}

/// 解码 `AUTOPILOT_VERSION`（用于环回测试与诊断）
pub fn decode_autopilot_version(frame: &[u8]) -> Option<AutopilotVersion> {
    let (_, _, payload) = validate_frame(
        frame,
        MSG_ID_AUTOPILOT_VERSION,
        CRC_EXTRA_AUTOPILOT_VERSION,
    )?;
    let mut full = [0u8; 78];
    let cpy = payload.len().min(78);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut flight_custom_version = [0u8; 8];
    let mut middleware_custom_version = [0u8; 8];
    let mut os_custom_version = [0u8; 8];
    let mut uid2 = [0u8; 18];
    flight_custom_version.copy_from_slice(&full[36..44]);
    middleware_custom_version.copy_from_slice(&full[44..52]);
    os_custom_version.copy_from_slice(&full[52..60]);
    uid2.copy_from_slice(&full[60..78]);
    Some(AutopilotVersion {
        capabilities: u64::from_le_bytes([
            full[0], full[1], full[2], full[3], full[4], full[5], full[6], full[7],
        ]),
        uid: u64::from_le_bytes([
            full[8], full[9], full[10], full[11], full[12], full[13], full[14], full[15],
        ]),
        flight_sw_version: u32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        middleware_sw_version: u32::from_le_bytes([full[20], full[21], full[22], full[23]]),
        os_sw_version: u32::from_le_bytes([full[24], full[25], full[26], full[27]]),
        board_version: u32::from_le_bytes([full[28], full[29], full[30], full[31]]),
        vendor_id: u16::from_le_bytes([full[32], full[33]]),
        product_id: u16::from_le_bytes([full[34], full[35]]),
        flight_custom_version,
        middleware_custom_version,
        os_custom_version,
        uid2,
    })
}

// ============================================================================
// 2. GLOBAL_POSITION_INT (msg 33, CRC_EXTRA=104, 28B)
// ============================================================================

/// `GLOBAL_POSITION_INT` (msg 33) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GlobalPositionInt {
    pub time_boot_ms: u32,
    /// 纬度（degE7）
    pub lat: i32,
    /// 经度（degE7）
    pub lon: i32,
    /// 海拔高度 MSL（mm）
    pub alt: i32,
    /// 相对起飞点高度 AGL（mm）
    pub relative_alt: i32,
    /// 北向速度（cm/s）
    pub vx: i16,
    /// 东向速度（cm/s）
    pub vy: i16,
    /// 地向速度（cm/s）
    pub vz: i16,
    /// 航向角（cdeg = 0.01 deg，0..=35999，`u16::MAX` 表示未知）
    pub hdg: u16,
}

/// 编码 `GLOBAL_POSITION_INT`（msg_id = 33, CRC_EXTRA = 104，28 字节）
pub fn encode_global_position_int(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    pos: &GlobalPositionInt,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 28];
    payload[0..4].copy_from_slice(&pos.time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&pos.lat.to_le_bytes());
    payload[8..12].copy_from_slice(&pos.lon.to_le_bytes());
    payload[12..16].copy_from_slice(&pos.alt.to_le_bytes());
    payload[16..20].copy_from_slice(&pos.relative_alt.to_le_bytes());
    payload[20..22].copy_from_slice(&pos.vx.to_le_bytes());
    payload[22..24].copy_from_slice(&pos.vy.to_le_bytes());
    payload[24..26].copy_from_slice(&pos.vz.to_le_bytes());
    payload[26..28].copy_from_slice(&pos.hdg.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_GLOBAL_POSITION_INT,
        CRC_EXTRA_GLOBAL_POSITION_INT,
        &payload,
        out,
    )
}

/// 解码 `GLOBAL_POSITION_INT`
pub fn decode_global_position_int(frame: &[u8]) -> Option<GlobalPositionInt> {
    let (_, _, payload) = validate_frame(
        frame,
        MSG_ID_GLOBAL_POSITION_INT,
        CRC_EXTRA_GLOBAL_POSITION_INT,
    )?;
    let mut full = [0u8; 28];
    let cpy = payload.len().min(28);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(GlobalPositionInt {
        time_boot_ms: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        lat: i32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        lon: i32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        alt: i32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        relative_alt: i32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        vx: i16::from_le_bytes([full[20], full[21]]),
        vy: i16::from_le_bytes([full[22], full[23]]),
        vz: i16::from_le_bytes([full[24], full[25]]),
        hdg: u16::from_le_bytes([full[26], full[27]]),
    })
}

// ============================================================================
// 3. VFR_HUD (msg 74, CRC_EXTRA=20, 20B)
// ============================================================================

/// `VFR_HUD` (msg 74) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct VfrHud {
    /// 指示空速（m/s）
    pub airspeed: f32,
    /// 地速（m/s）
    pub groundspeed: f32,
    /// 海拔高度 MSL（m）
    pub alt: f32,
    /// 爬升率（m/s）
    pub climb: f32,
    /// 航向（deg，0..=360）
    pub heading: i16,
    /// 油门百分比（0..=100）
    pub throttle: u16,
}

/// 编码 `VFR_HUD`（msg_id = 74, CRC_EXTRA = 20，20 字节）
pub fn encode_vfr_hud(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    hud: &VfrHud,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 20];
    payload[0..4].copy_from_slice(&hud.airspeed.to_le_bytes());
    payload[4..8].copy_from_slice(&hud.groundspeed.to_le_bytes());
    payload[8..12].copy_from_slice(&hud.alt.to_le_bytes());
    payload[12..16].copy_from_slice(&hud.climb.to_le_bytes());
    payload[16..18].copy_from_slice(&hud.heading.to_le_bytes());
    payload[18..20].copy_from_slice(&hud.throttle.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_VFR_HUD,
        CRC_EXTRA_VFR_HUD,
        &payload,
        out,
    )
}

/// 解码 `VFR_HUD`
pub fn decode_vfr_hud(frame: &[u8]) -> Option<VfrHud> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_VFR_HUD, CRC_EXTRA_VFR_HUD)?;
    let mut full = [0u8; 20];
    let cpy = payload.len().min(20);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(VfrHud {
        airspeed: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        groundspeed: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        alt: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        climb: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        heading: i16::from_le_bytes([full[16], full[17]]),
        throttle: u16::from_le_bytes([full[18], full[19]]),
    })
}

// ============================================================================
// 4. GPS_RAW_INT (msg 24, CRC_EXTRA=24, 30B base)
// ============================================================================

/// `GPS_RAW_INT` (msg 24) 基础 30 字节载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GpsRawInt {
    pub time_usec: u64,
    /// 纬度（degE7）
    pub lat: i32,
    /// 经度（degE7）
    pub lon: i32,
    /// 海拔高度 MSL（mm）
    pub alt: i32,
    /// 水平精度因子 HDOP * 100（`u16::MAX` 表示未知）
    pub eph: u16,
    /// 垂直精度因子 VDOP * 100（`u16::MAX` 表示未知）
    pub epv: u16,
    /// 地速（cm/s，`u16::MAX` 表示未知）
    pub vel: u16,
    /// 航迹角 COG（cdeg，`u16::MAX` 表示未知）
    pub cog: u16,
    /// 定位类型（`GPS_FIX_TYPE_*`）
    pub fix_type: u8,
    /// 可见卫星数（`u8::MAX` 表示未知）
    pub satellites_visible: u8,
}

/// 编码 `GPS_RAW_INT`（msg_id = 24, CRC_EXTRA = 24，30 字节基础载荷）
pub fn encode_gps_raw_int(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    gps: &GpsRawInt,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 30];
    payload[0..8].copy_from_slice(&gps.time_usec.to_le_bytes());
    payload[8..12].copy_from_slice(&gps.lat.to_le_bytes());
    payload[12..16].copy_from_slice(&gps.lon.to_le_bytes());
    payload[16..20].copy_from_slice(&gps.alt.to_le_bytes());
    payload[20..22].copy_from_slice(&gps.eph.to_le_bytes());
    payload[22..24].copy_from_slice(&gps.epv.to_le_bytes());
    payload[24..26].copy_from_slice(&gps.vel.to_le_bytes());
    payload[26..28].copy_from_slice(&gps.cog.to_le_bytes());
    payload[28] = gps.fix_type;
    payload[29] = gps.satellites_visible;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_GPS_RAW_INT,
        CRC_EXTRA_GPS_RAW_INT,
        &payload,
        out,
    )
}

/// 解码 `GPS_RAW_INT`
pub fn decode_gps_raw_int(frame: &[u8]) -> Option<GpsRawInt> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_GPS_RAW_INT, CRC_EXTRA_GPS_RAW_INT)?;
    let mut full = [0u8; 30];
    let cpy = payload.len().min(30);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(GpsRawInt {
        time_usec: u64::from_le_bytes([
            full[0], full[1], full[2], full[3], full[4], full[5], full[6], full[7],
        ]),
        lat: i32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        lon: i32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        alt: i32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        eph: u16::from_le_bytes([full[20], full[21]]),
        epv: u16::from_le_bytes([full[22], full[23]]),
        vel: u16::from_le_bytes([full[24], full[25]]),
        cog: u16::from_le_bytes([full[26], full[27]]),
        fix_type: full[28],
        satellites_visible: full[29],
    })
}

// ============================================================================
// 5. RC_CHANNELS (msg 65, CRC_EXTRA=118, 42B)
// ============================================================================

/// `RC_CHANNELS` (msg 65) 42 字节载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RcChannels {
    pub time_boot_ms: u32,
    /// 18 路遥控通道 PWM 值（µs，`u16::MAX` 表示未使用）
    pub chan_raw: [u16; 18],
    /// 有效通道数量
    pub chancount: u8,
    /// 接收机信号强度（0..=100 或 0..=254，255 表示未知）
    pub rssi: u8,
}

/// 编码 `RC_CHANNELS`（msg_id = 65, CRC_EXTRA = 118，42 字节）
pub fn encode_rc_channels(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    rc: &RcChannels,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 42];
    payload[0..4].copy_from_slice(&rc.time_boot_ms.to_le_bytes());
    for (i, &ch) in rc.chan_raw.iter().enumerate() {
        let off = 4 + i * 2;
        payload[off..off + 2].copy_from_slice(&ch.to_le_bytes());
    }
    payload[40] = rc.chancount;
    payload[41] = rc.rssi;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_RC_CHANNELS,
        CRC_EXTRA_RC_CHANNELS,
        &payload,
        out,
    )
}

/// 解码 `RC_CHANNELS`
pub fn decode_rc_channels(frame: &[u8]) -> Option<RcChannels> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_RC_CHANNELS, CRC_EXTRA_RC_CHANNELS)?;
    let mut full = [0u8; 42];
    let cpy = payload.len().min(42);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut chan_raw = [0u16; 18];
    for (i, slot) in chan_raw.iter_mut().enumerate() {
        let off = 4 + i * 2;
        *slot = u16::from_le_bytes([full[off], full[off + 1]]);
    }
    Some(RcChannels {
        time_boot_ms: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        chan_raw,
        chancount: full[40],
        rssi: full[41],
    })
}

// ============================================================================
// 6. EKF_STATUS_REPORT (msg 193, CRC_EXTRA=71, 22B)
// ============================================================================

/// `EKF_STATUS_REPORT` (msg 193, `ardupilotmega.xml`) 22 字节基础载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct EkfStatusReport {
    pub velocity_variance: f32,
    pub pos_horiz_variance: f32,
    pub pos_vert_variance: f32,
    pub compass_variance: f32,
    pub terrain_alt_variance: f32,
    /// `EKF_*` 状态位掩码
    pub flags: u16,
}

/// 编码 `EKF_STATUS_REPORT`（msg_id = 193, CRC_EXTRA = 71，22 字节）
pub fn encode_ekf_status_report(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    ekf: &EkfStatusReport,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 22];
    payload[0..4].copy_from_slice(&ekf.velocity_variance.to_le_bytes());
    payload[4..8].copy_from_slice(&ekf.pos_horiz_variance.to_le_bytes());
    payload[8..12].copy_from_slice(&ekf.pos_vert_variance.to_le_bytes());
    payload[12..16].copy_from_slice(&ekf.compass_variance.to_le_bytes());
    payload[16..20].copy_from_slice(&ekf.terrain_alt_variance.to_le_bytes());
    payload[20..22].copy_from_slice(&ekf.flags.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_EKF_STATUS_REPORT,
        CRC_EXTRA_EKF_STATUS_REPORT,
        &payload,
        out,
    )
}

/// 解码 `EKF_STATUS_REPORT`
pub fn decode_ekf_status_report(frame: &[u8]) -> Option<EkfStatusReport> {
    let (_, _, payload) = validate_frame(
        frame,
        MSG_ID_EKF_STATUS_REPORT,
        CRC_EXTRA_EKF_STATUS_REPORT,
    )?;
    let mut full = [0u8; 22];
    let cpy = payload.len().min(22);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(EkfStatusReport {
        velocity_variance: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        pos_horiz_variance: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        pos_vert_variance: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        compass_variance: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        terrain_alt_variance: f32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        flags: u16::from_le_bytes([full[20], full[21]]),
    })
}

// ============================================================================
// 7. SET_MODE (msg 11, CRC_EXTRA=89, 6B)
// ============================================================================

/// 解码后的 `SET_MODE` (msg 11)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SetMode {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub custom_mode: u32,
    pub target_system: u8,
    pub base_mode: u8,
}

/// 编码 `SET_MODE`（msg_id = 11, CRC_EXTRA = 89，6 字节）
pub fn encode_set_mode(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    base_mode: u8,
    custom_mode: u32,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 6];
    payload[0..4].copy_from_slice(&custom_mode.to_le_bytes());
    payload[4] = target_system;
    payload[5] = base_mode;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SET_MODE,
        CRC_EXTRA_SET_MODE,
        &payload,
        out,
    )
}

fn decode_set_mode_payload(src_sys_id: u8, src_comp_id: u8, payload: &[u8]) -> SetMode {
    let mut full = [0u8; 6];
    let cpy = payload.len().min(6);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    SetMode {
        src_sys_id,
        src_comp_id,
        custom_mode: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        target_system: full[4],
        base_mode: full[5],
    }
}

/// 解码 `SET_MODE`（msg_id = 11, CRC_EXTRA = 89）
pub fn decode_set_mode(frame: &[u8]) -> Option<SetMode> {
    let (src_sys, src_comp, payload) = validate_frame(frame, MSG_ID_SET_MODE, CRC_EXTRA_SET_MODE)?;
    Some(decode_set_mode_payload(src_sys, src_comp, payload))
}

// ============================================================================
// 8. PARAM_REQUEST_READ (msg 20, CRC_EXTRA=214, 20B)
// ============================================================================

/// 解码后的 `PARAM_REQUEST_READ` (msg 20)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ParamRequestRead {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    /// 参数索引（`-1` 表示按 `param_id` 名称查找）
    pub param_index: i16,
    pub target_system: u8,
    pub target_component: u8,
    pub param_id: [u8; 16],
    pub param_id_len: usize,
}

impl ParamRequestRead {
    /// 返回不含尾部 NUL 的参数名字节切片
    pub fn param_id_bytes(&self) -> &[u8] {
        &self.param_id[..self.param_id_len]
    }

    /// 尝试以 UTF-8/ASCII 字符串切片返回参数名
    pub fn param_id_str(&self) -> Option<&str> {
        core::str::from_utf8(self.param_id_bytes()).ok()
    }
}

/// 编码 `PARAM_REQUEST_READ`（msg_id = 20, CRC_EXTRA = 214，20 字节）
#[allow(clippy::too_many_arguments)]
pub fn encode_param_request_read(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    param_index: i16,
    param_id: &str,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 20];
    payload[0..2].copy_from_slice(&param_index.to_le_bytes());
    payload[2] = target_system;
    payload[3] = target_component;
    let b = param_id.as_bytes();
    let n = b.len().min(16);
    payload[4..4 + n].copy_from_slice(&b[..n]);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_PARAM_REQUEST_READ,
        CRC_EXTRA_PARAM_REQUEST_READ,
        &payload,
        out,
    )
}

fn decode_param_request_read_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> ParamRequestRead {
    let mut full = [0u8; 20];
    let cpy = payload.len().min(20);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut param_id = [0u8; 16];
    param_id.copy_from_slice(&full[4..20]);
    let param_id_len = param_id.iter().position(|&b| b == 0).unwrap_or(16);
    ParamRequestRead {
        src_sys_id,
        src_comp_id,
        param_index: i16::from_le_bytes([full[0], full[1]]),
        target_system: full[2],
        target_component: full[3],
        param_id,
        param_id_len,
    }
}

/// 解码 `PARAM_REQUEST_READ`（msg_id = 20, CRC_EXTRA = 214）
pub fn decode_param_request_read(frame: &[u8]) -> Option<ParamRequestRead> {
    let (src_sys, src_comp, payload) = validate_frame(
        frame,
        MSG_ID_PARAM_REQUEST_READ,
        CRC_EXTRA_PARAM_REQUEST_READ,
    )?;
    Some(decode_param_request_read_payload(
        src_sys, src_comp, payload,
    ))
}

// ============================================================================
// 9. Mission Protocol (v2 INT): 42 / 43 / 44 / 45 / 47 / 51 / 73
// ============================================================================

/// `MISSION_REQUEST_LIST` (msg 43, CRC_EXTRA=132, 2B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionRequestList {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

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

fn decode_mission_request_list_payload(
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

/// `MISSION_COUNT` (msg 44, CRC_EXTRA=221, 4B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionCount {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub count: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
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

fn decode_mission_count_payload(src_sys_id: u8, src_comp_id: u8, payload: &[u8]) -> MissionCount {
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

/// `MISSION_CLEAR_ALL` (msg 45, CRC_EXTRA=232, 2B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionClearAll {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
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

fn decode_mission_clear_all_payload(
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
    let (src_sys, src_comp, payload) = validate_frame(
        frame,
        MSG_ID_MISSION_CLEAR_ALL,
        CRC_EXTRA_MISSION_CLEAR_ALL,
    )?;
    Some(decode_mission_clear_all_payload(src_sys, src_comp, payload))
}

/// `MISSION_REQUEST_INT` (msg 51, CRC_EXTRA=196, 4B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionRequestInt {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub seq: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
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

fn decode_mission_request_int_payload(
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

/// `MISSION_ITEM_INT` (msg 73, CRC_EXTRA=38, 37B 基础 + 1B `mission_type` = 38B)
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MissionItemInt {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub param1: f32,
    pub param2: f32,
    pub param3: f32,
    pub param4: f32,
    /// 纬度（degE7）或局部 X（m * 1e4）
    pub x: i32,
    /// 经度（degE7）或局部 Y（m * 1e4）
    pub y: i32,
    /// 高度（m）
    pub z: f32,
    pub seq: u16,
    pub command: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub frame: u8,
    pub current: u8,
    pub autocontinue: u8,
    pub mission_type: u8,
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

fn decode_mission_item_int_payload(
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
    let (src_sys, src_comp, payload) = validate_frame(
        frame,
        MSG_ID_MISSION_ITEM_INT,
        CRC_EXTRA_MISSION_ITEM_INT,
    )?;
    Some(decode_mission_item_int_payload(src_sys, src_comp, payload))
}

/// `MISSION_ACK` (msg 47, CRC_EXTRA=153, 3B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionAck {
    pub target_system: u8,
    pub target_component: u8,
    pub ack_type: u8,
    pub mission_type: u8,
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

/// 解码 `MISSION_CURRENT` 的基础 `seq` 字段
pub fn decode_mission_current(frame: &[u8]) -> Option<u16> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_MISSION_CURRENT, CRC_EXTRA_MISSION_CURRENT)?;
    let mut full = [0u8; 2];
    let cpy = payload.len().min(2);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(u16::from_le_bytes(full))
}

// ============================================================================
// 10. 统一全量 GCS 入站帧分发器（完全兼容现有 InboundMavFrame 而不破坏其匹配）
// ============================================================================

/// 完整入站 GCS MAVLink v2 消息集合（覆盖参数、命令、MAVFTP、模式与航点任务协议）
#[allow(clippy::large_enum_variant)]
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum GcsInboundFrame {
    ParamRequestList {
        src_sys_id: u8,
        src_comp_id: u8,
    },
    ParamSet {
        src_sys_id: u8,
        src_comp_id: u8,
        name_buf: [u8; 16],
        name_len: usize,
        value: f32,
    },
    CommandLong(CommandLong),
    FileTransferProtocol {
        src_sys_id: u8,
        src_comp_id: u8,
        msg: FileTransferProtocol,
    },
    SetMode(SetMode),
    ParamRequestRead(ParamRequestRead),
    MissionRequestList(MissionRequestList),
    MissionCount(MissionCount),
    MissionRequestInt(MissionRequestInt),
    MissionItemInt(MissionItemInt),
    MissionClearAll(MissionClearAll),
    Heartbeat {
        src_sys_id: u8,
        src_comp_id: u8,
    },
    RequestDataStream(RequestDataStream),
    RcChannelsOverride(RcChannelsOverride),
    CommandAck {
        src_sys_id: u8,
        src_comp_id: u8,
        command: u16,
        result: u8,
    },
    SetGpsGlobalOrigin(SetGpsGlobalOrigin),
    Timesync(TimesyncMsg),
    LogRequestList(LogRequestList),
    LogRequestData(LogRequestData),
    LogErase {
        src_sys_id: u8,
        src_comp_id: u8,
    },
    LogRequestEnd {
        src_sys_id: u8,
        src_comp_id: u8,
    },
}

fn validate_frame(frame: &[u8], expected_msg_id: u32, crc_extra: u8) -> Option<(u8, u8, &[u8])> {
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
                *slot = f32::from_le_bytes([
                    full[off],
                    full[off + 1],
                    full[off + 2],
                    full[off + 3],
                ]);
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

// ============================================================================
// 11. v0.4 供电遥测、磁罗盘校准进度/报告与高层命令解析
// ============================================================================

/// `POWER_STATUS` (msg 125, CRC_EXTRA=203, 6B) 供电轨遥测数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct PowerStatus {
    /// 5V 飞控核心供电轨电压（mV）
    pub vcc_mv: u16,
    /// 舵机电源轨电压（mV）
    pub vservo_mv: u16,
    /// `MAV_POWER_STATUS_*` 供电状态位掩码
    pub flags: u16,
}

/// 编码 `POWER_STATUS`（msg_id = 125, CRC_EXTRA = 203，6 字节）
pub fn encode_power_status(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    status: &PowerStatus,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 6];
    payload[0..2].copy_from_slice(&status.vcc_mv.to_le_bytes());
    payload[2..4].copy_from_slice(&status.vservo_mv.to_le_bytes());
    payload[4..6].copy_from_slice(&status.flags.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_POWER_STATUS,
        CRC_EXTRA_POWER_STATUS,
        &payload,
        out,
    )
}

/// 解码 `POWER_STATUS`（msg_id = 125, CRC_EXTRA = 203）
pub fn decode_power_status(frame: &[u8]) -> Option<PowerStatus> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_POWER_STATUS, CRC_EXTRA_POWER_STATUS)?;
    let mut full = [0u8; 6];
    let cpy = payload.len().min(6);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(PowerStatus {
        vcc_mv: u16::from_le_bytes([full[0], full[1]]),
        vservo_mv: u16::from_le_bytes([full[2], full[3]]),
        flags: u16::from_le_bytes([full[4], full[5]]),
    })
}

/// `MAG_CAL_PROGRESS` (msg 191, CRC_EXTRA=92, 27B) 磁罗盘校准实时进度
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MagCalProgress {
    pub direction_x: f32,
    pub direction_y: f32,
    pub direction_z: f32,
    pub compass_id: u8,
    pub cal_mask: u8,
    pub cal_status: u8,
    pub attempt: u8,
    pub completion_pct: u8,
    pub completion_mask: [u8; 10],
}

/// 编码 `MAG_CAL_PROGRESS`（msg_id = 191, CRC_EXTRA = 92，27 字节）
pub fn encode_mag_cal_progress(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    progress: &MagCalProgress,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 27];
    payload[0..4].copy_from_slice(&progress.direction_x.to_le_bytes());
    payload[4..8].copy_from_slice(&progress.direction_y.to_le_bytes());
    payload[8..12].copy_from_slice(&progress.direction_z.to_le_bytes());
    payload[12] = progress.compass_id;
    payload[13] = progress.cal_mask;
    payload[14] = progress.cal_status;
    payload[15] = progress.attempt;
    payload[16] = progress.completion_pct;
    payload[17..27].copy_from_slice(&progress.completion_mask);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MAG_CAL_PROGRESS,
        CRC_EXTRA_MAG_CAL_PROGRESS,
        &payload,
        out,
    )
}

/// 解码 `MAG_CAL_PROGRESS`（msg_id = 191, CRC_EXTRA = 92）
pub fn decode_mag_cal_progress(frame: &[u8]) -> Option<MagCalProgress> {
    let (_, _, payload) =
        validate_frame(frame, MSG_ID_MAG_CAL_PROGRESS, CRC_EXTRA_MAG_CAL_PROGRESS)?;
    let mut full = [0u8; 27];
    let cpy = payload.len().min(27);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut completion_mask = [0u8; 10];
    completion_mask.copy_from_slice(&full[17..27]);
    Some(MagCalProgress {
        direction_x: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        direction_y: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        direction_z: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        compass_id: full[12],
        cal_mask: full[13],
        cal_status: full[14],
        attempt: full[15],
        completion_pct: full[16],
        completion_mask,
    })
}

/// `MAG_CAL_REPORT` (msg 192, CRC_EXTRA=36, 44B 基础载荷) 磁罗盘校准结果报告
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MagCalReport {
    pub fitness: f32,
    pub ofs_x: f32,
    pub ofs_y: f32,
    pub ofs_z: f32,
    pub diag_x: f32,
    pub diag_y: f32,
    pub diag_z: f32,
    pub offdiag_x: f32,
    pub offdiag_y: f32,
    pub offdiag_z: f32,
    pub compass_id: u8,
    pub cal_mask: u8,
    pub cal_status: u8,
    pub autosaved: u8,
}

/// 编码 `MAG_CAL_REPORT`（msg_id = 192, CRC_EXTRA = 36，44 字节基础载荷）
pub fn encode_mag_cal_report(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    report: &MagCalReport,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 44];
    payload[0..4].copy_from_slice(&report.fitness.to_le_bytes());
    payload[4..8].copy_from_slice(&report.ofs_x.to_le_bytes());
    payload[8..12].copy_from_slice(&report.ofs_y.to_le_bytes());
    payload[12..16].copy_from_slice(&report.ofs_z.to_le_bytes());
    payload[16..20].copy_from_slice(&report.diag_x.to_le_bytes());
    payload[20..24].copy_from_slice(&report.diag_y.to_le_bytes());
    payload[24..28].copy_from_slice(&report.diag_z.to_le_bytes());
    payload[28..32].copy_from_slice(&report.offdiag_x.to_le_bytes());
    payload[32..36].copy_from_slice(&report.offdiag_y.to_le_bytes());
    payload[36..40].copy_from_slice(&report.offdiag_z.to_le_bytes());
    payload[40] = report.compass_id;
    payload[41] = report.cal_mask;
    payload[42] = report.cal_status;
    payload[43] = report.autosaved;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MAG_CAL_REPORT,
        CRC_EXTRA_MAG_CAL_REPORT,
        &payload,
        out,
    )
}

/// 解码 `MAG_CAL_REPORT`（msg_id = 192, CRC_EXTRA = 36）
pub fn decode_mag_cal_report(frame: &[u8]) -> Option<MagCalReport> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_MAG_CAL_REPORT, CRC_EXTRA_MAG_CAL_REPORT)?;
    let mut full = [0u8; 44];
    let cpy = payload.len().min(44);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(MagCalReport {
        fitness: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        ofs_x: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        ofs_y: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        ofs_z: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        diag_x: f32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        diag_y: f32::from_le_bytes([full[20], full[21], full[22], full[23]]),
        diag_z: f32::from_le_bytes([full[24], full[25], full[26], full[27]]),
        offdiag_x: f32::from_le_bytes([full[28], full[29], full[30], full[31]]),
        offdiag_y: f32::from_le_bytes([full[32], full[33], full[34], full[35]]),
        offdiag_z: f32::from_le_bytes([full[36], full[37], full[38], full[39]]),
        compass_id: full[40],
        cal_mask: full[41],
        cal_status: full[42],
        autosaved: full[43],
    })
}

/// v0.4 校准与电机测试高层语义命令（从 `COMMAND_LONG` 解析）
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum V04Command {
    /// `MAV_CMD_DO_MOTOR_TEST (209)`
    MotorTest {
        motor_seq: u8,
        throttle_type: u8,
        throttle_val: f32,
        timeout_s: f32,
        motor_count: u8,
        test_order: u8,
    },
    /// `MAV_CMD_PREFLIGHT_CALIBRATION (241)`
    ///
    /// - `param1 == 1` -> `gyro`
    /// - `param2 == 1` -> `mag`
    /// - `param3 == 1` -> `baro`
    /// - `param5 == 1` -> `accel_6pt`（6 面加速度计校准）
    /// - `param5 == 2 || param5 == 4` -> `accel_simple`（水平 / 简易单点加速度计校准）
    PreflightCalibration {
        gyro: bool,
        mag: bool,
        baro: bool,
        accel_6pt: bool,
        accel_simple: bool,
    },
    /// `MAV_CMD_ACCELCAL_VEHICLE_POS (42429)`
    AccelCalVehiclePos { pos: u8 },
    /// `MAV_CMD_DO_START_MAG_CAL (42424)`
    StartMagCal {
        mag_mask: u8,
        retry_on_fail: bool,
        autosave: bool,
    },
    /// `MAV_CMD_DO_ACCEPT_MAG_CAL (42425)`
    AcceptMagCal { mag_mask: u8 },
    /// `MAV_CMD_DO_CANCEL_MAG_CAL (42426)`
    CancelMagCal { mag_mask: u8 },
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mavlink_crc_accumulate;
    use crate::mavlink_ext::{
        encode_command_long, encode_file_transfer_protocol, MAV_CMD_COMPONENT_ARM_DISARM,
    };
    use crate::{CRC_EXTRA_PARAM_REQUEST_LIST, MSG_ID_PARAM_REQUEST_LIST};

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

    fn compute_crc_extra(name: &str, fields: &[(&str, &str, u8)]) -> u8 {
        let mut crc = 0xFFFFu16;
        for &b in name.as_bytes() {
            crc = mavlink_crc_accumulate(b, crc);
        }
        crc = mavlink_crc_accumulate(b' ', crc);
        for &(ftype, fname, arr_len) in fields {
            for &b in ftype.as_bytes() {
                crc = mavlink_crc_accumulate(b, crc);
            }
            crc = mavlink_crc_accumulate(b' ', crc);
            for &b in fname.as_bytes() {
                crc = mavlink_crc_accumulate(b, crc);
            }
            crc = mavlink_crc_accumulate(b' ', crc);
            if arr_len > 0 {
                crc = mavlink_crc_accumulate(arr_len, crc);
            }
        }
        ((crc & 0xFF) ^ (crc >> 8)) as u8
    }

    #[test]
    fn all_gcs_crc_extra_values_match_official_xml_spec() {
        assert_eq!(
            CRC_EXTRA_AUTOPILOT_VERSION,
            compute_crc_extra(
                "AUTOPILOT_VERSION",
                &[
                    ("uint64_t", "capabilities", 0),
                    ("uint64_t", "uid", 0),
                    ("uint32_t", "flight_sw_version", 0),
                    ("uint32_t", "middleware_sw_version", 0),
                    ("uint32_t", "os_sw_version", 0),
                    ("uint32_t", "board_version", 0),
                    ("uint16_t", "vendor_id", 0),
                    ("uint16_t", "product_id", 0),
                    ("uint8_t", "flight_custom_version", 8),
                    ("uint8_t", "middleware_custom_version", 8),
                    ("uint8_t", "os_custom_version", 8),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_GLOBAL_POSITION_INT,
            compute_crc_extra(
                "GLOBAL_POSITION_INT",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("int32_t", "lat", 0),
                    ("int32_t", "lon", 0),
                    ("int32_t", "alt", 0),
                    ("int32_t", "relative_alt", 0),
                    ("int16_t", "vx", 0),
                    ("int16_t", "vy", 0),
                    ("int16_t", "vz", 0),
                    ("uint16_t", "hdg", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_VFR_HUD,
            compute_crc_extra(
                "VFR_HUD",
                &[
                    ("float", "airspeed", 0),
                    ("float", "groundspeed", 0),
                    ("float", "alt", 0),
                    ("float", "climb", 0),
                    ("int16_t", "heading", 0),
                    ("uint16_t", "throttle", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_GPS_RAW_INT,
            compute_crc_extra(
                "GPS_RAW_INT",
                &[
                    ("uint64_t", "time_usec", 0),
                    ("int32_t", "lat", 0),
                    ("int32_t", "lon", 0),
                    ("int32_t", "alt", 0),
                    ("uint16_t", "eph", 0),
                    ("uint16_t", "epv", 0),
                    ("uint16_t", "vel", 0),
                    ("uint16_t", "cog", 0),
                    ("uint8_t", "fix_type", 0),
                    ("uint8_t", "satellites_visible", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_RC_CHANNELS,
            compute_crc_extra(
                "RC_CHANNELS",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("uint16_t", "chan1_raw", 0),
                    ("uint16_t", "chan2_raw", 0),
                    ("uint16_t", "chan3_raw", 0),
                    ("uint16_t", "chan4_raw", 0),
                    ("uint16_t", "chan5_raw", 0),
                    ("uint16_t", "chan6_raw", 0),
                    ("uint16_t", "chan7_raw", 0),
                    ("uint16_t", "chan8_raw", 0),
                    ("uint16_t", "chan9_raw", 0),
                    ("uint16_t", "chan10_raw", 0),
                    ("uint16_t", "chan11_raw", 0),
                    ("uint16_t", "chan12_raw", 0),
                    ("uint16_t", "chan13_raw", 0),
                    ("uint16_t", "chan14_raw", 0),
                    ("uint16_t", "chan15_raw", 0),
                    ("uint16_t", "chan16_raw", 0),
                    ("uint16_t", "chan17_raw", 0),
                    ("uint16_t", "chan18_raw", 0),
                    ("uint8_t", "chancount", 0),
                    ("uint8_t", "rssi", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_EKF_STATUS_REPORT,
            compute_crc_extra(
                "EKF_STATUS_REPORT",
                &[
                    ("float", "velocity_variance", 0),
                    ("float", "pos_horiz_variance", 0),
                    ("float", "pos_vert_variance", 0),
                    ("float", "compass_variance", 0),
                    ("float", "terrain_alt_variance", 0),
                    ("uint16_t", "flags", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_SET_MODE,
            compute_crc_extra(
                "SET_MODE",
                &[
                    ("uint32_t", "custom_mode", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "base_mode", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_PARAM_REQUEST_READ,
            compute_crc_extra(
                "PARAM_REQUEST_READ",
                &[
                    ("int16_t", "param_index", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                    ("char", "param_id", 16),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MISSION_CURRENT,
            compute_crc_extra("MISSION_CURRENT", &[("uint16_t", "seq", 0)])
        );
        assert_eq!(
            CRC_EXTRA_MISSION_REQUEST_LIST,
            compute_crc_extra(
                "MISSION_REQUEST_LIST",
                &[
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MISSION_COUNT,
            compute_crc_extra(
                "MISSION_COUNT",
                &[
                    ("uint16_t", "count", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MISSION_CLEAR_ALL,
            compute_crc_extra(
                "MISSION_CLEAR_ALL",
                &[
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MISSION_ACK,
            compute_crc_extra(
                "MISSION_ACK",
                &[
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                    ("uint8_t", "type", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MISSION_REQUEST_INT,
            compute_crc_extra(
                "MISSION_REQUEST_INT",
                &[
                    ("uint16_t", "seq", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MISSION_ITEM_INT,
            compute_crc_extra(
                "MISSION_ITEM_INT",
                &[
                    ("float", "param1", 0),
                    ("float", "param2", 0),
                    ("float", "param3", 0),
                    ("float", "param4", 0),
                    ("int32_t", "x", 0),
                    ("int32_t", "y", 0),
                    ("float", "z", 0),
                    ("uint16_t", "seq", 0),
                    ("uint16_t", "command", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                    ("uint8_t", "frame", 0),
                    ("uint8_t", "current", 0),
                    ("uint8_t", "autocontinue", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_POWER_STATUS,
            compute_crc_extra(
                "POWER_STATUS",
                &[
                    ("uint16_t", "Vcc", 0),
                    ("uint16_t", "Vservo", 0),
                    ("uint16_t", "flags", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MAG_CAL_PROGRESS,
            compute_crc_extra(
                "MAG_CAL_PROGRESS",
                &[
                    ("float", "direction_x", 0),
                    ("float", "direction_y", 0),
                    ("float", "direction_z", 0),
                    ("uint8_t", "compass_id", 0),
                    ("uint8_t", "cal_mask", 0),
                    ("uint8_t", "cal_status", 0),
                    ("uint8_t", "attempt", 0),
                    ("uint8_t", "completion_pct", 0),
                    ("uint8_t", "completion_mask", 10),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MAG_CAL_REPORT,
            compute_crc_extra(
                "MAG_CAL_REPORT",
                &[
                    ("float", "fitness", 0),
                    ("float", "ofs_x", 0),
                    ("float", "ofs_y", 0),
                    ("float", "ofs_z", 0),
                    ("float", "diag_x", 0),
                    ("float", "diag_y", 0),
                    ("float", "diag_z", 0),
                    ("float", "offdiag_x", 0),
                    ("float", "offdiag_y", 0),
                    ("float", "offdiag_z", 0),
                    ("uint8_t", "compass_id", 0),
                    ("uint8_t", "cal_mask", 0),
                    ("uint8_t", "cal_status", 0),
                    ("uint8_t", "autosaved", 0),
                ]
            )
        );
    }

    #[test]
    fn telemetry_messages_encode_wire_length_and_roundtrip() {
        let mut buf = [0u8; 128];

        // 1. AUTOPILOT_VERSION (78B full with uid2 non-zero, <= 60B when uid2 zero)
        let mut ver = AutopilotVersion::rustpilot(4, 5, 1, 0x3162, 0x004B, 0x1122_3344_5566_7788);
        ver.uid2[17] = 0xAA;
        let n = encode_autopilot_version(1, 1, 0, &ver, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_AUTOPILOT_VERSION, CRC_EXTRA_AUTOPILOT_VERSION);
        assert_eq!(buf[1], 78);
        assert_eq!(decode_autopilot_version(&buf[..n]).unwrap(), ver);

        ver.uid2 = [0u8; 18];
        let n_base = encode_autopilot_version(1, 1, 1, &ver, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n_base],
            MSG_ID_AUTOPILOT_VERSION,
            CRC_EXTRA_AUTOPILOT_VERSION,
        );
        assert!(buf[1] <= 60);
        assert_eq!(decode_autopilot_version(&buf[..n_base]).unwrap(), ver);

        // 2. GLOBAL_POSITION_INT (28B)
        let pos = GlobalPositionInt {
            time_boot_ms: 42_000,
            lat: 312_304_160,
            lon: 1_214_737_010,
            alt: 55_200,
            relative_alt: 12_300,
            vx: 450,
            vy: -120,
            vz: -35,
            hdg: 18_450,
        };
        let n = encode_global_position_int(1, 1, 2, &pos, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_GLOBAL_POSITION_INT,
            CRC_EXTRA_GLOBAL_POSITION_INT,
        );
        assert_eq!(buf[1], 28);
        assert_eq!(decode_global_position_int(&buf[..n]).unwrap(), pos);

        // 3. VFR_HUD (20B)
        let hud = VfrHud {
            airspeed: 12.5,
            groundspeed: 11.2,
            alt: 48.7,
            climb: 1.35,
            heading: 270,
            throttle: 62,
        };
        let n = encode_vfr_hud(1, 1, 3, &hud, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_VFR_HUD, CRC_EXTRA_VFR_HUD);
        assert_eq!(buf[1], 19); // throttle=62 -> [62, 0] -> high byte trimmed to 19B
        assert_eq!(decode_vfr_hud(&buf[..n]).unwrap(), hud);

        let hud_full = VfrHud {
            throttle: 0x0102,
            ..hud
        };
        let n = encode_vfr_hud(1, 1, 4, &hud_full, &mut buf).unwrap();
        assert_eq!(buf[1], 20);
        assert_eq!(decode_vfr_hud(&buf[..n]).unwrap(), hud_full);

        // 4. GPS_RAW_INT (30B)
        let gps = GpsRawInt {
            time_usec: 987_654_321,
            lat: 399_042_000,
            lon: 1_164_074_000,
            alt: 43_000,
            eph: 95,
            epv: 130,
            vel: 512,
            cog: 9000,
            fix_type: GPS_FIX_TYPE_3D_FIX,
            satellites_visible: 16,
        };
        let n = encode_gps_raw_int(1, 1, 5, &gps, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_GPS_RAW_INT, CRC_EXTRA_GPS_RAW_INT);
        assert_eq!(buf[1], 30);
        assert_eq!(decode_gps_raw_int(&buf[..n]).unwrap(), gps);

        // 5. RC_CHANNELS (42B)
        let mut chan_raw = [1500u16; 18];
        chan_raw[0] = 1520;
        chan_raw[2] = 1100;
        chan_raw[17] = u16::MAX;
        let rc = RcChannels {
            time_boot_ms: 12_345,
            chan_raw,
            chancount: 16,
            rssi: 94,
        };
        let n = encode_rc_channels(1, 1, 6, &rc, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_RC_CHANNELS, CRC_EXTRA_RC_CHANNELS);
        assert_eq!(buf[1], 42);
        assert_eq!(decode_rc_channels(&buf[..n]).unwrap(), rc);

        // 6. EKF_STATUS_REPORT (22B)
        let ekf = EkfStatusReport {
            velocity_variance: 0.12,
            pos_horiz_variance: 0.25,
            pos_vert_variance: 0.18,
            compass_variance: 0.09,
            terrain_alt_variance: 0.05,
            flags: EKF_ATTITUDE
                | EKF_VELOCITY_HORIZ
                | EKF_VELOCITY_VERT
                | EKF_POS_HORIZ_ABS
                | EKF_POS_VERT_ABS
                | EKF_PRED_POS_HORIZ_ABS,
        };
        let n = encode_ekf_status_report(1, 1, 7, &ekf, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_EKF_STATUS_REPORT,
            CRC_EXTRA_EKF_STATUS_REPORT,
        );
        assert_eq!(buf[1], 22);
        assert_eq!(decode_ekf_status_report(&buf[..n]).unwrap(), ekf);
    }

    #[test]
    fn gcs_inbound_decoder_roundtrips_all_new_and_legacy_messages() {
        let mut buf = [0u8; 280];

        // 1. SET_MODE (11)
        let n = encode_set_mode(255, 190, 1, 1, 0x01, 5, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_SET_MODE, CRC_EXTRA_SET_MODE);
        assert_eq!(buf[1], 6);
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::SetMode(SetMode {
                src_sys_id: 255,
                src_comp_id: 190,
                custom_mode: 5,
                target_system: 1,
                base_mode: 0x01,
            })
        );

        // 2. PARAM_REQUEST_READ (20) by name (with MAVLink v2 zero trimming)
        let n = encode_param_request_read(255, 190, 2, 1, 1, -1, "ATC_RAT_RLL_P", &mut buf)
            .unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_PARAM_REQUEST_READ,
            CRC_EXTRA_PARAM_REQUEST_READ,
        );
        match decode_gcs_mavlink_v2(&buf[..n]).unwrap() {
            GcsInboundFrame::ParamRequestRead(r) => {
                assert_eq!(r.src_sys_id, 255);
                assert_eq!(r.param_index, -1);
                assert_eq!(r.target_system, 1);
                assert_eq!(r.target_component, 1);
                assert_eq!(r.param_id_str(), Some("ATC_RAT_RLL_P"));
            }
            other => panic!("unexpected: {other:?}"),
        }

        // 2b. PARAM_REQUEST_READ (20) by index (trailing param_id zeros trimmed to 4B)
        let n = encode_param_request_read(255, 190, 22, 1, 1, 7, "", &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_PARAM_REQUEST_READ,
            CRC_EXTRA_PARAM_REQUEST_READ,
        );
        assert_eq!(buf[1], 4);
        match decode_gcs_mavlink_v2(&buf[..n]).unwrap() {
            GcsInboundFrame::ParamRequestRead(r) => {
                assert_eq!(r.param_index, 7);
                assert_eq!(r.param_id_bytes(), b"");
            }
            other => panic!("unexpected: {other:?}"),
        }

        // 3. MISSION_REQUEST_LIST (43)
        let n =
            encode_mission_request_list(255, 190, 3, 1, 1, MAV_MISSION_TYPE_MISSION, &mut buf)
                .unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_MISSION_REQUEST_LIST,
            CRC_EXTRA_MISSION_REQUEST_LIST,
        );
        assert_eq!(buf[1], 2); // mission_type=0 trimmed
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::MissionRequestList(MissionRequestList {
                src_sys_id: 255,
                src_comp_id: 190,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            })
        );

        // 4. MISSION_COUNT (44)
        let n = encode_mission_count(255, 190, 4, 8, 1, 1, MAV_MISSION_TYPE_FENCE, &mut buf)
            .unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_MISSION_COUNT, CRC_EXTRA_MISSION_COUNT);
        assert_eq!(buf[1], 5);
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::MissionCount(MissionCount {
                src_sys_id: 255,
                src_comp_id: 190,
                count: 8,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_FENCE,
            })
        );

        // 5. MISSION_REQUEST_INT (51)
        let n = encode_mission_request_int(255, 190, 5, 3, 1, 1, MAV_MISSION_TYPE_MISSION, &mut buf)
            .unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_MISSION_REQUEST_INT,
            CRC_EXTRA_MISSION_REQUEST_INT,
        );
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::MissionRequestInt(MissionRequestInt {
                src_sys_id: 255,
                src_comp_id: 190,
                seq: 3,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_MISSION,
            })
        );

        // 6. MISSION_ITEM_INT (73)
        let item = MissionItemInt {
            src_sys_id: 255,
            src_comp_id: 190,
            param1: 2.0,
            param2: 1.5,
            param3: 0.0,
            param4: 90.0,
            x: 312_304_160,
            y: 1_214_737_010,
            z: 25.0,
            seq: 2,
            command: 16, // MAV_CMD_NAV_WAYPOINT
            target_system: 1,
            target_component: 1,
            frame: 6, // MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            current: 0,
            autocontinue: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
        };
        let n = encode_mission_item_int(255, 190, 6, &item, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_MISSION_ITEM_INT,
            CRC_EXTRA_MISSION_ITEM_INT,
        );
        assert_eq!(buf[1], 37); // mission_type=0 trimmed -> 37B base
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::MissionItemInt(item)
        );

        let item_fence = MissionItemInt {
            mission_type: MAV_MISSION_TYPE_FENCE,
            ..item
        };
        let n = encode_mission_item_int(255, 190, 7, &item_fence, &mut buf).unwrap();
        assert_eq!(buf[1], 38);
        assert_eq!(decode_mission_item_int(&buf[..n]).unwrap(), item_fence);

        // 7. MISSION_CLEAR_ALL (45)
        let n =
            encode_mission_clear_all(255, 190, 8, 1, 1, MAV_MISSION_TYPE_ALL, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_MISSION_CLEAR_ALL,
            CRC_EXTRA_MISSION_CLEAR_ALL,
        );
        assert_eq!(buf[1], 3);
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::MissionClearAll(MissionClearAll {
                src_sys_id: 255,
                src_comp_id: 190,
                target_system: 1,
                target_component: 1,
                mission_type: MAV_MISSION_TYPE_ALL,
            })
        );

        // 8. MISSION_ACK (47) & MISSION_CURRENT (42)
        let n = encode_mission_ack(
            1,
            1,
            9,
            255,
            190,
            MAV_MISSION_ACCEPTED,
            MAV_MISSION_TYPE_RALLY,
            &mut buf,
        )
        .unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_MISSION_ACK, CRC_EXTRA_MISSION_ACK);
        assert_eq!(buf[1], 4);
        assert_eq!(
            decode_mission_ack(&buf[..n]).unwrap(),
            MissionAck {
                target_system: 255,
                target_component: 190,
                ack_type: MAV_MISSION_ACCEPTED,
                mission_type: MAV_MISSION_TYPE_RALLY,
            }
        );

        let n = encode_mission_current(1, 1, 10, 4, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_MISSION_CURRENT, CRC_EXTRA_MISSION_CURRENT);
        assert_eq!(decode_mission_current(&buf[..n]).unwrap(), 4);

        // 9. 验证旧版 InboundMavFrame 消息通过 decode_gcs_mavlink_v2 正常透传
        let n = encode_mavlink_v2(
            255,
            190,
            11,
            MSG_ID_PARAM_REQUEST_LIST,
            CRC_EXTRA_PARAM_REQUEST_LIST,
            &[1, 1],
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::ParamRequestList {
                src_sys_id: 255,
                src_comp_id: 190,
            }
        );

        let n = encode_command_long(
            255,
            190,
            12,
            1,
            1,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        )
        .unwrap();
        assert!(matches!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::CommandLong(_)
        ));

        let ftp = FileTransferProtocol {
            target_network: 0,
            target_system: 1,
            target_component: 1,
            payload: [0u8; 251],
        };
        let n = encode_file_transfer_protocol(255, 190, 13, &ftp, &mut buf).unwrap();
        assert!(matches!(
            decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
            GcsInboundFrame::FileTransferProtocol { .. }
        ));

        // 10. 损坏的 CRC 必须被拒绝
        buf[n - 1] ^= 0x55;
        assert!(decode_gcs_mavlink_v2(&buf[..n]).is_none());
    }

    #[test]
    fn v04_power_status_and_mag_cal_messages_roundtrip_and_zero_trim() {
        let mut buf = [0u8; 128];

        // 1. POWER_STATUS (msg 125, CRC_EXTRA=203, 6B)
        let pwr = PowerStatus {
            vcc_mv: 5012,
            vservo_mv: 5120,
            flags: MAV_POWER_STATUS_BRICK_VALID | MAV_POWER_STATUS_USB_CONNECTED,
        };
        let n = encode_power_status(1, 1, 1, &pwr, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_POWER_STATUS, CRC_EXTRA_POWER_STATUS);
        assert_eq!(buf[1], 5); // flags=0x0005 -> high byte 0x00 trimmed
        assert_eq!(decode_power_status(&buf[..n]).unwrap(), pwr);

        let pwr_full = PowerStatus {
            flags: 0x0105,
            ..pwr
        };
        let n = encode_power_status(1, 1, 2, &pwr_full, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_POWER_STATUS, CRC_EXTRA_POWER_STATUS);
        assert_eq!(buf[1], 6);
        assert_eq!(decode_power_status(&buf[..n]).unwrap(), pwr_full);

        // 损坏 CRC 必须拒绝
        buf[n - 1] ^= 0xFF;
        assert!(decode_power_status(&buf[..n]).is_none());

        // 2. MAG_CAL_PROGRESS (msg 191, CRC_EXTRA=92, 27B)
        let prog = MagCalProgress {
            direction_x: 0.25,
            direction_y: -0.5,
            direction_z: 0.829,
            compass_id: 0,
            cal_mask: 0x01,
            cal_status: MAG_CAL_RUNNING_STEP_ONE,
            attempt: 1,
            completion_pct: 64,
            completion_mask: [0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE0, 0xC0, 0x80, 0x01, 0x55],
        };
        let n = encode_mag_cal_progress(1, 1, 3, &prog, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_MAG_CAL_PROGRESS,
            CRC_EXTRA_MAG_CAL_PROGRESS,
        );
        assert_eq!(buf[1], 27);
        assert_eq!(decode_mag_cal_progress(&buf[..n]).unwrap(), prog);

        // 尾部 completion_mask 全零时应正确尾零截断并完整解码
        let prog_trimmed = MagCalProgress {
            completion_mask: [0u8; 10],
            ..prog
        };
        let n = encode_mag_cal_progress(1, 1, 4, &prog_trimmed, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_MAG_CAL_PROGRESS,
            CRC_EXTRA_MAG_CAL_PROGRESS,
        );
        assert_eq!(buf[1], 17);
        assert_eq!(decode_mag_cal_progress(&buf[..n]).unwrap(), prog_trimmed);

        // 3. MAG_CAL_REPORT (msg 192, CRC_EXTRA=36, 44B base)
        let rep = MagCalReport {
            fitness: 14.75,
            ofs_x: 120.5,
            ofs_y: -64.25,
            ofs_z: 240.0,
            diag_x: 1.02,
            diag_y: 0.98,
            diag_z: 1.01,
            offdiag_x: 0.005,
            offdiag_y: -0.003,
            offdiag_z: 0.002,
            compass_id: 0,
            cal_mask: 0x01,
            cal_status: MAG_CAL_SUCCESS,
            autosaved: 1,
        };
        let n = encode_mag_cal_report(1, 1, 5, &rep, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_MAG_CAL_REPORT, CRC_EXTRA_MAG_CAL_REPORT);
        assert_eq!(buf[1], 44);
        assert_eq!(decode_mag_cal_report(&buf[..n]).unwrap(), rep);

        // autosaved == 0 时尾零截断至 43B 并完整解码
        let rep_manual = MagCalReport {
            autosaved: 0,
            ..rep
        };
        let n = encode_mag_cal_report(1, 1, 6, &rep_manual, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_MAG_CAL_REPORT, CRC_EXTRA_MAG_CAL_REPORT);
        assert_eq!(buf[1], 43);
        assert_eq!(decode_mag_cal_report(&buf[..n]).unwrap(), rep_manual);
    }

    #[test]
    fn parse_v04_command_handles_all_calibration_and_motor_test_cmds() {
        let mut buf = [0u8; 64];

        let decode_cmd = |command: u16, params: [f32; 7], buf: &mut [u8]| -> CommandLong {
            let n = encode_command_long(255, 190, 1, 1, 1, command, 0, params, buf).unwrap();
            match decode_gcs_mavlink_v2(&buf[..n]).unwrap() {
                GcsInboundFrame::CommandLong(c) => c,
                other => panic!("expected CommandLong, got {other:?}"),
            }
        };

        // 1. MAV_CMD_DO_MOTOR_TEST (209)
        let cmd = decode_cmd(
            MAV_CMD_DO_MOTOR_TEST,
            [
                2.0,
                MOTOR_TEST_THROTTLE_PERCENT as f32,
                15.0,
                3.5,
                4.0,
                MOTOR_TEST_ORDER_SEQUENCE as f32,
                0.0,
            ],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::MotorTest {
                motor_seq: 2,
                throttle_type: MOTOR_TEST_THROTTLE_PERCENT,
                throttle_val: 15.0,
                timeout_s: 3.5,
                motor_count: 4,
                test_order: MOTOR_TEST_ORDER_SEQUENCE,
            })
        );

        // 2. MAV_CMD_PREFLIGHT_CALIBRATION (241): gyro + baro + 6-point accel
        let cmd = decode_cmd(
            MAV_CMD_PREFLIGHT_CALIBRATION,
            [1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::PreflightCalibration {
                gyro: true,
                mag: false,
                baro: true,
                accel_6pt: true,
                accel_simple: false,
            })
        );

        // 2b. MAV_CMD_PREFLIGHT_CALIBRATION (241): simple accel (param5=4) & level (param5=2)
        for p5 in [2.0f32, 4.0f32] {
            let cmd = decode_cmd(
                MAV_CMD_PREFLIGHT_CALIBRATION,
                [0.0, 1.0, 0.0, 0.0, p5, 0.0, 0.0],
                &mut buf,
            );
            assert_eq!(
                parse_v04_command(&cmd),
                Some(V04Command::PreflightCalibration {
                    gyro: false,
                    mag: true,
                    baro: false,
                    accel_6pt: false,
                    accel_simple: true,
                })
            );
        }

        // 3. MAV_CMD_ACCELCAL_VEHICLE_POS (42429)
        let cmd = decode_cmd(
            MAV_CMD_ACCELCAL_VEHICLE_POS,
            [ACCELCAL_VEHICLE_POS_NOSEDOWN as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::AccelCalVehiclePos {
                pos: ACCELCAL_VEHICLE_POS_NOSEDOWN
            })
        );

        // 4. MAV_CMD_DO_START_MAG_CAL (42424)
        let cmd = decode_cmd(
            MAV_CMD_DO_START_MAG_CAL,
            [0x03 as f32, 1.0, 0.0, 2.0, 0.0, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::StartMagCal {
                mag_mask: 0x03,
                retry_on_fail: true,
                autosave: false,
            })
        );

        // 5. MAV_CMD_DO_ACCEPT_MAG_CAL (42425)
        let cmd = decode_cmd(
            MAV_CMD_DO_ACCEPT_MAG_CAL,
            [0x01 as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::AcceptMagCal { mag_mask: 0x01 })
        );

        // 6. MAV_CMD_DO_CANCEL_MAG_CAL (42426)
        let cmd = decode_cmd(
            MAV_CMD_DO_CANCEL_MAG_CAL,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::CancelMagCal { mag_mask: 0 })
        );

        // 7. 非 v0.4 命令（如 ARM_DISARM）返回 None
        let cmd = decode_cmd(
            MAV_CMD_COMPONENT_ARM_DISARM,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        );
        assert_eq!(parse_v04_command(&cmd), None);

        // 8. NaN 参数安全防御（不 panic、合理清零）
        let cmd = decode_cmd(
            MAV_CMD_DO_MOTOR_TEST,
            [1.0, 0.0, f32::NAN, -5.0, f32::NAN, f32::NAN, f32::NAN],
            &mut buf,
        );
        assert_eq!(
            parse_v04_command(&cmd),
            Some(V04Command::MotorTest {
                motor_seq: 1,
                throttle_type: 0,
                throttle_val: 0.0,
                timeout_s: 0.0,
                motor_count: 0,
                test_order: 0,
            })
        );
    }
}
