//! 扩展 MAVLink v2 协议编解码器（纯 `no_std`，零堆分配）。
//!
//! 严格对齐官方 MAVLink `common.xml` / ArduPilot 线缆字段排序（按基础字段类型大小降序）、
//! 载荷字节长度、尾零截断与 `CRC_EXTRA`：
//! - `SYS_STATUS` (msg 1, CRC_EXTRA=124)
//! - `SCALED_IMU` (msg 26, CRC_EXTRA=170)
//! - `SCALED_PRESSURE` (msg 29, CRC_EXTRA=115)
//! - `SERVO_OUTPUT_RAW` (msg 36, CRC_EXTRA=222)
//! - `COMMAND_LONG` (msg 76, CRC_EXTRA=152)
//! - `COMMAND_ACK` (msg 77, CRC_EXTRA=143)
//! - `FILE_TRANSFER_PROTOCOL` (msg 110, CRC_EXTRA=84)
//! - `STATUSTEXT` (msg 253, CRC_EXTRA=83)

use core::fmt;

use crate::{
    encode_mavlink_v2, mavlink_crc_bytes, CRC_EXTRA_PARAM_REQUEST_LIST, CRC_EXTRA_PARAM_SET,
    MAVLINK_V2_STX, MSG_ID_PARAM_REQUEST_LIST, MSG_ID_PARAM_SET,
};

// ============================================================================
// 扩展消息 ID 与官方 CRC_EXTRA 常量
// ============================================================================

pub const MSG_ID_SYS_STATUS: u32 = 1;
pub const MSG_ID_SCALED_IMU: u32 = 26;
pub const MSG_ID_SCALED_PRESSURE: u32 = 29;
pub const MSG_ID_SERVO_OUTPUT_RAW: u32 = 36;
pub const MSG_ID_COMMAND_LONG: u32 = 76;
pub const MSG_ID_COMMAND_ACK: u32 = 77;
pub const MSG_ID_FILE_TRANSFER_PROTOCOL: u32 = 110;
pub const MSG_ID_STATUSTEXT: u32 = 253;

pub const CRC_EXTRA_SYS_STATUS: u8 = 124;
pub const CRC_EXTRA_SCALED_IMU: u8 = 170;
pub const CRC_EXTRA_SCALED_PRESSURE: u8 = 115;
pub const CRC_EXTRA_SERVO_OUTPUT_RAW: u8 = 222;
pub const CRC_EXTRA_COMMAND_LONG: u8 = 152;
pub const CRC_EXTRA_COMMAND_ACK: u8 = 143;
pub const CRC_EXTRA_FILE_TRANSFER_PROTOCOL: u8 = 84;
pub const CRC_EXTRA_STATUSTEXT: u8 = 83;

// ============================================================================
// MAVLink 常用枚举常量（SYS_STATUS 传感器位掩码 / STATUSTEXT / COMMAND）
// ============================================================================

pub const MAV_SYS_STATUS_SENSOR_3D_GYRO: u32 = 1 << 0;
pub const MAV_SYS_STATUS_SENSOR_3D_ACCEL: u32 = 1 << 1;
pub const MAV_SYS_STATUS_SENSOR_3D_MAG: u32 = 1 << 2;
pub const MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE: u32 = 1 << 3;
pub const MAV_SYS_STATUS_SENSOR_GPS: u32 = 1 << 5;
pub const MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL: u32 = 1 << 10;
pub const MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION: u32 = 1 << 11;
pub const MAV_SYS_STATUS_SENSOR_YAW_POSITION: u32 = 1 << 12;
pub const MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS: u32 = 1 << 15;
pub const MAV_SYS_STATUS_SENSOR_RC_RECEIVER: u32 = 1 << 16;
pub const MAV_SYS_STATUS_SENSOR_AHRS: u32 = 1 << 21;
pub const MAV_SYS_STATUS_SENSOR_LOGGING: u32 = 1 << 24;
pub const MAV_SYS_STATUS_SENSOR_BATTERY: u32 = 1 << 25;
pub const MAV_SYS_STATUS_PREARM_CHECK: u32 = 1 << 28;

pub const MAV_SEVERITY_EMERGENCY: u8 = 0;
pub const MAV_SEVERITY_ALERT: u8 = 1;
pub const MAV_SEVERITY_CRITICAL: u8 = 2;
pub const MAV_SEVERITY_ERROR: u8 = 3;
pub const MAV_SEVERITY_WARNING: u8 = 4;
pub const MAV_SEVERITY_NOTICE: u8 = 5;
pub const MAV_SEVERITY_INFO: u8 = 6;
pub const MAV_SEVERITY_DEBUG: u8 = 7;

pub const MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: u16 = 246;
pub const MAV_CMD_COMPONENT_ARM_DISARM: u16 = 400;
pub const MAV_CMD_REQUEST_MESSAGE: u16 = 512;

pub const MAV_RESULT_ACCEPTED: u8 = 0;
pub const MAV_RESULT_TEMPORARILY_REJECTED: u8 = 1;
pub const MAV_RESULT_DENIED: u8 = 2;
pub const MAV_RESULT_UNSUPPORTED: u8 = 3;
pub const MAV_RESULT_FAILED: u8 = 4;
pub const MAV_RESULT_IN_PROGRESS: u8 = 5;
pub const MAV_RESULT_CANCELLED: u8 = 6;

// ============================================================================
// 遥测数据结构与编码函数
// ============================================================================

/// `SYS_STATUS` (msg 1) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SysStatus {
    pub sensors_present: u32,
    pub sensors_enabled: u32,
    pub sensors_health: u32,
    /// 主循环 CPU 负载（0..=1000，单位 0.1%，如 250 表示 25.0%）
    pub load_dpercent: u16,
    /// 电池电压（mV，`u16::MAX` 表示未测量）
    pub voltage_battery_mv: u16,
    /// 电池电流（10 mA / cA，`-1` 表示未测量）
    pub current_battery_ca: i16,
    /// 电池剩余电量百分比（0..=100，`-1` 表示未测量）
    pub battery_remaining_pct: i8,
    pub drop_rate_comm: u16,
    pub errors_comm: u16,
    pub errors_count: [u16; 4],
}

/// 编码 `SYS_STATUS`（msg_id = 1, CRC_EXTRA = 124，基础载荷 31 字节）
pub fn encode_sys_status(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    status: &SysStatus,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 31];
    payload[0..4].copy_from_slice(&status.sensors_present.to_le_bytes());
    payload[4..8].copy_from_slice(&status.sensors_enabled.to_le_bytes());
    payload[8..12].copy_from_slice(&status.sensors_health.to_le_bytes());
    payload[12..14].copy_from_slice(&status.load_dpercent.to_le_bytes());
    payload[14..16].copy_from_slice(&status.voltage_battery_mv.to_le_bytes());
    payload[16..18].copy_from_slice(&status.current_battery_ca.to_le_bytes());
    payload[18..20].copy_from_slice(&status.drop_rate_comm.to_le_bytes());
    payload[20..22].copy_from_slice(&status.errors_comm.to_le_bytes());
    payload[22..24].copy_from_slice(&status.errors_count[0].to_le_bytes());
    payload[24..26].copy_from_slice(&status.errors_count[1].to_le_bytes());
    payload[26..28].copy_from_slice(&status.errors_count[2].to_le_bytes());
    payload[28..30].copy_from_slice(&status.errors_count[3].to_le_bytes());
    payload[30] = status.battery_remaining_pct as u8;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SYS_STATUS,
        CRC_EXTRA_SYS_STATUS,
        &payload,
        out,
    )
}

/// `SCALED_IMU` (msg 26) 载荷数据（含 MAVLink v2 扩展字段 `temperature`）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ScaledImu {
    pub time_boot_ms: u32,
    /// 加速度（mG）
    pub acc_mg: [i16; 3],
    /// 角速度（mrad/s）
    pub gyro_mrad_s: [i16; 3],
    /// 磁场（mGauss）
    pub mag_mgauss: [i16; 3],
    /// IMU 温度（cdegC = 0.01°C；0 表示不可用）
    pub temperature_cdegc: i16,
}

/// 编码 `SCALED_IMU`（msg_id = 26, CRC_EXTRA = 170，22 字节基础 + 2 字节 v2 扩展温度 = 24 字节）
pub fn encode_scaled_imu(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    imu: &ScaledImu,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 24];
    payload[0..4].copy_from_slice(&imu.time_boot_ms.to_le_bytes());
    payload[4..6].copy_from_slice(&imu.acc_mg[0].to_le_bytes());
    payload[6..8].copy_from_slice(&imu.acc_mg[1].to_le_bytes());
    payload[8..10].copy_from_slice(&imu.acc_mg[2].to_le_bytes());
    payload[10..12].copy_from_slice(&imu.gyro_mrad_s[0].to_le_bytes());
    payload[12..14].copy_from_slice(&imu.gyro_mrad_s[1].to_le_bytes());
    payload[14..16].copy_from_slice(&imu.gyro_mrad_s[2].to_le_bytes());
    payload[16..18].copy_from_slice(&imu.mag_mgauss[0].to_le_bytes());
    payload[18..20].copy_from_slice(&imu.mag_mgauss[1].to_le_bytes());
    payload[20..22].copy_from_slice(&imu.mag_mgauss[2].to_le_bytes());
    payload[22..24].copy_from_slice(&imu.temperature_cdegc.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SCALED_IMU,
        CRC_EXTRA_SCALED_IMU,
        &payload,
        out,
    )
}

/// 编码 `SCALED_PRESSURE`（msg_id = 29, CRC_EXTRA = 115，基础载荷 14 字节）
///
/// - `press_abs_hpa`: 绝对气压（hPa = mbar）
/// - `press_diff_hpa`: 差压（hPa，无空速计时填 0.0）
/// - `temperature_cdegc`: 温度（0.01 °C）
#[allow(clippy::too_many_arguments)]
pub fn encode_scaled_pressure(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_boot_ms: u32,
    press_abs_hpa: f32,
    press_diff_hpa: f32,
    temperature_cdegc: i16,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 14];
    payload[0..4].copy_from_slice(&time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&press_abs_hpa.to_le_bytes());
    payload[8..12].copy_from_slice(&press_diff_hpa.to_le_bytes());
    payload[12..14].copy_from_slice(&temperature_cdegc.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SCALED_PRESSURE,
        CRC_EXTRA_SCALED_PRESSURE,
        &payload,
        out,
    )
}

/// 编码 `SERVO_OUTPUT_RAW`（msg_id = 36, CRC_EXTRA = 222，基础载荷 21 字节，8 路 PWM）
pub fn encode_servo_output_raw(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_usec: u32,
    port: u8,
    servo_raw: &[u16; 8],
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 21];
    payload[0..4].copy_from_slice(&time_usec.to_le_bytes());
    for (i, &val) in servo_raw.iter().enumerate() {
        let off = 4 + i * 2;
        payload[off..off + 2].copy_from_slice(&val.to_le_bytes());
    }
    payload[20] = port;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SERVO_OUTPUT_RAW,
        CRC_EXTRA_SERVO_OUTPUT_RAW,
        &payload,
        out,
    )
}

/// 编码 `STATUSTEXT`（msg_id = 253, CRC_EXTRA = 83，基础载荷 51 字节：severity + text[50]）
pub fn encode_statustext(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    severity: u8,
    text: &str,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 51];
    payload[0] = severity;
    let bytes = text.as_bytes();
    let n = bytes.len().min(50);
    payload[1..1 + n].copy_from_slice(&bytes[..n]);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_STATUSTEXT,
        CRC_EXTRA_STATUSTEXT,
        &payload,
        out,
    )
}

// ============================================================================
// COMMAND_LONG (76) 与 COMMAND_ACK (77)
// ============================================================================

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (246)` 的自驾仪动作解析
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RebootAction {
    DoNothing,
    RebootAutopilot,
    ShutdownAutopilot,
    RebootToBootloader,
    Other(u8),
}

impl RebootAction {
    pub fn from_param1(param1: f32) -> Self {
        if !param1.is_finite() || param1 < 0.0 {
            return Self::DoNothing;
        }
        match (param1 + 0.5) as u8 {
            0 => Self::DoNothing,
            1 => Self::RebootAutopilot,
            2 => Self::ShutdownAutopilot,
            3 => Self::RebootToBootloader,
            v => Self::Other(v),
        }
    }
}

/// `COMMAND_LONG` 高层语义分类
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ParsedCommandLong {
    /// `MAV_CMD_COMPONENT_ARM_DISARM (400)`
    ArmDisarm { arm: bool, force: bool },
    /// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (246)`
    PreflightRebootShutdown {
        autopilot: RebootAction,
        companion_param2: u8,
    },
    /// `MAV_CMD_REQUEST_MESSAGE (512)`
    RequestMessage {
        message_id: u32,
        params: [f32; 5],
        response_target: u8,
    },
    /// 其他命令透传
    Other { command: u16, params: [f32; 7] },
}

/// 解码后的 `COMMAND_LONG` (msg 76)
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CommandLong {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub command: u16,
    pub confirmation: u8,
    pub params: [f32; 7],
}

impl CommandLong {
    /// 解析关键命令（ARM/DISARM、REBOOT/BOOTLOADER、REQUEST_MESSAGE）
    pub fn parse(&self) -> ParsedCommandLong {
        match self.command {
            MAV_CMD_COMPONENT_ARM_DISARM => ParsedCommandLong::ArmDisarm {
                arm: self.params[0] > 0.5,
                force: (self.params[1] - 21_196.0).abs() < 0.5,
            },
            MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN => ParsedCommandLong::PreflightRebootShutdown {
                autopilot: RebootAction::from_param1(self.params[0]),
                companion_param2: if self.params[1].is_finite() && self.params[1] >= 0.0 {
                    (self.params[1] + 0.5) as u8
                } else {
                    0
                },
            },
            MAV_CMD_REQUEST_MESSAGE => ParsedCommandLong::RequestMessage {
                message_id: if self.params[0].is_finite() && self.params[0] >= 0.0 {
                    (self.params[0] + 0.5) as u32
                } else {
                    0
                },
                params: [
                    self.params[1],
                    self.params[2],
                    self.params[3],
                    self.params[4],
                    self.params[5],
                ],
                response_target: if self.params[6].is_finite() && self.params[6] >= 0.0 {
                    (self.params[6] + 0.5) as u8
                } else {
                    0
                },
            },
            command => ParsedCommandLong::Other {
                command,
                params: self.params,
            },
        }
    }
}

/// 编码 `COMMAND_LONG`（msg_id = 76, CRC_EXTRA = 152，载荷 33 字节）
#[allow(clippy::too_many_arguments)]
pub fn encode_command_long(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    command: u16,
    confirmation: u8,
    params: [f32; 7],
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 33];
    for (i, p) in params.iter().enumerate() {
        let off = i * 4;
        payload[off..off + 4].copy_from_slice(&p.to_le_bytes());
    }
    payload[28..30].copy_from_slice(&command.to_le_bytes());
    payload[30] = target_system;
    payload[31] = target_component;
    payload[32] = confirmation;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_COMMAND_LONG,
        CRC_EXTRA_COMMAND_LONG,
        &payload,
        out,
    )
}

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

/// 编码 `COMMAND_ACK`（msg_id = 77, CRC_EXTRA = 143，基础 3 字节）
pub fn encode_command_ack(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    command: u16,
    result: u8,
    out: &mut [u8],
) -> Option<usize> {
    encode_command_ack_targeted(sys_id, comp_id, seq, command, result, 0, 0, out)
}

/// 编码带 MAVLink v2 目标地址扩展字段的 `COMMAND_ACK`（target 为 0 时自动零截断为 3 字节）
#[allow(clippy::too_many_arguments)]
pub fn encode_command_ack_targeted(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    command: u16,
    result: u8,
    target_system: u8,
    target_component: u8,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 10];
    payload[0..2].copy_from_slice(&command.to_le_bytes());
    payload[2] = result;
    // payload[3] = progress (0), payload[4..8] = result_param2 (0)
    payload[8] = target_system;
    payload[9] = target_component;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_COMMAND_ACK,
        CRC_EXTRA_COMMAND_ACK,
        &payload,
        out,
    )
}

// ============================================================================
// FILE_TRANSFER_PROTOCOL (110, CRC_EXTRA=84)
// ============================================================================

/// `FILE_TRANSFER_PROTOCOL` (msg 110) 254 字节载荷封装
#[derive(Copy, Clone, PartialEq, Eq)]
pub struct FileTransferProtocol {
    pub target_network: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub payload: [u8; 251],
}

impl fmt::Debug for FileTransferProtocol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FileTransferProtocol")
            .field("target_network", &self.target_network)
            .field("target_system", &self.target_system)
            .field("target_component", &self.target_component)
            .field("hdr", &&self.payload[..12])
            .finish()
    }
}

impl Default for FileTransferProtocol {
    fn default() -> Self {
        Self {
            target_network: 0,
            target_system: 0,
            target_component: 0,
            payload: [0u8; 251],
        }
    }
}

/// 编码 `FILE_TRANSFER_PROTOCOL`（msg_id = 110, CRC_EXTRA = 84，最大帧长 266 字节，自动尾零截断）
pub fn encode_file_transfer_protocol(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    ftp: &FileTransferProtocol,
    out: &mut [u8],
) -> Option<usize> {
    let mut wire = [0u8; 254];
    wire[0] = ftp.target_network;
    wire[1] = ftp.target_system;
    wire[2] = ftp.target_component;
    wire[3..254].copy_from_slice(&ftp.payload);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_FILE_TRANSFER_PROTOCOL,
        CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
        &wire,
        out,
    )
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

// ============================================================================
// 统一扩展入站 MAVLink v2 分发器（不破坏旧版 `InboundMavCommand`）
// ============================================================================

/// 扩展入站 MAVLink v2 消息集合（覆盖参数、命令与 MAVFTP）
///
/// 在零堆分配 `no_std` 环境中不使用 `Box`，因此允许 `FileTransferProtocol` 变体直接内联。
#[allow(clippy::large_enum_variant)]
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum InboundMavFrame {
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

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn sys_status_crc_and_wire_offsets() {
        let st = SysStatus {
            sensors_present: MAV_SYS_STATUS_SENSOR_3D_GYRO
                | MAV_SYS_STATUS_SENSOR_3D_ACCEL
                | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE,
            sensors_enabled: MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,
            sensors_health: MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL,
            load_dpercent: 320,
            voltage_battery_mv: 24_200,
            current_battery_ca: 150,
            battery_remaining_pct: 88,
            drop_rate_comm: 0,
            errors_comm: 0,
            errors_count: [0; 4],
        };
        let mut buf = [0u8; 64];
        let n = encode_sys_status(1, 1, 5, &st, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_SYS_STATUS, CRC_EXTRA_SYS_STATUS);
        assert_eq!(buf[1], 31); // battery_remaining = 88 != 0 -> full 31 bytes
        assert_eq!(u16::from_le_bytes([buf[22], buf[23]]), 320);
        assert_eq!(u16::from_le_bytes([buf[24], buf[25]]), 24_200);
        assert_eq!(i16::from_le_bytes([buf[26], buf[27]]), 150);
        assert_eq!(buf[40] as i8, 88);
    }

    #[test]
    fn scaled_imu_crc_and_v2_temperature_extension() {
        let imu = ScaledImu {
            time_boot_ms: 12_345,
            acc_mg: [12, -34, -1000],
            gyro_mrad_s: [5, -6, 7],
            mag_mgauss: [220, -40, 410],
            temperature_cdegc: 3450,
        };
        let mut buf = [0u8; 64];
        let n = encode_scaled_imu(1, 1, 1, &imu, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_SCALED_IMU, CRC_EXTRA_SCALED_IMU);
        assert_eq!(buf[1], 24);
        assert_eq!(i16::from_le_bytes([buf[32], buf[33]]), 3450);

        // 温度为 0 时 MAVLink v2 尾零截断回 22 字节基础载荷
        let imu_no_temp = ScaledImu {
            temperature_cdegc: 0,
            ..imu
        };
        let n2 = encode_scaled_imu(1, 1, 2, &imu_no_temp, &mut buf).unwrap();
        assert_valid_frame(&buf[..n2], MSG_ID_SCALED_IMU, CRC_EXTRA_SCALED_IMU);
        assert_eq!(buf[1], 22);
    }

    #[test]
    fn scaled_pressure_servo_output_and_statustext_crc() {
        let mut buf = [0u8; 96];

        let n = encode_scaled_pressure(1, 1, 10, 5000, 1013.25, 0.0, 2650, &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_SCALED_PRESSURE, CRC_EXTRA_SCALED_PRESSURE);
        assert_eq!(buf[1], 14);
        assert!((f32::from_le_bytes(buf[14..18].try_into().unwrap()) - 1013.25).abs() < 1e-4);
        assert_eq!(i16::from_le_bytes([buf[22], buf[23]]), 2650);

        let pwm = [1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800];
        let n = encode_servo_output_raw(1, 1, 11, 999_000, 0, &pwm, &mut buf).unwrap();
        assert_valid_frame(
            &buf[..n],
            MSG_ID_SERVO_OUTPUT_RAW,
            CRC_EXTRA_SERVO_OUTPUT_RAW,
        );
        // port == 0 被 MAVLink v2 截断 -> 20 字节
        assert_eq!(buf[1], 20);
        assert_eq!(u16::from_le_bytes([buf[14], buf[15]]), 1100);
        assert_eq!(u16::from_le_bytes([buf[28], buf[29]]), 1800);

        let n =
            encode_statustext(1, 1, 12, MAV_SEVERITY_INFO, "RustPilot: Ready", &mut buf).unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_STATUSTEXT, CRC_EXTRA_STATUSTEXT);
        assert_eq!(buf[10], MAV_SEVERITY_INFO);
        assert_eq!(&buf[11..27], b"RustPilot: Ready");
        assert_eq!(buf[1], 17); // 1 severity + 16 chars (尾零全部截断)
    }

    #[test]
    fn command_long_decode_and_command_ack_encode() {
        let mut buf = [0u8; 64];

        // 1. ARM (400, param1=1.0, param2=21196.0 force)
        let n = encode_command_long(
            255,
            190,
            1,
            1,
            1,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            [1.0, 21_196.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        )
        .unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_COMMAND_LONG, CRC_EXTRA_COMMAND_LONG);
        let cmd = decode_command_long(&buf[..n]).unwrap();
        assert_eq!(cmd.src_sys_id, 255);
        assert_eq!(cmd.src_comp_id, 190);
        assert_eq!(
            cmd.parse(),
            ParsedCommandLong::ArmDisarm {
                arm: true,
                force: true
            }
        );

        // 2. REBOOT (246, param1=1.0) & BOOTLOADER (246, param1=3.0)
        for (p1, expected) in [
            (1.0, RebootAction::RebootAutopilot),
            (3.0, RebootAction::RebootToBootloader),
        ] {
            let n = encode_command_long(
                255,
                0,
                2,
                1,
                1,
                MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                0,
                [p1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                &mut buf,
            )
            .unwrap();
            let decoded = match decode_mavlink_v2_frame(&buf[..n]).unwrap() {
                InboundMavFrame::CommandLong(c) => c,
                _ => panic!("expected CommandLong"),
            };
            assert_eq!(
                decoded.parse(),
                ParsedCommandLong::PreflightRebootShutdown {
                    autopilot: expected,
                    companion_param2: 0,
                }
            );
        }

        // 3. REQUEST_MESSAGE (512, param1=148 AUTOPILOT_VERSION)
        let n = encode_command_long(
            255,
            0,
            3,
            1,
            1,
            MAV_CMD_REQUEST_MESSAGE,
            0,
            [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut buf,
        )
        .unwrap();
        let cmd = decode_command_long(&buf[..n]).unwrap();
        assert_eq!(
            cmd.parse(),
            ParsedCommandLong::RequestMessage {
                message_id: 148,
                params: [0.0; 5],
                response_target: 0,
            }
        );

        // 4. COMMAND_ACK
        let n = encode_command_ack(
            1,
            1,
            4,
            MAV_CMD_COMPONENT_ARM_DISARM,
            MAV_RESULT_ACCEPTED,
            &mut buf,
        )
        .unwrap();
        assert_valid_frame(&buf[..n], MSG_ID_COMMAND_ACK, CRC_EXTRA_COMMAND_ACK);
        assert_eq!(u16::from_le_bytes([buf[10], buf[11]]), 400);
        // result == 0 被 MAVLink v2 截断为 2 字节，若非零（如 DENIED=2）则保留 3 字节
        let n2 = encode_command_ack(
            1,
            1,
            5,
            MAV_CMD_COMPONENT_ARM_DISARM,
            MAV_RESULT_DENIED,
            &mut buf,
        )
        .unwrap();
        assert_valid_frame(&buf[..n2], MSG_ID_COMMAND_ACK, CRC_EXTRA_COMMAND_ACK);
        assert_eq!(buf[1], 3);
        assert_eq!(buf[12], MAV_RESULT_DENIED);
    }

    #[test]
    fn file_transfer_protocol_roundtrip_handles_zero_trimming() {
        let mut ftp = FileTransferProtocol {
            target_network: 0,
            target_system: 1,
            target_component: 1,
            payload: [0u8; 251],
        };
        // seq=7, session=0, opcode=ListDirectory(3), size=1, data="/"
        ftp.payload[0..2].copy_from_slice(&7u16.to_le_bytes());
        ftp.payload[3] = 3;
        ftp.payload[4] = 1;
        ftp.payload[12] = b'/';

        let mut frame = [0u8; 280];
        let n = encode_file_transfer_protocol(255, 190, 9, &ftp, &mut frame).unwrap();
        assert_valid_frame(
            &frame[..n],
            MSG_ID_FILE_TRANSFER_PROTOCOL,
            CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
        );
        // 尾零截断使实际帧远小于 266 字节
        assert!(n < 40);

        let (src_sys, src_comp, decoded) = decode_file_transfer_protocol(&frame[..n]).unwrap();
        assert_eq!(src_sys, 255);
        assert_eq!(src_comp, 190);
        assert_eq!(decoded, ftp);
    }

    #[test]
    fn crc_extra_constants_match_official_mavlink_xml_spec() {
        use crate::mavlink_crc_accumulate;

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

        assert_eq!(
            CRC_EXTRA_SYS_STATUS,
            compute_crc_extra(
                "SYS_STATUS",
                &[
                    ("uint32_t", "onboard_control_sensors_present", 0),
                    ("uint32_t", "onboard_control_sensors_enabled", 0),
                    ("uint32_t", "onboard_control_sensors_health", 0),
                    ("uint16_t", "load", 0),
                    ("uint16_t", "voltage_battery", 0),
                    ("int16_t", "current_battery", 0),
                    ("uint16_t", "drop_rate_comm", 0),
                    ("uint16_t", "errors_comm", 0),
                    ("uint16_t", "errors_count1", 0),
                    ("uint16_t", "errors_count2", 0),
                    ("uint16_t", "errors_count3", 0),
                    ("uint16_t", "errors_count4", 0),
                    ("int8_t", "battery_remaining", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_SCALED_IMU,
            compute_crc_extra(
                "SCALED_IMU",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("int16_t", "xacc", 0),
                    ("int16_t", "yacc", 0),
                    ("int16_t", "zacc", 0),
                    ("int16_t", "xgyro", 0),
                    ("int16_t", "ygyro", 0),
                    ("int16_t", "zgyro", 0),
                    ("int16_t", "xmag", 0),
                    ("int16_t", "ymag", 0),
                    ("int16_t", "zmag", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_SCALED_PRESSURE,
            compute_crc_extra(
                "SCALED_PRESSURE",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("float", "press_abs", 0),
                    ("float", "press_diff", 0),
                    ("int16_t", "temperature", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_SERVO_OUTPUT_RAW,
            compute_crc_extra(
                "SERVO_OUTPUT_RAW",
                &[
                    ("uint32_t", "time_usec", 0),
                    ("uint16_t", "servo1_raw", 0),
                    ("uint16_t", "servo2_raw", 0),
                    ("uint16_t", "servo3_raw", 0),
                    ("uint16_t", "servo4_raw", 0),
                    ("uint16_t", "servo5_raw", 0),
                    ("uint16_t", "servo6_raw", 0),
                    ("uint16_t", "servo7_raw", 0),
                    ("uint16_t", "servo8_raw", 0),
                    ("uint8_t", "port", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_COMMAND_LONG,
            compute_crc_extra(
                "COMMAND_LONG",
                &[
                    ("float", "param1", 0),
                    ("float", "param2", 0),
                    ("float", "param3", 0),
                    ("float", "param4", 0),
                    ("float", "param5", 0),
                    ("float", "param6", 0),
                    ("float", "param7", 0),
                    ("uint16_t", "command", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                    ("uint8_t", "confirmation", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_COMMAND_ACK,
            compute_crc_extra(
                "COMMAND_ACK",
                &[("uint16_t", "command", 0), ("uint8_t", "result", 0)]
            )
        );
        assert_eq!(
            CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
            compute_crc_extra(
                "FILE_TRANSFER_PROTOCOL",
                &[
                    ("uint8_t", "target_network", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                    ("uint8_t", "payload", 251),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_STATUSTEXT,
            compute_crc_extra(
                "STATUSTEXT",
                &[("uint8_t", "severity", 0), ("char", "text", 50)]
            )
        );
    }
}
