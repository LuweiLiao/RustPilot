//! 扩展消息结构体与入站帧枚举定义。

use super::{
    MAV_CMD_COMPONENT_ARM_DISARM, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, MAV_CMD_REQUEST_MESSAGE,
};
use core::fmt;

// 遥测数据结构与编码函数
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

// COMMAND_LONG (76) 与 COMMAND_ACK (77)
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

// FILE_TRANSFER_PROTOCOL (110, CRC_EXTRA=84)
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

// 统一扩展入站 MAVLink v2 分发器（不破坏旧版 `InboundMavCommand`）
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
