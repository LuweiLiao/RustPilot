//! GCS 入站帧与 v0.4 高层命令的枚举定义。

use super::{
    MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt, MissionRequestList,
    ParamRequestRead, SetMode,
};
use crate::mavlink_ardupilot::{
    LogRequestData, LogRequestList, RcChannelsOverride, RequestDataStream, SetGpsGlobalOrigin,
    TimesyncMsg,
};
use crate::mavlink_ext::{CommandLong, FileTransferProtocol};

// 统一全量 GCS 入站帧分发器（完全兼容现有 InboundMavFrame 而不破坏其匹配）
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
