//! DataFlash 记录 ID、长度、事件常量与标准 `FMT` 描述表。

pub const DF_HEAD1: u8 = 0xA3;

pub const DF_HEAD2: u8 = 0x95;

pub const DF_MSG_FMT: u8 = 0x80; // 128: 格式自描述记录（长度 89 字节）

pub const DF_MSG_PARM: u8 = 0x81; // 129: 参数记录（长度 31 字节）

pub const DF_MSG_ATT: u8 = 0x82; // 130: 姿态记录（长度 35 字节）

pub const DF_MSG_IMU: u8 = 0x83; // 131: IMU 原始/滤波记录（长度 39 字节）

pub const DF_MSG_RCOU: u8 = 0x84; // 132: 执行器 PWM 输出记录（长度 19 字节）

pub const DF_MSG_BARO: u8 = 0x85; // 133: 气压计高度/气压/温度记录（长度 21 字节）

pub const DF_MSG_MAG: u8 = 0x86; // 134: 磁力计三轴磁场记录（长度 17 字节）

pub const DF_MSG_MSG: u8 = 0x87; // 135: 文本事件消息记录（长度 75 字节）

pub const DF_MSG_GPS: u8 = 0x88; // 136: GPS 定位记录（长度 38 字节）

pub const DF_MSG_MODE: u8 = 0x89; // 137: 飞行模式切换记录（长度 13 字节）

pub const DF_MSG_EV: u8 = 0x8A; // 138: 离散飞行事件记录（长度 12 字节）

pub const DF_MSG_VIBE: u8 = 0x8B; // 139: IMU 振动与削波统计记录（长度 27 字节）

pub const DF_MSG_XKF1: u8 = 0x8C; // 140: ESKF 姿态与速度状态记录（长度 35 字节）

pub const DF_LEN_FMT: usize = 89;

pub const DF_LEN_PARM: usize = 31;

pub const DF_LEN_ATT: usize = 35;

pub const DF_LEN_IMU: usize = 39;

pub const DF_LEN_RCOU: usize = 19;

pub const DF_LEN_BARO: usize = 21;

pub const DF_LEN_MAG: usize = 17;

pub const DF_LEN_MSG: usize = 75;

pub const DF_LEN_GPS: usize = 38;

pub const DF_LEN_MODE: usize = 13;

pub const DF_LEN_EV: usize = 12;

pub const DF_LEN_VIBE: usize = 27;

pub const DF_LEN_XKF1: usize = 35;

/// ArduPilot 标准 `EV` 事件 ID 常量
pub const DF_EV_ARMED: u8 = 10;

pub const DF_EV_DISARMED: u8 = 11;

pub const DF_EV_AUTO_ARMED: u8 = 15;

pub const DF_EV_LAND_COMPLETE_MAYBE: u8 = 17;

pub const DF_EV_LAND_COMPLETE: u8 = 18;

pub const DF_EV_SET_HOME: u8 = 25;

pub const DF_EV_NOT_LANDED: u8 = 28;

pub const DF_EV_EKF_ALT_RESET: u8 = 57;

/// DataFlash `FMT` 自描述规格条目
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DfFmtSpec {
    pub msg_type: u8,
    pub msg_len: u8,
    pub name: &'static str,
    pub format: &'static str,
    pub columns: &'static str,
}

/// RustPilot 完整标准 DataFlash `FMT` 描述表（首条必须是 `FMT` 自身）
pub const DF_STANDARD_FMTS: &[DfFmtSpec] = &[
    DfFmtSpec {
        msg_type: DF_MSG_FMT,
        msg_len: DF_LEN_FMT as u8,
        name: "FMT",
        format: "BBnNZ",
        columns: "Type,Length,Name,Format,Columns",
    },
    DfFmtSpec {
        msg_type: DF_MSG_PARM,
        msg_len: DF_LEN_PARM as u8,
        name: "PARM",
        format: "QNf",
        columns: "TimeUS,Name,Value",
    },
    DfFmtSpec {
        msg_type: DF_MSG_ATT,
        msg_len: DF_LEN_ATT as u8,
        name: "ATT",
        format: "Qffffff",
        columns: "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
    },
    DfFmtSpec {
        msg_type: DF_MSG_IMU,
        msg_len: DF_LEN_IMU as u8,
        name: "IMU",
        format: "QffffffI",
        columns: "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ,I",
    },
    DfFmtSpec {
        msg_type: DF_MSG_RCOU,
        msg_len: DF_LEN_RCOU as u8,
        name: "RCOU",
        format: "QHHHH",
        columns: "TimeUS,C1,C2,C3,C4",
    },
    DfFmtSpec {
        msg_type: DF_MSG_BARO,
        msg_len: DF_LEN_BARO as u8,
        name: "BARO",
        format: "Qffh",
        columns: "TimeUS,Alt,Press,Temp",
    },
    DfFmtSpec {
        msg_type: DF_MSG_MAG,
        msg_len: DF_LEN_MAG as u8,
        name: "MAG",
        format: "Qhhh",
        columns: "TimeUS,MagX,MagY,MagZ",
    },
    DfFmtSpec {
        msg_type: DF_MSG_MSG,
        msg_len: DF_LEN_MSG as u8,
        name: "MSG",
        format: "QZ",
        columns: "TimeUS,Message",
    },
    DfFmtSpec {
        msg_type: DF_MSG_GPS,
        msg_len: DF_LEN_GPS as u8,
        name: "GPS",
        format: "QBBBfiiiff",
        columns: "TimeUS,Status,NSats,Fix,HDop,Lat,Lng,Alt,Spd,VZ",
    },
    DfFmtSpec {
        msg_type: DF_MSG_MODE,
        msg_len: DF_LEN_MODE as u8,
        name: "MODE",
        format: "QBB",
        columns: "TimeUS,Mode,Rsn",
    },
    DfFmtSpec {
        msg_type: DF_MSG_EV,
        msg_len: DF_LEN_EV as u8,
        name: "EV",
        format: "QB",
        columns: "TimeUS,Id",
    },
    DfFmtSpec {
        msg_type: DF_MSG_VIBE,
        msg_len: DF_LEN_VIBE as u8,
        name: "VIBE",
        format: "QfffI",
        columns: "TimeUS,VibeX,VibeY,VibeZ,Clip",
    },
    DfFmtSpec {
        msg_type: DF_MSG_XKF1,
        msg_len: DF_LEN_XKF1 as u8,
        name: "XKF1",
        format: "Qffffff",
        columns: "TimeUS,Roll,Pitch,Yaw,VN,VE,VD",
    },
];
