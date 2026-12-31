//! DataFlash 日志的数据模型：格式定义、字段值、事件与解析结果。

use std::collections::HashMap;

/// 单条 `FMT` 自描述消息格式定义
#[derive(Clone, Debug)]
pub struct FormatDef {
    pub msg_type: u8,
    pub msg_len: usize,
    pub name: String,
    pub format: Vec<char>,
    pub columns: Vec<String>,
}

/// 单个字段解码后的强类型值
#[derive(Clone, Debug)]
pub enum FieldValue {
    U64(u64),
    I64(i64),
    F64(f64),
    Text(String),
}

impl FieldValue {
    pub fn as_u64(&self) -> Option<u64> {
        match *self {
            Self::U64(v) => Some(v),
            Self::I64(v) if v >= 0 => Some(v as u64),
            Self::F64(v) if v.is_finite() && v >= 0.0 => Some(v as u64),
            _ => None,
        }
    }

    pub fn as_f32(&self) -> Option<f32> {
        match *self {
            Self::U64(v) => Some(v as f32),
            Self::I64(v) => Some(v as f32),
            Self::F64(v) => Some(v as f32),
            Self::Text(_) => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Text(s) => Some(s.as_str()),
            _ => None,
        }
    }
}

/// 从 DataFlash `.bin` 流中提取出的强类型核心传感器与参考事件
#[derive(Clone, Debug)]
pub enum LogEvent {
    Imu {
        time_us: u64,
        instance: u8,
        gyro_rad_s: [f32; 3],
        accel_mps2: [f32; 3],
    },
    Baro {
        time_us: u64,
        instance: u8,
        alt_m: f32,
        press_pa: f32,
        temp_c: f32,
    },
    Mag {
        time_us: u64,
        instance: u8,
        mag_ut: [f32; 3],
    },
    Att {
        time_us: u64,
        des_roll_deg: f32,
        roll_deg: f32,
        des_pitch_deg: f32,
        pitch_deg: f32,
        des_yaw_deg: f32,
        yaw_deg: f32,
    },
    Xkf1 {
        time_us: u64,
        core: u8,
        roll_deg: f32,
        pitch_deg: f32,
        yaw_deg: f32,
        vn: f32,
        ve: f32,
        vd: f32,
        pn: f32,
        pe: f32,
        pd: f32,
    },
    Parm {
        time_us: u64,
        name: String,
        value: f32,
    },
}

/// 日志记录计数统计
#[derive(Copy, Clone, Debug, Default)]
pub struct LogCounts {
    pub total_bytes: usize,
    pub total_packets: usize,
    pub fmt: usize,
    pub imu: usize,
    pub baro: usize,
    pub mag: usize,
    pub att: usize,
    pub xkf1: usize,
    pub parm: usize,
    pub skipped_bytes: usize,
}

/// 完整解析后的 DataFlash 日志结构体
#[derive(Clone, Debug, Default)]
pub struct ParsedLog {
    pub formats: HashMap<u8, FormatDef>,
    pub events: Vec<LogEvent>,
    pub params: HashMap<String, f32>,
    pub counts: LogCounts,
}
