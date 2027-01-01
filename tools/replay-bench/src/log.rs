//! DataFlash 日志的数据模型：格式定义、字段值、事件与解析结果。

use std::collections::HashMap;

use rp_ap_compat::{DfRpki, DfRpko};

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
    /// `a` 字段：`int16[32]`
    Array(Vec<i16>),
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
            Self::Text(_) | Self::Array(_) => None,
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
    Gps(GpsFix),
    Rpki(DfRpki),
    Rpko(DfRpko),
}

/// 一帧 GNSS 定位
#[derive(Copy, Clone, Debug)]
pub struct GpsFix {
    pub time_us: u64,
    pub status: u8,
    pub lat_deg: f64,
    pub lng_deg: f64,
    pub alt_m: f64,
    pub speed_mps: f32,
    pub course_deg: Option<f32>,
    pub vz_mps: f32,
}

/// 由一条 `ISBH` 和若干 `ISBD` 拼成的高速采样批次（物理值 = 样本 / `mul`）
#[derive(Clone, Debug)]
pub struct IsbBatch {
    pub time_us: u64,
    pub batch_seq: u16,
    pub sensor_type: u8,
    pub instance: u8,
    pub mul: u16,
    pub sample_count: usize,
    pub sample_us: u64,
    pub sample_rate_hz: f32,
    pub x: Vec<i16>,
    pub y: Vec<i16>,
    pub z: Vec<i16>,
    /// 已接收的 `ISBD` 块数
    pub blocks: usize,
}

impl IsbBatch {
    pub fn is_complete(&self) -> bool {
        self.x.len() >= self.sample_count
    }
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
    pub gps: usize,
    pub isbh: usize,
    pub isbd: usize,
    pub rpki: usize,
    pub rpko: usize,
    /// 字段解码失败、`ISBD` 无法归属或批次不完整
    pub decode_errors: usize,
    pub skipped_bytes: usize,
}

/// 完整解析后的 DataFlash 日志结构体
#[derive(Clone, Debug, Default)]
pub struct ParsedLog {
    pub formats: HashMap<u8, FormatDef>,
    pub events: Vec<LogEvent>,
    pub params: HashMap<String, f32>,
    pub counts: LogCounts,
    pub isb_batches: Vec<IsbBatch>,
}
