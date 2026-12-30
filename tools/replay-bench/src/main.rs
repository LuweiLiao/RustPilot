#![forbid(unsafe_code)]

//! RustPilot 离线 ArduPilot DataFlash `.bin` 解析与 ESKF 精度基准回放工具。
//!
//! 特性：
//! - 零第三方外部解析库依赖，原生解析 `0xA3 0x95` 帧头与 `FMT (0x80)` 动态格式定义表；
//! - 兼容 ArduPilot 原厂及 `rp-ap-compat` 产出的 `IMU`/`BARO`/`MAG`/`ATT`/`XKF1`/`PARM` 记录；
//! - 将真实传感器流按时间轴回放至 `rp-estimator` 的 `EskfCore` 与 `ComplementaryEstimator`；
//! - 自动对照 `ATT` / `XKF1` 参考真值，计算 Roll/Pitch/Yaw/Alt 的 RMSE 与最大绝对误差报告。

use std::collections::HashMap;
use std::env;
use std::fs;
use std::process;

use rp_ap_compat::{DF_HEAD1, DF_HEAD2, DF_MSG_FMT};
use rp_bus::{ImuFiltered, ImuSample, TimestampUs};
use rp_estimator::{
    ComplementaryEstimator, EskfConfig, EskfCore, EskfFusionStats, MultiImuVoter, StateEstimator,
    VoterConfig,
};
use rp_math::{wrap_pi, BodyFrd, EulerRpy, Mps2, RadPerSec, Vec3};

const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

// ============================================================================
// 1. 原生 ArduPilot DataFlash `.bin` 动态格式解析器
// ============================================================================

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

fn trim_nul_ascii(slice: &[u8]) -> String {
    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    String::from_utf8_lossy(&slice[..end]).trim().to_string()
}

/// 按 ArduPilot DataFlash 格式字符解码单个字段并返回 `(FieldValue, 字节宽度)`
fn decode_field(payload: &[u8], offset: usize, fmt: char) -> Option<(FieldValue, usize)> {
    let rem = payload.get(offset..)?;
    match fmt {
        'b' => {
            let v = i8::from_le_bytes([*rem.first()?]);
            Some((FieldValue::I64(v as i64), 1))
        }
        'B' | 'M' => {
            let v = *rem.first()?;
            Some((FieldValue::U64(v as u64), 1))
        }
        'h' => {
            if rem.len() < 2 {
                return None;
            }
            let v = i16::from_le_bytes([rem[0], rem[1]]);
            Some((FieldValue::I64(v as i64), 2))
        }
        'H' => {
            if rem.len() < 2 {
                return None;
            }
            let v = u16::from_le_bytes([rem[0], rem[1]]);
            Some((FieldValue::U64(v as u64), 2))
        }
        'c' => {
            if rem.len() < 2 {
                return None;
            }
            let v = i16::from_le_bytes([rem[0], rem[1]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 2))
        }
        'C' => {
            if rem.len() < 2 {
                return None;
            }
            let v = u16::from_le_bytes([rem[0], rem[1]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 2))
        }
        'i' => {
            if rem.len() < 4 {
                return None;
            }
            let v = i32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]);
            Some((FieldValue::I64(v as i64), 4))
        }
        'I' => {
            if rem.len() < 4 {
                return None;
            }
            let v = u32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]);
            Some((FieldValue::U64(v as u64), 4))
        }
        'e' => {
            if rem.len() < 4 {
                return None;
            }
            let v = i32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 4))
        }
        'E' => {
            if rem.len() < 4 {
                return None;
            }
            let v = u32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 4))
        }
        'L' => {
            if rem.len() < 4 {
                return None;
            }
            let v = i32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64 * 1e-7;
            Some((FieldValue::F64(v), 4))
        }
        'f' => {
            if rem.len() < 4 {
                return None;
            }
            let v = f32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64;
            Some((FieldValue::F64(v), 4))
        }
        'd' => {
            if rem.len() < 8 {
                return None;
            }
            let v = f64::from_le_bytes([
                rem[0], rem[1], rem[2], rem[3], rem[4], rem[5], rem[6], rem[7],
            ]);
            Some((FieldValue::F64(v), 8))
        }
        'q' => {
            if rem.len() < 8 {
                return None;
            }
            let v = i64::from_le_bytes([
                rem[0], rem[1], rem[2], rem[3], rem[4], rem[5], rem[6], rem[7],
            ]);
            Some((FieldValue::I64(v), 8))
        }
        'Q' => {
            if rem.len() < 8 {
                return None;
            }
            let v = u64::from_le_bytes([
                rem[0], rem[1], rem[2], rem[3], rem[4], rem[5], rem[6], rem[7],
            ]);
            Some((FieldValue::U64(v), 8))
        }
        'n' => {
            if rem.len() < 4 {
                return None;
            }
            Some((FieldValue::Text(trim_nul_ascii(&rem[..4])), 4))
        }
        'N' => {
            if rem.len() < 16 {
                return None;
            }
            Some((FieldValue::Text(trim_nul_ascii(&rem[..16])), 16))
        }
        'Z' => {
            if rem.len() < 64 {
                return None;
            }
            Some((FieldValue::Text(trim_nul_ascii(&rem[..64])), 64))
        }
        'a' => {
            // ArduPilot int16[32] 固定数组（64 字节）
            if rem.len() < 64 {
                return None;
            }
            Some((FieldValue::Text(String::new()), 64))
        }
        _ => None,
    }
}

fn decode_record_fields(
    def: &FormatDef,
    payload: &[u8],
) -> Option<Vec<(String, char, FieldValue)>> {
    let mut out = Vec::with_capacity(def.format.len());
    let mut offset = 0usize;
    for (idx, &fmt_ch) in def.format.iter().enumerate() {
        let (val, width) = decode_field(payload, offset, fmt_ch)?;
        offset += width;
        let col_name = def.columns.get(idx).cloned().unwrap_or_default();
        out.push((col_name, fmt_ch, val));
    }
    Some(out)
}

fn find_u64(fields: &[(String, char, FieldValue)], name: &str) -> Option<u64> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| v.as_u64())
}

fn find_f32(fields: &[(String, char, FieldValue)], name: &str) -> Option<f32> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| v.as_f32())
}

fn find_f32_and_fmt(fields: &[(String, char, FieldValue)], name: &str) -> Option<(f32, char)> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, ch, v)| v.as_f32().map(|x| (x, *ch)))
}

fn find_str<'a>(fields: &'a [(String, char, FieldValue)], name: &str) -> Option<&'a str> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| v.as_str())
}

/// 解析完整的 ArduPilot DataFlash `.bin` 二进制流
pub fn parse_dataflash_bin(bytes: &[u8]) -> ParsedLog {
    let mut parsed = ParsedLog::default();
    parsed.counts.total_bytes = bytes.len();

    let mut pos = 0usize;
    while pos + 3 <= bytes.len() {
        if bytes[pos] != DF_HEAD1 || bytes[pos + 1] != DF_HEAD2 {
            pos += 1;
            parsed.counts.skipped_bytes += 1;
            continue;
        }

        let msg_type = bytes[pos + 2];

        // 1. FMT (0x80) 固定 89 字节自描述格式表
        if msg_type == DF_MSG_FMT {
            if pos + 89 > bytes.len() {
                parsed.counts.skipped_bytes += bytes.len() - pos;
                break;
            }
            let rec = &bytes[pos..pos + 89];
            let def_type = rec[3];
            let def_len = rec[4] as usize;
            let name = trim_nul_ascii(&rec[5..9]);
            let fmt_str = trim_nul_ascii(&rec[9..25]);
            let cols_str = trim_nul_ascii(&rec[25..89]);
            let columns: Vec<String> = if cols_str.is_empty() {
                Vec::new()
            } else {
                cols_str.split(',').map(|s| s.trim().to_string()).collect()
            };
            if def_len >= 3 {
                parsed.formats.insert(
                    def_type,
                    FormatDef {
                        msg_type: def_type,
                        msg_len: def_len,
                        name,
                        format: fmt_str.chars().collect(),
                        columns,
                    },
                );
            }
            parsed.counts.fmt += 1;
            parsed.counts.total_packets += 1;
            pos += 89;
            continue;
        }

        // 2. 查 FMT 动态格式表解析常规消息
        let Some(def) = parsed.formats.get(&msg_type).cloned() else {
            pos += 1;
            parsed.counts.skipped_bytes += 1;
            continue;
        };

        if def.msg_len < 3 || pos + def.msg_len > bytes.len() {
            parsed.counts.skipped_bytes += bytes.len() - pos;
            break;
        }

        let payload = &bytes[pos + 3..pos + def.msg_len];
        parsed.counts.total_packets += 1;
        pos += def.msg_len;

        let Some(fields) = decode_record_fields(&def, payload) else {
            continue;
        };

        let time_us = find_u64(&fields, "TimeUS").unwrap_or(0);
        match def.name.as_str() {
            "IMU" | "IMU2" | "IMU3" => {
                let default_inst = match def.name.as_str() {
                    "IMU2" => 1,
                    "IMU3" => 2,
                    _ => 0,
                };
                let instance = find_u64(&fields, "I").map(|v| v as u8).unwrap_or(default_inst);
                if let (Some(gx), Some(gy), Some(gz), Some(ax), Some(ay), Some(az)) = (
                    find_f32(&fields, "GyrX"),
                    find_f32(&fields, "GyrY"),
                    find_f32(&fields, "GyrZ"),
                    find_f32(&fields, "AccX"),
                    find_f32(&fields, "AccY"),
                    find_f32(&fields, "AccZ"),
                ) {
                    parsed.counts.imu += 1;
                    parsed.events.push(LogEvent::Imu {
                        time_us,
                        instance,
                        gyro_rad_s: [gx, gy, gz],
                        accel_mps2: [ax, ay, az],
                    });
                }
            }
            "BARO" | "BAR2" | "BAR3" => {
                let default_inst = match def.name.as_str() {
                    "BAR2" => 1,
                    "BAR3" => 2,
                    _ => 0,
                };
                let instance = find_u64(&fields, "I").map(|v| v as u8).unwrap_or(default_inst);
                if let Some(alt_m) = find_f32(&fields, "Alt") {
                    let press_pa = find_f32(&fields, "Press").unwrap_or(101_325.0);
                    let temp_c = match find_f32_and_fmt(&fields, "Temp") {
                        Some((t, 'h')) => t * 0.01,
                        Some((t, _)) => t,
                        None => 20.0,
                    };
                    parsed.counts.baro += 1;
                    parsed.events.push(LogEvent::Baro {
                        time_us,
                        instance,
                        alt_m,
                        press_pa,
                        temp_c,
                    });
                }
            }
            "MAG" | "MAG2" | "MAG3" => {
                let default_inst = match def.name.as_str() {
                    "MAG2" => 1,
                    "MAG3" => 2,
                    _ => 0,
                };
                let instance = find_u64(&fields, "I").map(|v| v as u8).unwrap_or(default_inst);
                if let (Some((mx, ch_x)), Some((my, _)), Some((mz, _))) = (
                    find_f32_and_fmt(&fields, "MagX"),
                    find_f32_and_fmt(&fields, "MagY"),
                    find_f32_and_fmt(&fields, "MagZ"),
                ) {
                    // ArduPilot 标准 MAG 记录以 int16 ('h') 毫高斯（mGauss）存储，1 uT = 10 mGauss
                    let norm = (mx * mx + my * my + mz * mz).sqrt();
                    let scale = if ch_x == 'h' || ch_x == 'i' || norm > 150.0 {
                        0.1
                    } else {
                        1.0
                    };
                    parsed.counts.mag += 1;
                    parsed.events.push(LogEvent::Mag {
                        time_us,
                        instance,
                        mag_ut: [mx * scale, my * scale, mz * scale],
                    });
                }
            }
            "ATT" => {
                if let (Some(roll), Some(pitch), Some(yaw)) = (
                    find_f32(&fields, "Roll"),
                    find_f32(&fields, "Pitch"),
                    find_f32(&fields, "Yaw"),
                ) {
                    let des_roll = find_f32(&fields, "DesRoll").unwrap_or(0.0);
                    let des_pitch = find_f32(&fields, "DesPitch").unwrap_or(0.0);
                    let des_yaw = find_f32(&fields, "DesYaw").unwrap_or(0.0);
                    parsed.counts.att += 1;
                    parsed.events.push(LogEvent::Att {
                        time_us,
                        des_roll_deg: des_roll,
                        roll_deg: roll,
                        des_pitch_deg: des_pitch,
                        pitch_deg: pitch,
                        des_yaw_deg: des_yaw,
                        yaw_deg: yaw,
                    });
                }
            }
            "XKF1" | "NKF1" => {
                let core = find_u64(&fields, "C").map(|v| v as u8).unwrap_or(0);
                if let (Some(roll), Some(pitch), Some(yaw)) = (
                    find_f32(&fields, "Roll"),
                    find_f32(&fields, "Pitch"),
                    find_f32(&fields, "Yaw"),
                ) {
                    let vn = find_f32(&fields, "VN").unwrap_or(0.0);
                    let ve = find_f32(&fields, "VE").unwrap_or(0.0);
                    let vd = find_f32(&fields, "VD").unwrap_or(0.0);
                    let pn = find_f32(&fields, "PN").unwrap_or(0.0);
                    let pe = find_f32(&fields, "PE").unwrap_or(0.0);
                    let pd = find_f32(&fields, "PD").unwrap_or(0.0);
                    parsed.counts.xkf1 += 1;
                    parsed.events.push(LogEvent::Xkf1 {
                        time_us,
                        core,
                        roll_deg: roll,
                        pitch_deg: pitch,
                        yaw_deg: yaw,
                        vn,
                        ve,
                        vd,
                        pn,
                        pe,
                        pd,
                    });
                }
            }
            "PARM" => {
                if let (Some(name), Some(value)) =
                    (find_str(&fields, "Name"), find_f32(&fields, "Value"))
                {
                    parsed.counts.parm += 1;
                    parsed.params.insert(name.to_string(), value);
                    parsed.events.push(LogEvent::Parm {
                        time_us,
                        name: name.to_string(),
                        value,
                    });
                }
            }
            _ => {}
        }
    }

    parsed
}

// ============================================================================
// 2. 离线回放与误差统计基准引擎
// ============================================================================

/// 回放引擎参数配置
#[derive(Clone, Debug)]
pub struct ReplayConfig {
    pub imu_instance: u8,
    pub baro_instance: u8,
    pub mag_instance: u8,
    /// 若日志包含多路 IMU，是否启用 `MultiImuVoter` 三冗余投票
    pub use_multi_imu_voter: bool,
    /// 手动覆盖磁偏角（弧度）；为 `None` 时自动从 `PARM[COMPASS_DEC]` 读取
    pub declination_override_rad: Option<f32>,
    /// 跳过起始预热收敛时间（秒）再统计 RMSE
    pub warmup_s: f32,
    pub baro_r_var: f32,
    pub mag_r_var: f32,
}

impl Default for ReplayConfig {
    fn default() -> Self {
        Self {
            imu_instance: 0,
            baro_instance: 0,
            mag_instance: 0,
            use_multi_imu_voter: false,
            declination_override_rad: None,
            warmup_s: 0.5,
            baro_r_var: 0.25,
            mag_r_var: 0.04,
        }
    }
}

#[derive(Copy, Clone, Debug, Default)]
struct ErrorAccumulator {
    count: usize,
    sum_sq_roll: f64,
    sum_sq_pitch: f64,
    sum_sq_yaw: f64,
    max_roll: f32,
    max_pitch: f32,
    max_yaw: f32,
    alt_count: usize,
    sum_sq_alt: f64,
    max_alt: f32,
}

impl ErrorAccumulator {
    fn push_att(&mut self, est: EulerRpy, ref_roll_deg: f32, ref_pitch_deg: f32, ref_yaw_deg: f32) {
        let e_r = (wrap_pi(est.roll - ref_roll_deg * DEG2RAD) * RAD2DEG).abs();
        let e_p = (wrap_pi(est.pitch - ref_pitch_deg * DEG2RAD) * RAD2DEG).abs();
        let e_y = (wrap_pi(est.yaw - ref_yaw_deg * DEG2RAD) * RAD2DEG).abs();

        self.count += 1;
        self.sum_sq_roll += (e_r as f64) * (e_r as f64);
        self.sum_sq_pitch += (e_p as f64) * (e_p as f64);
        self.sum_sq_yaw += (e_y as f64) * (e_y as f64);
        if e_r > self.max_roll {
            self.max_roll = e_r;
        }
        if e_p > self.max_pitch {
            self.max_pitch = e_p;
        }
        if e_y > self.max_yaw {
            self.max_yaw = e_y;
        }
    }

    fn push_alt(&mut self, est_alt_m: f32, ref_alt_m: f32) {
        let e_a = (est_alt_m - ref_alt_m).abs();
        self.alt_count += 1;
        self.sum_sq_alt += (e_a as f64) * (e_a as f64);
        if e_a > self.max_alt {
            self.max_alt = e_a;
        }
    }

    fn finalize(self) -> AccuracyMetrics {
        let att_n = self.count.max(1) as f64;
        let alt_n = self.alt_count.max(1) as f64;
        AccuracyMetrics {
            att_samples: self.count,
            alt_samples: self.alt_count,
            rmse_roll_deg: if self.count > 0 {
                (self.sum_sq_roll / att_n).sqrt() as f32
            } else {
                0.0
            },
            max_roll_deg: self.max_roll,
            rmse_pitch_deg: if self.count > 0 {
                (self.sum_sq_pitch / att_n).sqrt() as f32
            } else {
                0.0
            },
            max_pitch_deg: self.max_pitch,
            rmse_yaw_deg: if self.count > 0 {
                (self.sum_sq_yaw / att_n).sqrt() as f32
            } else {
                0.0
            },
            max_yaw_deg: self.max_yaw,
            rmse_alt_m: if self.alt_count > 0 {
                (self.sum_sq_alt / alt_n).sqrt() as f32
            } else {
                0.0
            },
            max_alt_m: self.max_alt,
        }
    }
}

/// 姿态与高度回放精度指标（RMSE 与最大绝对误差）
#[derive(Copy, Clone, Debug, Default)]
pub struct AccuracyMetrics {
    pub att_samples: usize,
    pub alt_samples: usize,
    pub rmse_roll_deg: f32,
    pub max_roll_deg: f32,
    pub rmse_pitch_deg: f32,
    pub max_pitch_deg: f32,
    pub rmse_yaw_deg: f32,
    pub max_yaw_deg: f32,
    pub rmse_alt_m: f32,
    pub max_alt_m: f32,
}

/// 完整离线回放基准报告
#[derive(Clone, Debug)]
pub struct ReplayReport {
    pub duration_s: f32,
    pub declination_rad: f32,
    pub eskf_metrics: AccuracyMetrics,
    pub comp_metrics: AccuracyMetrics,
    pub eskf_stats: EskfFusionStats,
    pub voter_switch_count: u32,
}

/// 将解析出的 DataFlash 日志流灌入 `EskfCore` 与 `ComplementaryEstimator` 并输出精度报告
pub fn run_replay(log: &ParsedLog, cfg: &ReplayConfig) -> ReplayReport {
    let decl_rad = cfg
        .declination_override_rad
        .or_else(|| log.params.get("COMPASS_DEC").copied())
        .unwrap_or(0.0);

    let mut eskf = EskfCore::new(EskfConfig::default());
    let mut comp = ComplementaryEstimator::new();
    let mut voter = MultiImuVoter::new(VoterConfig::default());

    let mut first_time_us: Option<u64> = None;
    let mut last_time_us: u64 = 0;
    let mut last_imu_us: Option<u64> = None;
    let mut comp_last_euler = EulerRpy::default();

    // 若日志存在参考真值，且无磁罗盘记录，在首帧参考出现时对齐不可观的初始航向基准
    let has_mag = log.counts.mag > 0;
    let mut aligned_yaw_once = false;
    let mut eskf_acc = ErrorAccumulator::default();
    let mut comp_acc = ErrorAccumulator::default();

    let warmup_us = (cfg.warmup_s.max(0.0) * 1e6) as u64;

    for ev in &log.events {
        let ev_time = match ev {
            LogEvent::Imu { time_us, .. }
            | LogEvent::Baro { time_us, .. }
            | LogEvent::Mag { time_us, .. }
            | LogEvent::Att { time_us, .. }
            | LogEvent::Xkf1 { time_us, .. }
            | LogEvent::Parm { time_us, .. } => *time_us,
        };
        if ev_time > 0 {
            if first_time_us.is_none() {
                first_time_us = Some(ev_time);
            }
            if ev_time > last_time_us {
                last_time_us = ev_time;
            }
        }

        match *ev {
            LogEvent::Imu {
                time_us,
                instance,
                gyro_rad_s,
                accel_mps2,
            } => {
                let sample = ImuSample {
                    imu_id: instance,
                    sample_time: TimestampUs(time_us),
                    gyro: Vec3::<BodyFrd, RadPerSec>::new(
                        gyro_rad_s[0],
                        gyro_rad_s[1],
                        gyro_rad_s[2],
                    ),
                    accel: Vec3::<BodyFrd, Mps2>::new(accel_mps2[0], accel_mps2[1], accel_mps2[2]),
                    temp_c: 35.0,
                    accel_clipped: false,
                };

                let selected = if cfg.use_multi_imu_voter {
                    voter.push_sample(sample);
                    if instance != cfg.imu_instance {
                        continue;
                    }
                    voter.vote(TimestampUs(time_us)).sample
                } else {
                    if instance != cfg.imu_instance {
                        continue;
                    }
                    sample
                };

                let dt_s = match last_imu_us {
                    Some(prev) if time_us > prev => ((time_us - prev) as f32) * 1e-6,
                    _ => 0.005,
                };
                last_imu_us = Some(time_us);

                if (0.0002..=0.1).contains(&dt_s) {
                    eskf.predict_imu_at(TimestampUs(time_us), dt_s, selected.gyro, selected.accel);
                    let filt = ImuFiltered {
                        sample_time: TimestampUs(time_us),
                        gyro: selected.gyro,
                        accel: selected.accel,
                        delta_angle_rad: [
                            selected.gyro.x() * dt_s,
                            selected.gyro.y() * dt_s,
                            selected.gyro.z() * dt_s,
                        ],
                        delta_vel_mps: [
                            selected.accel.x() * dt_s,
                            selected.accel.y() * dt_s,
                            selected.accel.z() * dt_s,
                        ],
                        delta_dt_s: dt_s,
                        healthy: true,
                    };
                    comp_last_euler = comp.update_imu(&filt, dt_s).att_b2n.to_euler();
                }
            }
            LogEvent::Baro {
                instance, alt_m, ..
            } => {
                if instance == cfg.baro_instance {
                    let _ = eskf.fuse_baro(alt_m, cfg.baro_r_var);
                }
            }
            LogEvent::Mag {
                instance, mag_ut, ..
            } => {
                if instance == cfg.mag_instance {
                    let _ = eskf.fuse_mag(mag_ut, decl_rad, cfg.mag_r_var);
                }
            }
            LogEvent::Att {
                time_us,
                roll_deg,
                pitch_deg,
                yaw_deg,
                ..
            } => {
                if !aligned_yaw_once {
                    aligned_yaw_once = true;
                    let init_rpy = EulerRpy {
                        roll: roll_deg * DEG2RAD,
                        pitch: pitch_deg * DEG2RAD,
                        yaw: yaw_deg * DEG2RAD,
                    };
                    comp.set_initial_euler(init_rpy);
                    if !has_mag {
                        eskf.set_initial_euler(init_rpy);
                    }
                }
                let start = first_time_us.unwrap_or(0);
                if time_us.saturating_sub(start) >= warmup_us && last_imu_us.is_some() {
                    eskf_acc.push_att(eskf.euler(), roll_deg, pitch_deg, yaw_deg);
                    comp_acc.push_att(comp_last_euler, roll_deg, pitch_deg, yaw_deg);
                }
            }
            LogEvent::Xkf1 {
                time_us,
                core,
                roll_deg,
                pitch_deg,
                yaw_deg,
                pd,
                ..
            } => {
                if core != 0 {
                    continue;
                }
                if !aligned_yaw_once {
                    aligned_yaw_once = true;
                    let init_rpy = EulerRpy {
                        roll: roll_deg * DEG2RAD,
                        pitch: pitch_deg * DEG2RAD,
                        yaw: yaw_deg * DEG2RAD,
                    };
                    comp.set_initial_euler(init_rpy);
                    if !has_mag {
                        eskf.set_initial_euler(init_rpy);
                    }
                }
                let start = first_time_us.unwrap_or(0);
                if time_us.saturating_sub(start) >= warmup_us && last_imu_us.is_some() {
                    // 若日志无 ATT 则用 XKF1 评估姿态；始终用 XKF1 (-PD) 评估高度精度
                    if log.counts.att == 0 {
                        eskf_acc.push_att(eskf.euler(), roll_deg, pitch_deg, yaw_deg);
                        comp_acc.push_att(comp_last_euler, roll_deg, pitch_deg, yaw_deg);
                    }
                    eskf_acc.push_alt(eskf.altitude_m(), -pd);
                }
            }
            LogEvent::Parm { .. } => {}
        }
    }

    let duration_s = match first_time_us {
        Some(t0) if last_time_us >= t0 => ((last_time_us - t0) as f32) * 1e-6,
        _ => 0.0,
    };

    ReplayReport {
        duration_s,
        declination_rad: decl_rad,
        eskf_metrics: eskf_acc.finalize(),
        comp_metrics: comp_acc.finalize(),
        eskf_stats: eskf.stats(),
        voter_switch_count: voter.switch_count(),
    }
}

fn print_report(path: &str, log: &ParsedLog, rep: &ReplayReport) {
    println!("================================================================");
    println!("RustPilot DataFlash .bin Replay & ESKF Benchmark Report");
    println!("================================================================");
    println!("File        : {path}");
    println!(
        "Log summary : {} bytes | {} pkts | duration {:.2} s | skipped {} B",
        log.counts.total_bytes, log.counts.total_packets, rep.duration_s, log.counts.skipped_bytes
    );
    println!(
        "Records     : FMT={} PARM={} IMU={} BARO={} MAG={} ATT={} XKF1={}",
        log.counts.fmt,
        log.counts.parm,
        log.counts.imu,
        log.counts.baro,
        log.counts.mag,
        log.counts.att,
        log.counts.xkf1
    );
    println!(
        "ESKF fusion : predict={} baro={}/{} mag={}/{} gnss={}/{} (decl={:.2} deg)",
        rep.eskf_stats.imu_predict_count,
        rep.eskf_stats.baro_accepted,
        rep.eskf_stats.baro_rejected,
        rep.eskf_stats.mag_accepted,
        rep.eskf_stats.mag_rejected,
        rep.eskf_stats.gnss_accepted,
        rep.eskf_stats.gnss_rejected,
        rep.declination_rad * RAD2DEG
    );
    println!("----------------------------------------------------------------");
    println!(
        "{:<16} | {:>10} | {:>10} | {:>10} | {:>10}",
        "Estimator", "Roll(deg)", "Pitch(deg)", "Yaw(deg)", "Alt(m)"
    );
    println!("----------------------------------------------------------------");
    if rep.eskf_metrics.att_samples > 0 {
        println!(
            "{:<16} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2}",
            "EskfCore R/Max",
            rep.eskf_metrics.rmse_roll_deg,
            rep.eskf_metrics.max_roll_deg,
            rep.eskf_metrics.rmse_pitch_deg,
            rep.eskf_metrics.max_pitch_deg,
            rep.eskf_metrics.rmse_yaw_deg,
            rep.eskf_metrics.max_yaw_deg,
            rep.eskf_metrics.rmse_alt_m,
            rep.eskf_metrics.max_alt_m
        );
        println!(
            "{:<16} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>10}",
            "CompEst  R/Max",
            rep.comp_metrics.rmse_roll_deg,
            rep.comp_metrics.max_roll_deg,
            rep.comp_metrics.rmse_pitch_deg,
            rep.comp_metrics.max_pitch_deg,
            rep.comp_metrics.rmse_yaw_deg,
            rep.comp_metrics.max_yaw_deg,
            "N/A"
        );
        println!(
            "(evaluated on {} ATT/XKF1 attitude samples, {} altitude samples)",
            rep.eskf_metrics.att_samples, rep.eskf_metrics.alt_samples
        );
    } else {
        println!("No ATT or XKF1 reference records found in log; replay completed without RMSE.");
    }
    println!("================================================================");
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 || args[1] == "--help" || args[1] == "-h" {
        eprintln!(
            "Usage: replay-bench <flight.bin> [--imu <id>] [--decl-deg <deg>] [--warmup-s <sec>] [--voter]"
        );
        process::exit(if args.len() < 2 { 1 } else { 0 });
    }

    let path = &args[1];
    let mut cfg = ReplayConfig::default();
    let mut i = 2usize;
    while i < args.len() {
        match args[i].as_str() {
            "--imu" if i + 1 < args.len() => {
                cfg.imu_instance = args[i + 1].parse().unwrap_or(0);
                i += 2;
            }
            "--decl-deg" if i + 1 < args.len() => {
                if let Ok(deg) = args[i + 1].parse::<f32>() {
                    cfg.declination_override_rad = Some(deg * DEG2RAD);
                }
                i += 2;
            }
            "--warmup-s" if i + 1 < args.len() => {
                if let Ok(w) = args[i + 1].parse::<f32>() {
                    cfg.warmup_s = w;
                }
                i += 2;
            }
            "--voter" => {
                cfg.use_multi_imu_voter = true;
                i += 1;
            }
            other => {
                eprintln!("Unknown option: {other}");
                process::exit(2);
            }
        }
    }

    let bytes = match fs::read(path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("Failed to read {path}: {e}");
            process::exit(1);
        }
    };

    let parsed = parse_dataflash_bin(&bytes);
    let report = run_replay(&parsed, &cfg);
    print_report(path, &parsed, &report);
}

// ============================================================================
// 3. 单元测试（覆盖 rp-ap-compat 编码互认、合成全传感器 .bin 回放精度与容错）
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use rp_ap_compat::{
        df_encode_att, df_encode_fmt, df_encode_parm, df_encode_rcou, DF_MSG_ATT, DF_MSG_IMU,
        DF_MSG_PARM, DF_MSG_RCOU,
    };
    use rp_math::{Quat, WorldNed};

    const MSG_BARO: u8 = 0x85;
    const MSG_MAG: u8 = 0x86;
    const MSG_XKF1: u8 = 0x87;

    fn push_fmt(buf: &mut Vec<u8>, msg_type: u8, msg_len: u8, name: &str, fmt: &str, cols: &str) {
        let mut rec = [0u8; 89];
        df_encode_fmt(msg_type, msg_len, name, fmt, cols, &mut rec);
        buf.extend_from_slice(&rec);
    }

    fn push_imu(buf: &mut Vec<u8>, time_us: u64, inst: u8, gyro: [f32; 3], accel: [f32; 3]) {
        // 格式 QBffffff -> 总长 3 + 8 + 1 + 24 = 36
        buf.extend_from_slice(&[DF_HEAD1, DF_HEAD2, DF_MSG_IMU]);
        buf.extend_from_slice(&time_us.to_le_bytes());
        buf.push(inst);
        for v in gyro {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        for v in accel {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }

    fn push_baro(buf: &mut Vec<u8>, time_us: u64, inst: u8, alt_m: f32, press_pa: f32, temp_c: f32) {
        // 格式 QBffc -> 总长 3 + 8 + 1 + 4 + 4 + 2 = 22
        buf.extend_from_slice(&[DF_HEAD1, DF_HEAD2, MSG_BARO]);
        buf.extend_from_slice(&time_us.to_le_bytes());
        buf.push(inst);
        buf.extend_from_slice(&alt_m.to_le_bytes());
        buf.extend_from_slice(&press_pa.to_le_bytes());
        let temp_centic = (temp_c * 100.0) as i16;
        buf.extend_from_slice(&temp_centic.to_le_bytes());
    }

    fn push_mag_mgauss(buf: &mut Vec<u8>, time_us: u64, inst: u8, mag_ut: [f32; 3]) {
        // ArduPilot 标准 MAG：格式 QBhhh (mGauss) -> 总长 3 + 8 + 1 + 6 = 18
        buf.extend_from_slice(&[DF_HEAD1, DF_HEAD2, MSG_MAG]);
        buf.extend_from_slice(&time_us.to_le_bytes());
        buf.push(inst);
        for v in mag_ut {
            let mg = (v * 10.0).round() as i16;
            buf.extend_from_slice(&mg.to_le_bytes());
        }
    }

    fn push_xkf1(
        buf: &mut Vec<u8>,
        time_us: u64,
        core: u8,
        roll_deg: f32,
        pitch_deg: f32,
        yaw_deg: f32,
        pd_m: f32,
    ) {
        // ArduPilot 风格 XKF1：格式 QBccCffffff -> 总长 3 + 8 + 1 + 2 + 2 + 2 + 24 = 42
        buf.extend_from_slice(&[DF_HEAD1, DF_HEAD2, MSG_XKF1]);
        buf.extend_from_slice(&time_us.to_le_bytes());
        buf.push(core);
        buf.extend_from_slice(&((roll_deg * 100.0).round() as i16).to_le_bytes());
        buf.extend_from_slice(&((pitch_deg * 100.0).round() as i16).to_le_bytes());
        let yaw_wrapped_0_360 = if yaw_deg < 0.0 { yaw_deg + 360.0 } else { yaw_deg };
        buf.extend_from_slice(&((yaw_wrapped_0_360 * 100.0).round() as u16).to_le_bytes());
        // VN, VE, VD, PN, PE, PD
        for v in [0.0f32, 0.0, 0.0, 0.0, 0.0, pd_m] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }

    #[test]
    fn test_parse_rp_ap_compat_bin_roundtrip() {
        let mut bin = Vec::new();
        push_fmt(
            &mut bin,
            DF_MSG_FMT,
            89,
            "FMT",
            "BBnNZ",
            "Type,Length,Name,Format,Columns",
        );
        push_fmt(&mut bin, DF_MSG_PARM, 31, "PARM", "QNf", "TimeUS,Name,Value");
        push_fmt(
            &mut bin,
            DF_MSG_ATT,
            35,
            "ATT",
            "Qffffff",
            "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
        );
        push_fmt(&mut bin, DF_MSG_RCOU, 19, "RCOU", "QHHHH", "TimeUS,C1,C2,C3,C4");

        let mut parm = [0u8; 31];
        df_encode_parm(1000, "COMPASS_DEC", 0.087_266, &mut parm);
        bin.extend_from_slice(&parm);

        let mut att = [0u8; 35];
        df_encode_att(2000, 1.0, 2.5, -1.0, -3.25, 45.0, 44.5, &mut att);
        bin.extend_from_slice(&att);

        let mut rcou = [0u8; 19];
        df_encode_rcou(3000, 1500, 1510, 1490, 1505, &mut rcou);
        bin.extend_from_slice(&rcou);

        let parsed = parse_dataflash_bin(&bin);
        assert_eq!(parsed.counts.fmt, 4);
        assert_eq!(parsed.counts.parm, 1);
        assert_eq!(parsed.counts.att, 1);
        assert_eq!(parsed.counts.skipped_bytes, 0);
        assert!((parsed.params["COMPASS_DEC"] - 0.087_266).abs() < 1e-5);

        let att_ev = parsed
            .events
            .iter()
            .find_map(|e| match *e {
                LogEvent::Att {
                    time_us,
                    roll_deg,
                    pitch_deg,
                    yaw_deg,
                    ..
                } => Some((time_us, roll_deg, pitch_deg, yaw_deg)),
                _ => None,
            })
            .expect("ATT event missing");
        assert_eq!(att_ev.0, 2000);
        assert!((att_ev.1 - 2.5).abs() < 1e-4);
        assert!((att_ev.2 - (-3.25)).abs() < 1e-4);
        assert!((att_ev.3 - 44.5).abs() < 1e-4);
    }

    #[test]
    fn test_synthetic_flight_bin_replay_achieves_high_eskf_accuracy() {
        let mut bin = Vec::new();
        push_fmt(
            &mut bin,
            DF_MSG_FMT,
            89,
            "FMT",
            "BBnNZ",
            "Type,Length,Name,Format,Columns",
        );
        push_fmt(&mut bin, DF_MSG_PARM, 31, "PARM", "QNf", "TimeUS,Name,Value");
        push_fmt(
            &mut bin,
            DF_MSG_IMU,
            36,
            "IMU",
            "QBffffff",
            "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ",
        );
        push_fmt(
            &mut bin,
            MSG_BARO,
            22,
            "BARO",
            "QBffc",
            "TimeUS,I,Alt,Press,Temp",
        );
        push_fmt(
            &mut bin,
            MSG_MAG,
            18,
            "MAG",
            "QBhhh",
            "TimeUS,I,MagX,MagY,MagZ",
        );
        push_fmt(
            &mut bin,
            DF_MSG_ATT,
            35,
            "ATT",
            "Qffffff",
            "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
        );
        push_fmt(
            &mut bin,
            MSG_XKF1,
            42,
            "XKF1",
            "QBccCffffff",
            "TimeUS,C,Roll,Pitch,Yaw,VN,VE,VD,PN,PE,PD",
        );

        let declination_rad = 6.0 * DEG2RAD;
        let mut parm = [0u8; 31];
        df_encode_parm(0, "COMPASS_DEC", declination_rad, &mut parm);
        bin.extend_from_slice(&parm);

        // 真实地磁场（水平 28 uT 东偏 6°，垂直 38 uT）
        let mag_ned: Vec3<WorldNed, rp_math::Dimensionless> = Vec3::new(
            28.0 * declination_rad.cos(),
            28.0 * declination_rad.sin(),
            38.0,
        );

        // 合成 6 秒、200 Hz 动态机动飞行：平滑滚转/俯仰/偏航角速率 + 平滑爬升至 8 m
        let dt = 0.005f32;
        let mut true_att: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
            roll: 0.0,
            pitch: 0.0,
            yaw: 35.0 * DEG2RAD,
        });
        let mut true_alt = 0.0f32;
        let mut true_vz_up = 0.0f32;

        for step in 0..1200u64 {
            let t = (step as f32) * dt;
            let time_us = (step + 1) * 5_000;

            // 前 1 秒悬停稳定，随后柔和三维机动 + 垂直爬升
            let (wx, wy, wz, az_up) = if t < 1.0 {
                (0.0, 0.0, 0.0, 0.0)
            } else if t < 4.0 {
                let s = t - 1.0;
                (
                    0.20 * (1.2 * s).sin(),
                    0.15 * (0.9 * s).cos(),
                    0.25,
                    if s < 1.5 { 1.0 } else { -1.0 },
                )
            } else {
                (0.0, 0.0, 0.0, 0.0)
            };

            let omega = Vec3::<BodyFrd, RadPerSec>::new(wx, wy, wz);
            true_att = true_att.integrate_body_rate(omega, dt);
            true_vz_up += az_up * dt;
            true_alt += true_vz_up * dt;

            // NED 真实加速度 = (0, 0, -az_up)，比力 = R^T * (a_ned - g_ned) = R^T * (0, 0, -az_up - g)
            let specific_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, -az_up - 9.80665);
            let accel_body = true_att.inverse().transform(specific_ned);

            push_imu(&mut bin, time_us, 0, omega.raw, accel_body.raw);

            // 50 Hz 气压计、磁罗盘、ATT 与 XKF1 参考真值
            if step % 4 == 0 {
                push_baro(&mut bin, time_us, 0, true_alt, 101_325.0 - true_alt * 12.0, 22.5);
                let mag_body = true_att.inverse().transform(mag_ned).raw;
                push_mag_mgauss(&mut bin, time_us, 0, mag_body);

                let rpy = true_att.to_euler();
                let mut att = [0u8; 35];
                df_encode_att(
                    time_us,
                    0.0,
                    rpy.roll * RAD2DEG,
                    0.0,
                    rpy.pitch * RAD2DEG,
                    0.0,
                    rpy.yaw * RAD2DEG,
                    &mut att,
                );
                bin.extend_from_slice(&att);

                push_xkf1(
                    &mut bin,
                    time_us,
                    0,
                    rpy.roll * RAD2DEG,
                    rpy.pitch * RAD2DEG,
                    rpy.yaw * RAD2DEG,
                    -true_alt,
                );
            }
        }

        let parsed = parse_dataflash_bin(&bin);
        assert_eq!(parsed.counts.imu, 1200);
        assert_eq!(parsed.counts.baro, 300);
        assert_eq!(parsed.counts.mag, 300);
        assert_eq!(parsed.counts.att, 300);
        assert_eq!(parsed.counts.xkf1, 300);
        assert_eq!(parsed.counts.skipped_bytes, 0);

        let cfg = ReplayConfig {
            warmup_s: 1.0,
            ..Default::default()
        };
        let report = run_replay(&parsed, &cfg);

        assert!(report.eskf_metrics.att_samples >= 200);
        assert!(report.eskf_metrics.alt_samples >= 200);
        assert!(
            report.eskf_metrics.rmse_roll_deg < 1.0,
            "ESKF roll RMSE too high: {:.3} deg",
            report.eskf_metrics.rmse_roll_deg
        );
        assert!(
            report.eskf_metrics.rmse_pitch_deg < 1.0,
            "ESKF pitch RMSE too high: {:.3} deg",
            report.eskf_metrics.rmse_pitch_deg
        );
        assert!(
            report.eskf_metrics.rmse_yaw_deg < 2.0,
            "ESKF yaw RMSE too high: {:.3} deg",
            report.eskf_metrics.rmse_yaw_deg
        );
        assert!(
            report.eskf_metrics.rmse_alt_m < 0.35,
            "ESKF alt RMSE too high: {:.3} m",
            report.eskf_metrics.rmse_alt_m
        );
        assert!(
            report.comp_metrics.rmse_roll_deg < 2.5 && report.comp_metrics.rmse_pitch_deg < 2.5,
            "ComplementaryEstimator RMSE too high: roll={:.3}, pitch={:.3}",
            report.comp_metrics.rmse_roll_deg,
            report.comp_metrics.rmse_pitch_deg
        );
    }

    #[test]
    fn test_parser_recovers_from_garbage_and_truncated_eof() {
        let mut bin = vec![0x00, 0xFF, 0xA3, 0x11, 0x55]; // 5 字节噪声前缀
        push_fmt(&mut bin, DF_MSG_PARM, 31, "PARM", "QNf", "TimeUS,Name,Value");
        let mut parm = [0u8; 31];
        df_encode_parm(500, "INS_GYRO_FILTER", 40.0, &mut parm);
        bin.extend_from_slice(&parm);
        // 截断的半帧尾巴
        bin.extend_from_slice(&[DF_HEAD1, DF_HEAD2, DF_MSG_PARM, 1, 2, 3]);

        let parsed = parse_dataflash_bin(&bin);
        assert_eq!(parsed.counts.parm, 1);
        assert!((parsed.params["INS_GYRO_FILTER"] - 40.0).abs() < 1e-5);
        assert_eq!(parsed.counts.skipped_bytes, 5 + 6);
    }

    #[test]
    fn test_parse_full_rp_ap_compat_standard_stream() {
        use rp_ap_compat::{
            df_encode_baro, df_encode_fmt_spec, df_encode_imu, df_encode_mag, df_encode_msg,
            DF_LEN_ATT, DF_LEN_BARO, DF_LEN_FMT, DF_LEN_IMU, DF_LEN_MAG, DF_LEN_MSG, DF_LEN_PARM,
            DF_STANDARD_FMTS,
        };

        let mut bin = Vec::new();
        for spec in DF_STANDARD_FMTS {
            let mut f = [0u8; DF_LEN_FMT];
            df_encode_fmt_spec(spec, &mut f);
            bin.extend_from_slice(&f);
        }

        let mut parm = [0u8; DF_LEN_PARM];
        df_encode_parm(1_000, "COMPASS_DEC", 0.0, &mut parm);
        bin.extend_from_slice(&parm);

        let mut msg = [0u8; DF_LEN_MSG];
        df_encode_msg(1_500, "RustPilot X7+ ESKF Bench", &mut msg);
        bin.extend_from_slice(&msg);

        // 编码 100 帧标准 rp-ap-compat IMU / BARO / MAG / ATT 流并端到端解析回放
        for k in 1..=100u64 {
            let ts = k * 5_000;
            let mut imu = [0u8; DF_LEN_IMU];
            df_encode_imu(ts, 0.0, 0.0, 0.0, 0.0, 0.0, -9.80665, 0, &mut imu);
            bin.extend_from_slice(&imu);

            if k % 4 == 0 {
                let mut baro = [0u8; DF_LEN_BARO];
                df_encode_baro(ts, 3.5, 101_283.0, 2650, &mut baro);
                bin.extend_from_slice(&baro);

                let mut mag = [0u8; DF_LEN_MAG];
                df_encode_mag(ts, 280, 0, 380, &mut mag);
                bin.extend_from_slice(&mag);

                let mut att = [0u8; DF_LEN_ATT];
                df_encode_att(ts, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, &mut att);
                bin.extend_from_slice(&att);
            }
        }

        let parsed = parse_dataflash_bin(&bin);
        assert_eq!(parsed.counts.fmt, DF_STANDARD_FMTS.len());
        assert_eq!(parsed.counts.imu, 100);
        assert_eq!(parsed.counts.baro, 25);
        assert_eq!(parsed.counts.mag, 25);
        assert_eq!(parsed.counts.att, 25);
        assert_eq!(parsed.counts.skipped_bytes, 0);

        // 验证 BARO 温度 cdegC ('h') 自动换算为 26.50 °C
        let first_baro = parsed
            .events
            .iter()
            .find_map(|e| match *e {
                LogEvent::Baro { alt_m, temp_c, .. } => Some((alt_m, temp_c)),
                _ => None,
            })
            .expect("BARO missing");
        assert!((first_baro.0 - 3.5).abs() < 1e-4);
        assert!((first_baro.1 - 26.5).abs() < 1e-3);

        let report = run_replay(
            &parsed,
            &ReplayConfig {
                warmup_s: 0.1,
                ..Default::default()
            },
        );
        assert!(report.eskf_metrics.rmse_roll_deg < 0.2);
        assert!(report.eskf_metrics.rmse_pitch_deg < 0.2);
        assert!(report.eskf_metrics.rmse_yaw_deg < 0.5);
    }
}
