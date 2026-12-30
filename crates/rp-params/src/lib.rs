#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 双层参数系统：SI 强类型内核 + ArduPilot 兼容命名/单位映射层。
//!
//! - 地面站看到标准 ≤16 字节 ArduPilot 参数名及惯用单位（如 `WPNAV_SPEED` 为 cm/s）
//! - 飞控内核热路径直接读取强类型 SI 国际单位字段（零字符串查找、零堆分配）
//! - 内置 CRC32 校验帧格式，供内部 Flash A/B 双区与 FRAM 掉电安全持久化

pub mod journal;

/// 参数描述元数据（同时供运行时表与 `tools/param-meta-gen` 生成 `apm.pdef.xml`）
#[derive(Copy, Clone, Debug)]
pub struct ParamMeta {
    /// ArduPilot 兼容参数名（最长 16 ASCII 字节）
    pub ap_name: &'static str,
    /// 参数分组名（用于 `apm.pdef.xml` 归类）
    pub group: &'static str,
    /// 参数说明文本
    pub description: &'static str,
    /// 地面站展示单位（如 `"cm/s"`, `"Hz"`, `""`）
    pub ap_units: &'static str,
    /// 地面站侧最小值
    pub min: f32,
    /// 地面站侧最大值
    pub max: f32,
    /// 地面站侧默认值
    pub default_ap: f32,
    /// 地面站数值乘以 `scale_to_si` 得到内核 SI 单位数值
    pub scale_to_si: f32,
}

impl ParamMeta {
    #[inline(always)]
    pub fn ap_to_si(&self, ap_val: f32) -> f32 {
        ap_val * self.scale_to_si
    }

    #[inline(always)]
    pub fn si_to_ap(&self, si_val: f32) -> f32 {
        if self.scale_to_si != 0.0 {
            si_val / self.scale_to_si
        } else {
            si_val
        }
    }
}

/// 飞控内核强类型 SI 参数快照（热路径直接 O(1) 内存读取）
#[derive(Copy, Clone, Debug)]
pub struct CoreParams {
    // --- 姿态与角速率内环 (ATC_*) ---
    pub roll_rate_kp: f32,
    pub roll_rate_ki: f32,
    pub roll_rate_kd: f32,
    pub pitch_rate_kp: f32,
    pub pitch_rate_ki: f32,
    pub pitch_rate_kd: f32,
    pub yaw_rate_kp: f32,
    pub roll_angle_kp: f32,
    pub pitch_angle_kp: f32,

    // --- 导航参数 (WPNAV_*)，内核统一使用 m/s 与 m ---
    pub wpnav_speed_mps: f32,
    pub wpnav_radius_m: f32,

    // --- 传感与滤波 (INS_*) ---
    pub gyro_lpf_hz: f32,
    pub harmonic_notch_enable: bool,

    // --- 机型与控制分配 (FRAME_* / ALLOC_*) ---
    pub frame_class: u8,
    pub alloc_mode: u8,

    // --- 纯 Rust 脚本沙箱配置 (SCR_*) ---
    pub scr_enable: bool,
    pub scr_heap_size: u32,
    pub scr_vm_i_count: u32,

    // --- 电池保护 (BATT_*) ---
    pub batt_low_volt: f32,
    pub batt_crt_volt: f32,
}

impl Default for CoreParams {
    fn default() -> Self {
        Self {
            roll_rate_kp: 0.135,
            roll_rate_ki: 0.135,
            roll_rate_kd: 0.0036,
            pitch_rate_kp: 0.135,
            pitch_rate_ki: 0.135,
            pitch_rate_kd: 0.0036,
            yaw_rate_kp: 0.180,
            roll_angle_kp: 4.5,
            pitch_angle_kp: 4.5,
            wpnav_speed_mps: 5.0,
            wpnav_radius_m: 2.0,
            gyro_lpf_hz: 40.0,
            harmonic_notch_enable: true,
            frame_class: 1, // 1 = Quad, 7 = Tri/Tilt, 100+ = Custom
            alloc_mode: 0,  // 0 = Matrix, 1 = DynamicTilt, 2 = QP
            scr_enable: true,
            scr_heap_size: 262_144,
            scr_vm_i_count: 10_000,
            batt_low_volt: 21.6,
            batt_crt_volt: 20.4,
        }
    }
}

/// 静态 ArduPilot 兼容参数元数据表（按索引一一对应 MAVLink PARAM 协议）
pub const PARAM_TABLE: &[ParamMeta] = &[
    ParamMeta {
        ap_name: "ATC_RAT_RLL_P",
        group: "ATC",
        description: "Roll axis rate controller P gain",
        ap_units: "",
        min: 0.01,
        max: 1.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_RLL_I",
        group: "ATC",
        description: "Roll axis rate controller I gain",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_RLL_D",
        group: "ATC",
        description: "Roll axis rate controller D gain",
        ap_units: "",
        min: 0.0,
        max: 0.05,
        default_ap: 0.0036,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_PIT_P",
        group: "ATC",
        description: "Pitch axis rate controller P gain",
        ap_units: "",
        min: 0.01,
        max: 1.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_PIT_I",
        group: "ATC",
        description: "Pitch axis rate controller I gain",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_PIT_D",
        group: "ATC",
        description: "Pitch axis rate controller D gain",
        ap_units: "",
        min: 0.0,
        max: 0.05,
        default_ap: 0.0036,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_YAW_P",
        group: "ATC",
        description: "Yaw axis rate controller P gain",
        ap_units: "",
        min: 0.01,
        max: 2.0,
        default_ap: 0.180,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_ANG_RLL_P",
        group: "ATC",
        description: "Roll axis angle controller P gain",
        ap_units: "",
        min: 1.0,
        max: 12.0,
        default_ap: 4.5,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_ANG_PIT_P",
        group: "ATC",
        description: "Pitch axis angle controller P gain",
        ap_units: "",
        min: 1.0,
        max: 12.0,
        default_ap: 4.5,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "WPNAV_SPEED",
        group: "WPNAV",
        description: "Horizontal waypoint navigation speed (ArduPilot cm/s -> SI m/s)",
        ap_units: "cm/s",
        min: 20.0,
        max: 2500.0,
        default_ap: 500.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "WPNAV_RADIUS",
        group: "WPNAV",
        description: "Waypoint acceptance radius (ArduPilot cm -> SI m)",
        ap_units: "cm",
        min: 5.0,
        max: 1000.0,
        default_ap: 200.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "INS_GYRO_FILTER",
        group: "INS",
        description: "Gyro lowpass filter cutoff frequency",
        ap_units: "Hz",
        min: 5.0,
        max: 256.0,
        default_ap: 40.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_HNTCH_ENABLE",
        group: "INS",
        description: "Enable dynamic harmonic notch filter",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FRAME_CLASS",
        group: "FRAME",
        description: "Vehicle frame class (1=Quad, 7=Tri/Tilt, 100=Custom)",
        ap_units: "",
        min: 0.0,
        max: 255.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ALLOC_MODE",
        group: "ALLOC",
        description: "RustPilot control allocator mode (0=Matrix, 1=DynamicTilt, 2=QP)",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SCR_ENABLE",
        group: "SCR",
        description: "Enable pure-Rust sandboxed scripting engine (wasmi/piccolo)",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SCR_HEAP_SIZE",
        group: "SCR",
        description: "Static arena memory pool for pure-Rust script sandbox",
        ap_units: "B",
        min: 65536.0,
        max: 2097152.0,
        default_ap: 262144.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SCR_VM_I_COUNT",
        group: "SCR",
        description: "Per-cycle instruction fuel quota for script sandbox",
        ap_units: "",
        min: 1000.0,
        max: 500000.0,
        default_ap: 10000.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_LOW_VOLT",
        group: "BATT",
        description: "Low battery failsafe voltage threshold",
        ap_units: "V",
        min: 0.0,
        max: 100.0,
        default_ap: 21.6,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_CRT_VOLT",
        group: "BATT",
        description: "Critical battery failsafe voltage threshold",
        ap_units: "V",
        min: 0.0,
        max: 100.0,
        default_ap: 20.4,
        scale_to_si: 1.0,
    },
];

/// 参数访问错误
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ParamError {
    NotFound,
    OutOfRange,
    NonFinite,
}

impl CoreParams {
    pub const fn param_count() -> usize {
        PARAM_TABLE.len()
    }

    pub fn find_index(ap_name: &str) -> Option<usize> {
        PARAM_TABLE.iter().position(|p| p.ap_name == ap_name)
    }

    /// 按索引读取 ArduPilot 兼容单位下的数值（用于 MAVLink PARAM_VALUE）
    pub fn get_ap_by_index(&self, idx: usize) -> Option<(&'static ParamMeta, f32)> {
        let meta = PARAM_TABLE.get(idx)?;
        let si = match idx {
            0 => self.roll_rate_kp,
            1 => self.roll_rate_ki,
            2 => self.roll_rate_kd,
            3 => self.pitch_rate_kp,
            4 => self.pitch_rate_ki,
            5 => self.pitch_rate_kd,
            6 => self.yaw_rate_kp,
            7 => self.roll_angle_kp,
            8 => self.pitch_angle_kp,
            9 => self.wpnav_speed_mps,
            10 => self.wpnav_radius_m,
            11 => self.gyro_lpf_hz,
            12 => if self.harmonic_notch_enable { 1.0 } else { 0.0 },
            13 => self.frame_class as f32,
            14 => self.alloc_mode as f32,
            15 => if self.scr_enable { 1.0 } else { 0.0 },
            16 => self.scr_heap_size as f32,
            17 => self.scr_vm_i_count as f32,
            18 => self.batt_low_volt,
            19 => self.batt_crt_volt,
            _ => return None,
        };
        Some((meta, meta.si_to_ap(si)))
    }

    /// 按 ArduPilot 参数名写入（自动执行有限性检查、边界校验与 SI 单位转换）
    pub fn set_ap_by_name(&mut self, ap_name: &str, ap_val: f32) -> Result<usize, ParamError> {
        if !ap_val.is_finite() {
            return Err(ParamError::NonFinite);
        }
        let idx = Self::find_index(ap_name).ok_or(ParamError::NotFound)?;
        let meta = &PARAM_TABLE[idx];
        if ap_val < meta.min || ap_val > meta.max {
            return Err(ParamError::OutOfRange);
        }
        let si = meta.ap_to_si(ap_val);
        match idx {
            0 => self.roll_rate_kp = si,
            1 => self.roll_rate_ki = si,
            2 => self.roll_rate_kd = si,
            3 => self.pitch_rate_kp = si,
            4 => self.pitch_rate_ki = si,
            5 => self.pitch_rate_kd = si,
            6 => self.yaw_rate_kp = si,
            7 => self.roll_angle_kp = si,
            8 => self.pitch_angle_kp = si,
            9 => self.wpnav_speed_mps = si,
            10 => self.wpnav_radius_m = si,
            11 => self.gyro_lpf_hz = si,
            12 => self.harmonic_notch_enable = si >= 0.5,
            13 => self.frame_class = si as u8,
            14 => self.alloc_mode = si as u8,
            15 => self.scr_enable = si >= 0.5,
            16 => self.scr_heap_size = si as u32,
            17 => self.scr_vm_i_count = si as u32,
            18 => self.batt_low_volt = si,
            19 => self.batt_crt_volt = si,
            _ => return Err(ParamError::NotFound),
        }
        Ok(idx)
    }
}

/// 增量更新 IEEE CRC32 内部状态（初始状态 `0xFFFF_FFFF`，最终校验值需按位取反 `!state`）
pub fn crc32_ieee_update(mut state: u32, bytes: &[u8]) -> u32 {
    for &b in bytes {
        state ^= b as u32;
        for _ in 0..8 {
            let mask = (state & 1).wrapping_neg();
            state = (state >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    state
}

/// 标准 IEEE CRC32（供掉电安全参数日志校验）
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    !crc32_ieee_update(0xFFFF_FFFF, bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ap_unit_conversion_keeps_kernel_pure_si() {
        let mut p = CoreParams::default();
        assert!((p.wpnav_speed_mps - 5.0).abs() < 1e-6);
        let idx = p.set_ap_by_name("WPNAV_SPEED", 850.0).unwrap();
        assert!((p.wpnav_speed_mps - 8.5).abs() < 1e-6);
        let (_, ap_val) = p.get_ap_by_index(idx).unwrap();
        assert!((ap_val - 850.0).abs() < 1e-4);
    }

    #[test]
    fn ap_names_respect_mavlink_16_byte_limit() {
        for meta in PARAM_TABLE {
            assert!(
                meta.ap_name.len() <= 16,
                "param {} exceeds 16 bytes",
                meta.ap_name
            );
        }
    }

    #[test]
    fn rejects_nan_and_out_of_range() {
        let mut p = CoreParams::default();
        assert_eq!(p.set_ap_by_name("ATC_RAT_RLL_P", f32::NAN), Err(ParamError::NonFinite));
        assert_eq!(p.set_ap_by_name("ATC_RAT_RLL_P", 5.0), Err(ParamError::OutOfRange));
    }

    #[test]
    fn crc32_matches_standard_test_vector() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
    }
}
