//! 参数基础类型：元数据 `ParamMeta`（含 AP/SI 单位换算）、错误 `ParamError` 与 IEEE CRC32。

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

/// 参数访问错误
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ParamError {
    NotFound,
    OutOfRange,
    NonFinite,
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
