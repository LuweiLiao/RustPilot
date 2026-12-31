//! u-blox UBX 二进制流式 GNSS 解析器与本地 NED 投影（纯 `no_std`、零堆分配）。
//!
//! 严格对齐 u-blox M8 / M9 / F9 Interface Description：
//! - 同步头 `0xB5 0x62` + Fletcher-8 (`ck_a`, `ck_b`) 校验
//! - 支持 `NAV-PVT (0x01, 0x07)`（92 B）、`NAV-DOP (0x01, 0x04)`（18 B）、`NAV-STATUS (0x01, 0x03)`（16 B）
//! - 超过 128 B 的未知帧安全丢弃跳过且不失步
//! - [`GeoOrigin`] 提供 WGS-84 本地切平面（NED）投影
//! - 提供 `encode_ubx_frame` 与 `CFG-RATE`（10 Hz）/ `CFG-MSG`（启用 `NAV-PVT`）配置命令编码器
//!
//! 本文件只做门面、协议常量与解码消息类型，实现位于子模块。

use rp_bus::TimestampUs;

mod config;
mod geo;
mod parser;
#[cfg(test)]
mod tests;

pub use config::{
    encode_cfg_msg, encode_cfg_msg_nav_pvt, encode_cfg_rate, encode_cfg_rate_10hz, encode_ubx_frame,
};
pub use geo::{GeoOrigin, WGS84_RADIUS_M};
pub use parser::UbxParser;

/// UBX 同步头常量
pub const UBX_SYNC1: u8 = 0xB5;
pub const UBX_SYNC2: u8 = 0x62;

/// UBX 消息类别
pub const UBX_CLASS_NAV: u8 = 0x01;
pub const UBX_CLASS_CFG: u8 = 0x06;

/// UBX NAV 消息 ID
pub const UBX_ID_NAV_STATUS: u8 = 0x03;
pub const UBX_ID_NAV_DOP: u8 = 0x04;
pub const UBX_ID_NAV_PVT: u8 = 0x07;

/// UBX CFG 消息 ID
pub const UBX_ID_CFG_MSG: u8 = 0x01;
pub const UBX_ID_CFG_RATE: u8 = 0x08;

/// UBX 解析器内部载荷缓冲容量（字节）
pub const UBX_MAX_PAYLOAD: usize = 128;

/// 标准化 GNSS 定位解算快照
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct GnssFix {
    pub timestamp: TimestampUs,
    pub i_tow_ms: u32,
    /// 0=NoFix, 1=DR, 2=2D, 3=3D, 4=GNSS+DR, 5=TimeOnly
    pub fix_type: u8,
    pub num_sv: u8,
    /// 纬度（1e-7 度）
    pub lat_deg_1e7: i32,
    /// 经度（1e-7 度）
    pub lon_deg_1e7: i32,
    /// 海拔高 MSL（毫米）
    pub alt_msl_mm: i32,
    /// 椭球高 WGS-84（毫米）
    pub alt_ellipsoid_mm: i32,
    /// 本地 NED 速度 `[v_n, v_e, v_d]`（m/s）
    pub vel_ned_mps: [f32; 3],
    /// 2D 地速（m/s）
    pub ground_speed_mps: f32,
    /// 运动航向（度，0..360）
    pub heading_deg: f32,
    /// 水平精度估计（米）
    pub h_acc_m: f32,
    /// 垂直精度估计（米）
    pub v_acc_m: f32,
    /// 速度精度估计（m/s）
    pub s_acc_mps: f32,
    /// 位置精度衰减因子（PDOP）
    pub pdop: f32,
    /// 是否具备合法有效定位解（`gnssFixOK` 且至少 2D 定位）
    pub valid_fix: bool,
}

/// UBX `NAV-DOP (0x01, 0x04)` 精度衰减因子快照
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct NavDop {
    pub timestamp: TimestampUs,
    pub i_tow_ms: u32,
    pub gdop: f32,
    pub pdop: f32,
    pub tdop: f32,
    pub vdop: f32,
    pub hdop: f32,
    pub ndop: f32,
    pub edop: f32,
}

/// UBX `NAV-STATUS (0x01, 0x03)` 接收机定位状态快照
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NavStatus {
    pub timestamp: TimestampUs,
    pub i_tow_ms: u32,
    pub fix_type: u8,
    pub flags: u8,
    pub fix_stat: u8,
    pub flags2: u8,
    pub ttff_ms: u32,
    pub msss_ms: u32,
    pub gps_fix_ok: bool,
}

/// UBX 解码事件输出
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum UbxMessage {
    NavPvt(GnssFix),
    NavDop(NavDop),
    NavStatus(NavStatus),
    Other {
        msg_class: u8,
        msg_id: u8,
        payload_len: u16,
    },
}

/// 计算标准 UBX 8-bit Fletcher 校验和 `(ck_a, ck_b)`（覆盖 `[class, id, len_lo, len_hi, payload...]`）
pub fn ubx_checksum(data: &[u8]) -> (u8, u8) {
    let mut ck_a: u8 = 0;
    let mut ck_b: u8 = 0;
    for &b in data {
        ck_a = ck_a.wrapping_add(b);
        ck_b = ck_b.wrapping_add(ck_a);
    }
    (ck_a, ck_b)
}
