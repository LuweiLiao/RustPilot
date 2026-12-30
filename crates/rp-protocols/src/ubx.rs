//! u-blox UBX 二进制流式 GNSS 解析器与本地 NED 投影（纯 `no_std`、零堆分配）。
//!
//! 严格对齐 u-blox M8 / M9 / F9 Interface Description：
//! - 同步头 `0xB5 0x62` + Fletcher-8 (`ck_a`, `ck_b`) 校验
//! - 支持 `NAV-PVT (0x01, 0x07)`（92 B）、`NAV-DOP (0x01, 0x04)`（18 B）、`NAV-STATUS (0x01, 0x03)`（16 B）
//! - 超过 128 B 的未知帧安全丢弃跳过且不失步
//! - [`GeoOrigin`] 提供 WGS-84 本地切平面（NED）投影
//! - 提供 `encode_ubx_frame` 与 `CFG-RATE`（10 Hz）/ `CFG-MSG`（启用 `NAV-PVT`）配置命令编码器

use rp_bus::TimestampUs;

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

/// WGS-84 地球赤道半径（米）
pub const WGS84_RADIUS_M: f64 = 6_378_137.0;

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

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum ParseState {
    Sync1,
    Sync2,
    Class,
    Id,
    LenLo,
    LenHi,
    Payload,
    CkA,
    CkB,
}

/// u-blox UBX 二进制流式状态机解析器（零堆分配）
#[derive(Clone, Debug)]
pub struct UbxParser {
    state: ParseState,
    msg_class: u8,
    msg_id: u8,
    payload_len: u16,
    payload_idx: usize,
    payload: [u8; UBX_MAX_PAYLOAD],
    ck_a: u8,
    ck_b: u8,
    rx_ck_a: u8,
    last_fix: Option<GnssFix>,
    last_dop: Option<NavDop>,
    last_status: Option<NavStatus>,
    valid_frames: u32,
    checksum_errors: u32,
    oversized_frames: u32,
}

impl UbxParser {
    pub const fn new() -> Self {
        Self {
            state: ParseState::Sync1,
            msg_class: 0,
            msg_id: 0,
            payload_len: 0,
            payload_idx: 0,
            payload: [0u8; UBX_MAX_PAYLOAD],
            ck_a: 0,
            ck_b: 0,
            rx_ck_a: 0,
            last_fix: None,
            last_dop: None,
            last_status: None,
            valid_frames: 0,
            checksum_errors: 0,
            oversized_frames: 0,
        }
    }

    #[inline]
    pub const fn last_fix(&self) -> Option<GnssFix> {
        self.last_fix
    }

    #[inline]
    pub const fn last_dop(&self) -> Option<NavDop> {
        self.last_dop
    }

    #[inline]
    pub const fn last_status(&self) -> Option<NavStatus> {
        self.last_status
    }

    #[inline]
    pub const fn valid_frames(&self) -> u32 {
        self.valid_frames
    }

    #[inline]
    pub const fn checksum_errors(&self) -> u32 {
        self.checksum_errors
    }

    #[inline]
    pub const fn oversized_frames(&self) -> u32 {
        self.oversized_frames
    }

    #[inline(always)]
    fn update_ck(&mut self, byte: u8) {
        self.ck_a = self.ck_a.wrapping_add(byte);
        self.ck_b = self.ck_b.wrapping_add(self.ck_a);
    }

    /// 逐字节喂入 UBX 数据流，完整且通过 Fletcher-8 校验时返回 [`UbxMessage`]
    pub fn feed_byte(&mut self, byte: u8, now: TimestampUs) -> Option<UbxMessage> {
        match self.state {
            ParseState::Sync1 => {
                if byte == UBX_SYNC1 {
                    self.state = ParseState::Sync2;
                }
                None
            }
            ParseState::Sync2 => {
                if byte == UBX_SYNC2 {
                    self.state = ParseState::Class;
                    self.ck_a = 0;
                    self.ck_b = 0;
                } else if byte == UBX_SYNC1 {
                    self.state = ParseState::Sync2;
                } else {
                    self.state = ParseState::Sync1;
                }
                None
            }
            ParseState::Class => {
                self.msg_class = byte;
                self.update_ck(byte);
                self.state = ParseState::Id;
                None
            }
            ParseState::Id => {
                self.msg_id = byte;
                self.update_ck(byte);
                self.state = ParseState::LenLo;
                None
            }
            ParseState::LenLo => {
                self.payload_len = byte as u16;
                self.update_ck(byte);
                self.state = ParseState::LenHi;
                None
            }
            ParseState::LenHi => {
                self.payload_len |= (byte as u16) << 8;
                self.update_ck(byte);
                self.payload_idx = 0;
                if self.payload_len == 0 {
                    self.state = ParseState::CkA;
                } else {
                    self.state = ParseState::Payload;
                }
                None
            }
            ParseState::Payload => {
                self.update_ck(byte);
                if self.payload_idx < UBX_MAX_PAYLOAD {
                    self.payload[self.payload_idx] = byte;
                }
                self.payload_idx += 1;
                if self.payload_idx >= self.payload_len as usize {
                    self.state = ParseState::CkA;
                }
                None
            }
            ParseState::CkA => {
                self.rx_ck_a = byte;
                self.state = ParseState::CkB;
                None
            }
            ParseState::CkB => {
                self.state = ParseState::Sync1;
                if self.rx_ck_a != self.ck_a || byte != self.ck_b {
                    self.checksum_errors = self.checksum_errors.saturating_add(1);
                    return None;
                }
                self.valid_frames = self.valid_frames.saturating_add(1);
                if (self.payload_len as usize) > UBX_MAX_PAYLOAD {
                    self.oversized_frames = self.oversized_frames.saturating_add(1);
                    return Some(UbxMessage::Other {
                        msg_class: self.msg_class,
                        msg_id: self.msg_id,
                        payload_len: self.payload_len,
                    });
                }
                Some(self.decode_payload(now))
            }
        }
    }

    /// 便捷接口：仅在收到新 `NAV-PVT` 定位帧时返回 [`GnssFix`]
    pub fn feed_byte_fix(&mut self, byte: u8, now: TimestampUs) -> Option<GnssFix> {
        match self.feed_byte(byte, now) {
            Some(UbxMessage::NavPvt(fix)) => Some(fix),
            _ => None,
        }
    }

    fn decode_payload(&mut self, now: TimestampUs) -> UbxMessage {
        let len = self.payload_len as usize;
        match (self.msg_class, self.msg_id, len) {
            (UBX_CLASS_NAV, UBX_ID_NAV_PVT, 92) => {
                let p = &self.payload[..92];
                let i_tow_ms = read_u32_le(p, 0);
                let fix_type = p[20];
                let flags = p[21];
                let num_sv = p[23];
                let lon_deg_1e7 = read_i32_le(p, 24);
                let lat_deg_1e7 = read_i32_le(p, 28);
                let alt_ellipsoid_mm = read_i32_le(p, 32);
                let alt_msl_mm = read_i32_le(p, 36);
                let h_acc_m = (read_u32_le(p, 40) as f32) * 1e-3;
                let v_acc_m = (read_u32_le(p, 44) as f32) * 1e-3;
                let vel_n = (read_i32_le(p, 48) as f32) * 1e-3;
                let vel_e = (read_i32_le(p, 52) as f32) * 1e-3;
                let vel_d = (read_i32_le(p, 56) as f32) * 1e-3;
                let ground_speed_mps = (read_i32_le(p, 60) as f32) * 1e-3;
                let heading_deg = (read_i32_le(p, 64) as f32) * 1e-5;
                let s_acc_mps = (read_u32_le(p, 68) as f32) * 1e-3;
                let pdop = (read_u16_le(p, 76) as f32) * 0.01;
                let valid_fix = (flags & 0x01) != 0 && fix_type >= 2;

                let fix = GnssFix {
                    timestamp: now,
                    i_tow_ms,
                    fix_type,
                    num_sv,
                    lat_deg_1e7,
                    lon_deg_1e7,
                    alt_msl_mm,
                    alt_ellipsoid_mm,
                    vel_ned_mps: [vel_n, vel_e, vel_d],
                    ground_speed_mps,
                    heading_deg,
                    h_acc_m,
                    v_acc_m,
                    s_acc_mps,
                    pdop,
                    valid_fix,
                };
                self.last_fix = Some(fix);
                UbxMessage::NavPvt(fix)
            }
            (UBX_CLASS_NAV, UBX_ID_NAV_DOP, 18) => {
                let p = &self.payload[..18];
                let dop = NavDop {
                    timestamp: now,
                    i_tow_ms: read_u32_le(p, 0),
                    gdop: (read_u16_le(p, 4) as f32) * 0.01,
                    pdop: (read_u16_le(p, 6) as f32) * 0.01,
                    tdop: (read_u16_le(p, 8) as f32) * 0.01,
                    vdop: (read_u16_le(p, 10) as f32) * 0.01,
                    hdop: (read_u16_le(p, 12) as f32) * 0.01,
                    ndop: (read_u16_le(p, 14) as f32) * 0.01,
                    edop: (read_u16_le(p, 16) as f32) * 0.01,
                };
                self.last_dop = Some(dop);
                if let Some(fix) = &mut self.last_fix {
                    fix.pdop = dop.pdop;
                }
                UbxMessage::NavDop(dop)
            }
            (UBX_CLASS_NAV, UBX_ID_NAV_STATUS, 16) => {
                let p = &self.payload[..16];
                let fix_type = p[4];
                let flags = p[5];
                let gps_fix_ok = (flags & 0x01) != 0;
                let status = NavStatus {
                    timestamp: now,
                    i_tow_ms: read_u32_le(p, 0),
                    fix_type,
                    flags,
                    fix_stat: p[6],
                    flags2: p[7],
                    ttff_ms: read_u32_le(p, 8),
                    msss_ms: read_u32_le(p, 12),
                    gps_fix_ok,
                };
                self.last_status = Some(status);
                UbxMessage::NavStatus(status)
            }
            _ => UbxMessage::Other {
                msg_class: self.msg_class,
                msg_id: self.msg_id,
                payload_len: self.payload_len,
            },
        }
    }
}

impl Default for UbxParser {
    fn default() -> Self {
        Self::new()
    }
}

#[inline(always)]
fn read_u16_le(buf: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([buf[off], buf[off + 1]])
}

#[inline(always)]
fn read_u32_le(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

#[inline(always)]
fn read_i32_le(buf: &[u8], off: usize) -> i32 {
    i32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

// ============================================================================
// WGS-84 本地切平面（NED）投影
// ============================================================================

/// 纯安全 `no_std` 双精度余弦（在 `[-π/2, π/2]` 全纬度域误差 `< 1e-15`）
fn cos_f64(rad: f64) -> f64 {
    const PI: f64 = core::f64::consts::PI;
    const TWO_PI: f64 = core::f64::consts::TAU;
    const HALF_PI: f64 = core::f64::consts::FRAC_PI_2;

    if !rad.is_finite() {
        return 1.0;
    }
    let mut x = rad % TWO_PI;
    if x > PI {
        x -= TWO_PI;
    } else if x < -PI {
        x += TWO_PI;
    }
    let sign = if x > HALF_PI {
        x = PI - x;
        -1.0
    } else if x < -HALF_PI {
        x = -PI - x;
        -1.0
    } else {
        1.0
    };

    let x2 = x * x;
    // 1 - x^2/2! + x^4/4! - ... - x^18/18! (Horner 形式，精度 < 1e-15)
    let mut term = 1.0;
    let mut sum = 1.0;
    let mut k = 1u32;
    while k <= 9 {
        let denom = ((2 * k - 1) * (2 * k)) as f64;
        term = -term * x2 / denom;
        sum += term;
        k += 1;
    }
    sign * sum
}

/// 本地导航坐标系原点（WGS-84 经纬高 -> 本地切平面 NED）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GeoOrigin {
    pub lat0_1e7: i32,
    pub lon0_1e7: i32,
    pub alt0_mm: i32,
}

impl GeoOrigin {
    pub const fn new(lat0_1e7: i32, lon0_1e7: i32, alt0_mm: i32) -> Self {
        Self {
            lat0_1e7,
            lon0_1e7,
            alt0_mm,
        }
    }

    pub const fn from_fix(fix: &GnssFix) -> Self {
        Self {
            lat0_1e7: fix.lat_deg_1e7,
            lon0_1e7: fix.lon_deg_1e7,
            alt0_mm: fix.alt_msl_mm,
        }
    }

    /// 将 GNSS 定位点投影至本地 NED 切平面坐标 `[north_m, east_m, down_m]`（单位：米）
    pub fn gnss_to_local_ned(&self, fix: &GnssFix) -> [f32; 3] {
        const DEG_1E7_TO_RAD: f64 = (core::f64::consts::PI / 180.0) * 1e-7;

        let dlat_rad = ((fix.lat_deg_1e7 as i64) - (self.lat0_1e7 as i64)) as f64 * DEG_1E7_TO_RAD;
        let dlon_rad = ((fix.lon_deg_1e7 as i64) - (self.lon0_1e7 as i64)) as f64 * DEG_1E7_TO_RAD;
        let lat0_rad = (self.lat0_1e7 as f64) * DEG_1E7_TO_RAD;

        let north_m = dlat_rad * WGS84_RADIUS_M;
        let east_m = dlon_rad * WGS84_RADIUS_M * cos_f64(lat0_rad);
        let down_m = -(((fix.alt_msl_mm as i64) - (self.alt0_mm as i64)) as f64) * 1e-3;

        [north_m as f32, east_m as f32, down_m as f32]
    }
}

// ============================================================================
// UBX 帧编码与配置命令辅助器
// ============================================================================

/// 编码任意 UBX 二进制帧（`0xB5 0x62 + class + id + len_le16 + payload + ck_a + ck_b`），返回总帧长
pub fn encode_ubx_frame(
    msg_class: u8,
    msg_id: u8,
    payload: &[u8],
    out: &mut [u8],
) -> Option<usize> {
    if payload.len() > u16::MAX as usize {
        return None;
    }
    let total = payload.len() + 8;
    if out.len() < total {
        return None;
    }
    out[0] = UBX_SYNC1;
    out[1] = UBX_SYNC2;
    out[2] = msg_class;
    out[3] = msg_id;
    let len_le = (payload.len() as u16).to_le_bytes();
    out[4] = len_le[0];
    out[5] = len_le[1];
    out[6..6 + payload.len()].copy_from_slice(payload);
    let (ck_a, ck_b) = ubx_checksum(&out[2..6 + payload.len()]);
    out[6 + payload.len()] = ck_a;
    out[7 + payload.len()] = ck_b;
    Some(total)
}

/// 编码 UBX `CFG-RATE (0x06, 0x08)` 配置命令（14 字节）
///
/// `time_ref`: `0` = UTC, `1` = GPS time。
pub fn encode_cfg_rate(meas_rate_ms: u16, nav_rate: u16, time_ref: u16) -> [u8; 14] {
    let mut payload = [0u8; 6];
    payload[0..2].copy_from_slice(&meas_rate_ms.to_le_bytes());
    payload[2..4].copy_from_slice(&nav_rate.to_le_bytes());
    payload[4..6].copy_from_slice(&time_ref.to_le_bytes());
    let mut out = [0u8; 14];
    let _ = encode_ubx_frame(UBX_CLASS_CFG, UBX_ID_CFG_RATE, &payload, &mut out);
    out
}

/// 编码 10 Hz（`measRate = 100 ms, navRate = 1, timeRef = GPS`）`CFG-RATE` 配置帧
pub fn encode_cfg_rate_10hz() -> [u8; 14] {
    encode_cfg_rate(100, 1, 1)
}

/// 编码 UBX `CFG-MSG (0x06, 0x01)` 当前端口输出速率命令（11 字节）
pub fn encode_cfg_msg(msg_class: u8, msg_id: u8, rate: u8) -> [u8; 11] {
    let payload = [msg_class, msg_id, rate];
    let mut out = [0u8; 11];
    let _ = encode_ubx_frame(UBX_CLASS_CFG, UBX_ID_CFG_MSG, &payload, &mut out);
    out
}

/// 编码启用 `NAV-PVT` 输出的 `CFG-MSG` 配置帧（`rate = 1` 表示每个导航周期输出一次）
pub fn encode_cfg_msg_nav_pvt(rate: u8) -> [u8; 11] {
    encode_cfg_msg(UBX_CLASS_NAV, UBX_ID_NAV_PVT, rate)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_nav_pvt_payload(
        lat_1e7: i32,
        lon_1e7: i32,
        h_msl_mm: i32,
        vel_ned_mmps: [i32; 3],
    ) -> [u8; 92] {
        let mut p = [0u8; 92];
        p[0..4].copy_from_slice(&123_456_000u32.to_le_bytes()); // iTOW
        p[20] = 3; // 3D fix
        p[21] = 0x01; // gnssFixOK
        p[23] = 16; // numSV
        p[24..28].copy_from_slice(&lon_1e7.to_le_bytes());
        p[28..32].copy_from_slice(&lat_1e7.to_le_bytes());
        p[32..36].copy_from_slice(&(h_msl_mm + 18_500).to_le_bytes()); // height ellipsoid
        p[36..40].copy_from_slice(&h_msl_mm.to_le_bytes());
        p[40..44].copy_from_slice(&1_250u32.to_le_bytes()); // hAcc = 1.25 m
        p[44..48].copy_from_slice(&2_100u32.to_le_bytes()); // vAcc = 2.10 m
        p[48..52].copy_from_slice(&vel_ned_mmps[0].to_le_bytes());
        p[52..56].copy_from_slice(&vel_ned_mmps[1].to_le_bytes());
        p[56..60].copy_from_slice(&vel_ned_mmps[2].to_le_bytes());
        p[60..64].copy_from_slice(&15_000i32.to_le_bytes()); // gSpeed = 15.0 m/s
        p[64..68].copy_from_slice(&9_000_000i32.to_le_bytes()); // heading = 90.0 deg
        p[68..72].copy_from_slice(&350u32.to_le_bytes()); // sAcc = 0.35 m/s
        p[76..78].copy_from_slice(&145u16.to_le_bytes()); // pDOP = 1.45
        p
    }

    #[test]
    fn ubx_parses_nav_pvt_dop_and_status_with_noise() {
        let mut parser = UbxParser::new();

        // 喂入噪声（含孤立 0xB5）
        for &b in &[0x00, 0xB5, 0xB5, 0x01, 0xFF] {
            assert!(parser.feed_byte(b, TimestampUs(1)).is_none());
        }

        // 1) NAV-PVT
        let pvt_payload = build_nav_pvt_payload(399_042_000, 1_164_074_000, 52_000, [12_000, -3_500, -500]);
        let mut frame = [0u8; 110];
        let n = encode_ubx_frame(UBX_CLASS_NAV, UBX_ID_NAV_PVT, &pvt_payload, &mut frame).unwrap();
        let mut msg = None;
        for &b in &frame[..n] {
            if let Some(m) = parser.feed_byte(b, TimestampUs(500_000)) {
                msg = Some(m);
            }
        }
        let fix = match msg {
            Some(UbxMessage::NavPvt(f)) => f,
            other => panic!("expected NavPvt, got {other:?}"),
        };
        assert_eq!(fix.timestamp, TimestampUs(500_000));
        assert_eq!(fix.i_tow_ms, 123_456_000);
        assert_eq!(fix.fix_type, 3);
        assert_eq!(fix.num_sv, 16);
        assert_eq!(fix.lat_deg_1e7, 399_042_000);
        assert_eq!(fix.lon_deg_1e7, 1_164_074_000);
        assert_eq!(fix.alt_msl_mm, 52_000);
        assert_eq!(fix.alt_ellipsoid_mm, 70_500);
        assert!((fix.vel_ned_mps[0] - 12.0).abs() < 1e-4);
        assert!((fix.vel_ned_mps[1] - (-3.5)).abs() < 1e-4);
        assert!((fix.vel_ned_mps[2] - (-0.5)).abs() < 1e-4);
        assert!((fix.ground_speed_mps - 15.0).abs() < 1e-4);
        assert!((fix.heading_deg - 90.0).abs() < 1e-4);
        assert!((fix.h_acc_m - 1.25).abs() < 1e-4);
        assert!((fix.v_acc_m - 2.10).abs() < 1e-4);
        assert!((fix.s_acc_mps - 0.35).abs() < 1e-4);
        assert!((fix.pdop - 1.45).abs() < 1e-4);
        assert!(fix.valid_fix);

        // 2) NAV-DOP
        let mut dop_p = [0u8; 18];
        dop_p[0..4].copy_from_slice(&123_456_100u32.to_le_bytes());
        dop_p[4..6].copy_from_slice(&180u16.to_le_bytes()); // gdop = 1.80
        dop_p[6..8].copy_from_slice(&132u16.to_le_bytes()); // pdop = 1.32
        dop_p[10..12].copy_from_slice(&110u16.to_le_bytes()); // vdop = 1.10
        dop_p[12..14].copy_from_slice(&75u16.to_le_bytes()); // hdop = 0.75
        let n_dop = encode_ubx_frame(UBX_CLASS_NAV, UBX_ID_NAV_DOP, &dop_p, &mut frame).unwrap();
        let mut dop_msg = None;
        for &b in &frame[..n_dop] {
            if let Some(m) = parser.feed_byte(b, TimestampUs(600_000)) {
                dop_msg = Some(m);
            }
        }
        let dop = match dop_msg {
            Some(UbxMessage::NavDop(d)) => d,
            other => panic!("expected NavDop, got {other:?}"),
        };
        assert!((dop.pdop - 1.32).abs() < 1e-4);
        assert!((dop.hdop - 0.75).abs() < 1e-4);
        assert!((parser.last_fix().unwrap().pdop - 1.32).abs() < 1e-4);

        // 3) NAV-STATUS
        let mut st_p = [0u8; 16];
        st_p[0..4].copy_from_slice(&123_456_200u32.to_le_bytes());
        st_p[4] = 3;
        st_p[5] = 0x0D; // gpsFixOk + wknSet + towSet
        st_p[8..12].copy_from_slice(&28_500u32.to_le_bytes());
        st_p[12..16].copy_from_slice(&120_000u32.to_le_bytes());
        let n_st = encode_ubx_frame(UBX_CLASS_NAV, UBX_ID_NAV_STATUS, &st_p, &mut frame).unwrap();
        let mut st_msg = None;
        for &b in &frame[..n_st] {
            if let Some(m) = parser.feed_byte(b, TimestampUs(700_000)) {
                st_msg = Some(m);
            }
        }
        let st = match st_msg {
            Some(UbxMessage::NavStatus(s)) => s,
            other => panic!("expected NavStatus, got {other:?}"),
        };
        assert_eq!(st.fix_type, 3);
        assert!(st.gps_fix_ok);
        assert_eq!(st.ttff_ms, 28_500);
    }

    #[test]
    fn ubx_rejects_bad_checksum_and_skips_oversized_frames() {
        let mut parser = UbxParser::new();
        let mut frame = [0u8; 200];
        let payload = [0x42u8; 160];
        let n = encode_ubx_frame(UBX_CLASS_NAV, 0x35, &payload, &mut frame).unwrap();
        let mut res = None;
        for &b in &frame[..n] {
            res = parser.feed_byte(b, TimestampUs(10));
        }
        assert!(matches!(
            res,
            Some(UbxMessage::Other {
                msg_class: UBX_CLASS_NAV,
                msg_id: 0x35,
                payload_len: 160
            })
        ));
        assert_eq!(parser.oversized_frames(), 1);

        // 破坏校验和
        let mut bad = encode_cfg_rate_10hz();
        bad[13] ^= 0xFF;
        for &b in &bad {
            assert!(parser.feed_byte(b, TimestampUs(20)).is_none());
        }
        assert_eq!(parser.checksum_errors(), 1);
    }

    #[test]
    fn geo_origin_ned_projection_matches_wgs84() {
        // 原点在北纬 60° (cos 60° = 0.5), 东经 120°, 海拔 100 m
        let origin = GeoOrigin::new(600_000_000, 1_200_000_000, 100_000);
        // 向北 +0.001 deg (~111.319 m), 向东 +0.002 deg (~111.319 m 因为 cos 60° = 0.5), 升高 +25 m (down = -25 m)
        let fix = GnssFix {
            lat_deg_1e7: 600_010_000,
            lon_deg_1e7: 1_200_020_000,
            alt_msl_mm: 125_000,
            ..GnssFix::default()
        };
        let ned = origin.gnss_to_local_ned(&fix);
        assert!((ned[0] - 111.3195).abs() < 0.05, "north={}", ned[0]);
        assert!((ned[1] - 111.3195).abs() < 0.05, "east={}", ned[1]);
        assert!((ned[2] - (-25.0)).abs() < 1e-3, "down={}", ned[2]);

        // 原点自身应映射为 (0, 0, 0)
        let at_origin = GnssFix {
            lat_deg_1e7: origin.lat0_1e7,
            lon_deg_1e7: origin.lon0_1e7,
            alt_msl_mm: origin.alt0_mm,
            ..GnssFix::default()
        };
        assert_eq!(origin.gnss_to_local_ned(&at_origin), [0.0, 0.0, 0.0]);

        // 验证纯 no_std cos_f64 在关键纬度角上的精度（< 1e-12）
        assert!((cos_f64(0.0) - 1.0).abs() < 1e-14);
        assert!((cos_f64(core::f64::consts::FRAC_PI_3) - 0.5).abs() < 1e-14);
        assert!((cos_f64(-core::f64::consts::FRAC_PI_4) - core::f64::consts::FRAC_1_SQRT_2).abs() < 1e-14);
        assert!(cos_f64(core::f64::consts::FRAC_PI_2).abs() < 1e-14);
    }

    #[test]
    fn ubx_config_command_encoders_produce_valid_frames() {
        let rate10 = encode_cfg_rate_10hz();
        assert_eq!(&rate10[0..6], &[0xB5, 0x62, 0x06, 0x08, 0x06, 0x00]);
        assert_eq!(u16::from_le_bytes([rate10[6], rate10[7]]), 100);
        assert_eq!(u16::from_le_bytes([rate10[8], rate10[9]]), 1);
        assert_eq!(u16::from_le_bytes([rate10[10], rate10[11]]), 1);
        let (a, b) = ubx_checksum(&rate10[2..12]);
        assert_eq!((rate10[12], rate10[13]), (a, b));

        let msg_pvt = encode_cfg_msg_nav_pvt(1);
        assert_eq!(
            &msg_pvt[0..9],
            &[0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x01]
        );
        let (a2, b2) = ubx_checksum(&msg_pvt[2..9]);
        assert_eq!((msg_pvt[9], msg_pvt[10]), (a2, b2));
    }
}
