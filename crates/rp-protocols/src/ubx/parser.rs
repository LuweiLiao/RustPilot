//! UBX 同步 / Fletcher-8 校验状态机与 `NAV-PVT` / `NAV-DOP` / `NAV-STATUS` 解码。

use rp_bus::TimestampUs;

use super::{
    GnssFix, NavDop, NavStatus, UbxMessage, UBX_CLASS_NAV, UBX_ID_NAV_DOP, UBX_ID_NAV_PVT,
    UBX_ID_NAV_STATUS, UBX_MAX_PAYLOAD, UBX_SYNC1, UBX_SYNC2,
};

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
