//! UBX 下行帧封装与 `CFG-RATE` / `CFG-MSG` 配置命令编码器。

use super::{
    ubx_checksum, UBX_CLASS_CFG, UBX_CLASS_NAV, UBX_ID_CFG_MSG, UBX_ID_CFG_RATE, UBX_ID_NAV_PVT,
    UBX_SYNC1, UBX_SYNC2,
};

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
