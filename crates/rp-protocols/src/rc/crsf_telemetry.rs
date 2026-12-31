//! CRSF 下行遥测帧编码器：电池、姿态与飞行模式。

use super::crsf::{
    crc8_dvb_s2, CRSF_FRAMETYPE_ATTITUDE, CRSF_FRAMETYPE_BATTERY_SENSOR,
    CRSF_FRAMETYPE_FLIGHT_MODE, CRSF_SYNC_FC,
};

/// 编码 CRSF `BATTERY_SENSOR (0x08)` 遥测帧（固定 12 字节，含 CRC8-DVB-S2）
///
/// 载荷规范（大端）：`voltage (u16, 0.1 V)`、`current (u16, 0.1 A)`、`used_mah (u24, mAh)`、`remaining (u8, %)`。
pub fn encode_crsf_battery(
    voltage_v: f32,
    current_a: f32,
    used_mah: u32,
    remaining_pct: u8,
) -> [u8; 12] {
    let v_dv = if voltage_v.is_finite() && voltage_v > 0.0 {
        ((voltage_v * 10.0) + 0.5).min(u16::MAX as f32) as u16
    } else {
        0
    };
    let c_da = if current_a.is_finite() && current_a > 0.0 {
        ((current_a * 10.0) + 0.5).min(u16::MAX as f32) as u16
    } else {
        0
    };
    let mah = used_mah.min(0x00FF_FFFF);

    let mut frame = [0u8; 12];
    frame[0] = CRSF_SYNC_FC;
    frame[1] = 10; // type(1) + payload(8) + crc(1)
    frame[2] = CRSF_FRAMETYPE_BATTERY_SENSOR;
    frame[3..5].copy_from_slice(&v_dv.to_be_bytes());
    frame[5..7].copy_from_slice(&c_da.to_be_bytes());
    frame[7] = ((mah >> 16) & 0xFF) as u8;
    frame[8] = ((mah >> 8) & 0xFF) as u8;
    frame[9] = (mah & 0xFF) as u8;
    frame[10] = remaining_pct.min(100);
    frame[11] = crc8_dvb_s2(&frame[2..11]);
    frame
}

#[inline]
fn rad_to_crsf_i16(rad: f32) -> i16 {
    if !rad.is_finite() {
        return 0;
    }
    let scaled = rad * 10_000.0;
    let rounded = if scaled >= 0.0 {
        scaled + 0.5
    } else {
        scaled - 0.5
    };
    rounded.clamp(i16::MIN as f32, i16::MAX as f32) as i16
}

/// 编码 CRSF `ATTITUDE (0x1E)` 遥测帧（固定 10 字节，含 CRC8-DVB-S2）
///
/// 载荷严格遵循 TBS CRSF 官方字段序（大端）：`pitch, roll, yaw`（单位 `1e-4 rad`）。
pub fn encode_crsf_attitude(pitch_rad: f32, roll_rad: f32, yaw_rad: f32) -> [u8; 10] {
    let p = rad_to_crsf_i16(pitch_rad);
    let r = rad_to_crsf_i16(roll_rad);
    let y = rad_to_crsf_i16(yaw_rad);

    let mut frame = [0u8; 10];
    frame[0] = CRSF_SYNC_FC;
    frame[1] = 8; // type(1) + payload(6) + crc(1)
    frame[2] = CRSF_FRAMETYPE_ATTITUDE;
    frame[3..5].copy_from_slice(&p.to_be_bytes());
    frame[5..7].copy_from_slice(&r.to_be_bytes());
    frame[7..9].copy_from_slice(&y.to_be_bytes());
    frame[9] = crc8_dvb_s2(&frame[2..9]);
    frame
}

/// 编码 CRSF `FLIGHT_MODE (0x21)` 遥测帧（空字符结尾字符串 + CRC8-DVB-S2），返回写入总字节数
pub fn encode_crsf_flight_mode(mode: &str, out: &mut [u8]) -> Option<usize> {
    let bytes = mode.as_bytes();
    // CRSF 最大帧长 64 -> 最大载荷 60 -> 含 '\0' 字符串最长 59 字节
    let max_str_len = 59usize;
    let str_len = bytes.len().min(max_str_len);
    let payload_len = str_len + 1; // 末尾 '\0'
    let frame_len = payload_len + 2; // type + payload + crc
    let total_len = frame_len + 2; // sync + len + frame_len
    if out.len() < total_len {
        return None;
    }

    out[0] = CRSF_SYNC_FC;
    out[1] = frame_len as u8;
    out[2] = CRSF_FRAMETYPE_FLIGHT_MODE;
    out[3..3 + str_len].copy_from_slice(&bytes[..str_len]);
    out[3 + str_len] = 0x00;
    let crc_idx = 3 + payload_len;
    out[crc_idx] = crc8_dvb_s2(&out[2..crc_idx]);
    Some(total_len)
}
