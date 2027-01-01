//! DataFlash 各类记录的二进制编码函数。

use super::{
    DfFmtSpec, DF_HEAD1, DF_HEAD2, DF_LEN_ATT, DF_LEN_BARO, DF_LEN_EV, DF_LEN_FMT, DF_LEN_GPS,
    DF_LEN_IMU, DF_LEN_MAG, DF_LEN_MODE, DF_LEN_MSG, DF_LEN_PARM, DF_LEN_RCOU, DF_LEN_VIBE,
    DF_LEN_XKF1, DF_MSG_ATT, DF_MSG_BARO, DF_MSG_EV, DF_MSG_FMT, DF_MSG_GPS, DF_MSG_IMU,
    DF_MSG_MAG, DF_MSG_MODE, DF_MSG_MSG, DF_MSG_PARM, DF_MSG_RCOU, DF_MSG_VIBE, DF_MSG_XKF1,
};

fn copy_ascii_padded(dst: &mut [u8], src: &str) {
    dst.fill(0);
    let b = src.as_bytes();
    let n = b.len().min(dst.len());
    dst[..n].copy_from_slice(&b[..n]);
}

/// 按单个 ArduPilot DataFlash 格式字符返回对应字段字节宽度
pub const fn df_format_char_size(ch: u8) -> Option<usize> {
    match ch {
        b'b' | b'B' | b'M' => Some(1),
        b'h' | b'H' | b'c' | b'C' => Some(2),
        b'i' | b'I' | b'f' | b'e' | b'E' | b'L' | b'n' => Some(4),
        b'q' | b'Q' | b'd' => Some(8),
        b'N' => Some(16),
        b'Z' | b'a' => Some(64),
        _ => None,
    }
}

/// 计算某条格式串（含 3 字节帧头）的期望总字节长度
pub fn df_format_total_len(format: &str) -> Option<usize> {
    let mut total = 3usize;
    for &b in format.as_bytes() {
        total += df_format_char_size(b)?;
    }
    Some(total)
}

/// 编码一条 89 字节标准 ArduPilot `FMT` 自描述头
pub fn df_encode_fmt(
    msg_type: u8,
    msg_len: u8,
    name: &str,
    format: &str,
    columns: &str,
    out: &mut [u8; DF_LEN_FMT],
) {
    out.fill(0);
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_FMT;
    out[3] = msg_type;
    out[4] = msg_len;
    copy_ascii_padded(&mut out[5..9], name);
    copy_ascii_padded(&mut out[9..25], format);
    copy_ascii_padded(&mut out[25..89], columns);
}

/// 按 `DfFmtSpec` 编码一条 89 字节 `FMT` 头
pub fn df_encode_fmt_spec(spec: &DfFmtSpec, out: &mut [u8; DF_LEN_FMT]) {
    df_encode_fmt(
        spec.msg_type,
        spec.msg_len,
        spec.name,
        spec.format,
        spec.columns,
        out,
    );
}

/// 编码一条 `PARM`（格式 `QNf`，总长 3 + 8 + 16 + 4 = 31 字节）
pub fn df_encode_parm(time_us: u64, name: &str, value: f32, out: &mut [u8; DF_LEN_PARM]) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_PARM;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    copy_ascii_padded(&mut out[11..27], name);
    out[27..31].copy_from_slice(&value.to_le_bytes());
}

/// 编码一条 `ATT`（格式 `Qffffff`，单位度，总长 3 + 8 + 24 = 35 字节）
#[allow(clippy::too_many_arguments)]
pub fn df_encode_att(
    time_us: u64,
    des_roll_deg: f32,
    roll_deg: f32,
    des_pitch_deg: f32,
    pitch_deg: f32,
    des_yaw_deg: f32,
    yaw_deg: f32,
    out: &mut [u8; DF_LEN_ATT],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_ATT;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..15].copy_from_slice(&des_roll_deg.to_le_bytes());
    out[15..19].copy_from_slice(&roll_deg.to_le_bytes());
    out[19..23].copy_from_slice(&des_pitch_deg.to_le_bytes());
    out[23..27].copy_from_slice(&pitch_deg.to_le_bytes());
    out[27..31].copy_from_slice(&des_yaw_deg.to_le_bytes());
    out[31..35].copy_from_slice(&yaw_deg.to_le_bytes());
}

/// 编码一条 `IMU`（格式 `QffffffI`，角速度 rad/s，加速度 m/s²，总长 3 + 8 + 24 + 4 = 39 字节）
#[allow(clippy::too_many_arguments)]
pub fn df_encode_imu(
    time_us: u64,
    gyr_x: f32,
    gyr_y: f32,
    gyr_z: f32,
    acc_x: f32,
    acc_y: f32,
    acc_z: f32,
    instance: u32,
    out: &mut [u8; DF_LEN_IMU],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_IMU;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..15].copy_from_slice(&gyr_x.to_le_bytes());
    out[15..19].copy_from_slice(&gyr_y.to_le_bytes());
    out[19..23].copy_from_slice(&gyr_z.to_le_bytes());
    out[23..27].copy_from_slice(&acc_x.to_le_bytes());
    out[27..31].copy_from_slice(&acc_y.to_le_bytes());
    out[31..35].copy_from_slice(&acc_z.to_le_bytes());
    out[35..39].copy_from_slice(&instance.to_le_bytes());
}

/// 编码一条 `RCOU`（格式 `QHHHH`，4 通道 PWM，总长 3 + 8 + 8 = 19 字节）
pub fn df_encode_rcou(
    time_us: u64,
    c1: u16,
    c2: u16,
    c3: u16,
    c4: u16,
    out: &mut [u8; DF_LEN_RCOU],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_RCOU;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..13].copy_from_slice(&c1.to_le_bytes());
    out[13..15].copy_from_slice(&c2.to_le_bytes());
    out[15..17].copy_from_slice(&c3.to_le_bytes());
    out[17..19].copy_from_slice(&c4.to_le_bytes());
}

/// 编码一条 `BARO`（格式 `Qffh`，海拔 m、绝对气压 Pa、温度 cdegC，总长 3 + 8 + 4 + 4 + 2 = 21 字节）
pub fn df_encode_baro(
    time_us: u64,
    alt_m: f32,
    press_pa: f32,
    temp_cdegc: i16,
    out: &mut [u8; DF_LEN_BARO],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_BARO;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..15].copy_from_slice(&alt_m.to_le_bytes());
    out[15..19].copy_from_slice(&press_pa.to_le_bytes());
    out[19..21].copy_from_slice(&temp_cdegc.to_le_bytes());
}

/// 编码一条 `MAG`（格式 `Qhhh`，磁场 mGauss，总长 3 + 8 + 6 = 17 字节）
pub fn df_encode_mag(time_us: u64, mag_x: i16, mag_y: i16, mag_z: i16, out: &mut [u8; DF_LEN_MAG]) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_MAG;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..13].copy_from_slice(&mag_x.to_le_bytes());
    out[13..15].copy_from_slice(&mag_y.to_le_bytes());
    out[15..17].copy_from_slice(&mag_z.to_le_bytes());
}

/// 编码一条 `MSG`（格式 `QZ`，TimeUS + 64 字节文本，总长 3 + 8 + 64 = 75 字节）
pub fn df_encode_msg(time_us: u64, message: &str, out: &mut [u8; DF_LEN_MSG]) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_MSG;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    copy_ascii_padded(&mut out[11..75], message);
}

/// 编码一条 `GPS`（格式 `QBBBfiiiff`，总长 3 + 8 + 1 + 1 + 1 + 4 + 4 + 4 + 4 + 4 + 4 = 38 字节）
#[allow(clippy::too_many_arguments)]
pub fn df_encode_gps(
    time_us: u64,
    status: u8,
    nsats: u8,
    fix: u8,
    hdop: f32,
    lat_e7: i32,
    lng_e7: i32,
    alt_mm: i32,
    spd_mps: f32,
    vz_mps: f32,
    out: &mut [u8; DF_LEN_GPS],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_GPS;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11] = status;
    out[12] = nsats;
    out[13] = fix;
    out[14..18].copy_from_slice(&hdop.to_le_bytes());
    out[18..22].copy_from_slice(&lat_e7.to_le_bytes());
    out[22..26].copy_from_slice(&lng_e7.to_le_bytes());
    out[26..30].copy_from_slice(&alt_mm.to_le_bytes());
    out[30..34].copy_from_slice(&spd_mps.to_le_bytes());
    out[34..38].copy_from_slice(&vz_mps.to_le_bytes());
}

/// 编码一条 `MODE`（格式 `QBB`，总长 3 + 8 + 1 + 1 = 13 字节）
pub fn df_encode_mode(time_us: u64, mode: u8, reason: u8, out: &mut [u8; DF_LEN_MODE]) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_MODE;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11] = mode;
    out[12] = reason;
}

/// 编码一条 `EV`（格式 `QB`，总长 3 + 8 + 1 = 12 字节）
pub fn df_encode_ev(time_us: u64, id: u8, out: &mut [u8; DF_LEN_EV]) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_EV;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11] = id;
}

/// 编码一条 `VIBE`（格式 `QfffI`，总长 3 + 8 + 12 + 4 = 27 字节）
pub fn df_encode_vibe(
    time_us: u64,
    vibe_x: f32,
    vibe_y: f32,
    vibe_z: f32,
    clip: u32,
    out: &mut [u8; DF_LEN_VIBE],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_VIBE;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..15].copy_from_slice(&vibe_x.to_le_bytes());
    out[15..19].copy_from_slice(&vibe_y.to_le_bytes());
    out[19..23].copy_from_slice(&vibe_z.to_le_bytes());
    out[23..27].copy_from_slice(&clip.to_le_bytes());
}

/// 编码一条 `XKF1`（格式 `Qffffff`，姿态单位度、NED 速度单位 m/s，总长 3 + 8 + 24 = 35 字节）
#[allow(clippy::too_many_arguments)]
pub fn df_encode_xkf1(
    time_us: u64,
    roll_deg: f32,
    pitch_deg: f32,
    yaw_deg: f32,
    vn_mps: f32,
    ve_mps: f32,
    vd_mps: f32,
    out: &mut [u8; DF_LEN_XKF1],
) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = DF_MSG_XKF1;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
    out[11..15].copy_from_slice(&roll_deg.to_le_bytes());
    out[15..19].copy_from_slice(&pitch_deg.to_le_bytes());
    out[19..23].copy_from_slice(&yaw_deg.to_le_bytes());
    out[23..27].copy_from_slice(&vn_mps.to_le_bytes());
    out[27..31].copy_from_slice(&ve_mps.to_le_bytes());
    out[31..35].copy_from_slice(&vd_mps.to_le_bytes());
}
