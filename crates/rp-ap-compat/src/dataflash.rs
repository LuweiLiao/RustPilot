//! 原生 ArduPilot DataFlash `.bin` 编码器（纯 `no_std`，零堆分配）。
//!
//! 兼容 Mission Planner / PlotJuggler / pymavlink `DFReader` / `replay-bench`，
//! 覆盖自描述头 `FMT` 以及 `PARM` / `ATT` / `IMU` / `RCOU` / `BARO` / `MAG` / `MSG` /
//! `GPS` / `MODE` / `EV` / `VIBE` / `XKF1` 共 13 种标准记录格式。

pub const DF_HEAD1: u8 = 0xA3;
pub const DF_HEAD2: u8 = 0x95;

pub const DF_MSG_FMT: u8 = 0x80; // 128: 格式自描述记录（长度 89 字节）
pub const DF_MSG_PARM: u8 = 0x81; // 129: 参数记录（长度 31 字节）
pub const DF_MSG_ATT: u8 = 0x82; // 130: 姿态记录（长度 35 字节）
pub const DF_MSG_IMU: u8 = 0x83; // 131: IMU 原始/滤波记录（长度 39 字节）
pub const DF_MSG_RCOU: u8 = 0x84; // 132: 执行器 PWM 输出记录（长度 19 字节）
pub const DF_MSG_BARO: u8 = 0x85; // 133: 气压计高度/气压/温度记录（长度 21 字节）
pub const DF_MSG_MAG: u8 = 0x86; // 134: 磁力计三轴磁场记录（长度 17 字节）
pub const DF_MSG_MSG: u8 = 0x87; // 135: 文本事件消息记录（长度 75 字节）
pub const DF_MSG_GPS: u8 = 0x88; // 136: GPS 定位记录（长度 38 字节）
pub const DF_MSG_MODE: u8 = 0x89; // 137: 飞行模式切换记录（长度 13 字节）
pub const DF_MSG_EV: u8 = 0x8A; // 138: 离散飞行事件记录（长度 12 字节）
pub const DF_MSG_VIBE: u8 = 0x8B; // 139: IMU 振动与削波统计记录（长度 27 字节）
pub const DF_MSG_XKF1: u8 = 0x8C; // 140: ESKF 姿态与速度状态记录（长度 35 字节）

pub const DF_LEN_FMT: usize = 89;
pub const DF_LEN_PARM: usize = 31;
pub const DF_LEN_ATT: usize = 35;
pub const DF_LEN_IMU: usize = 39;
pub const DF_LEN_RCOU: usize = 19;
pub const DF_LEN_BARO: usize = 21;
pub const DF_LEN_MAG: usize = 17;
pub const DF_LEN_MSG: usize = 75;
pub const DF_LEN_GPS: usize = 38;
pub const DF_LEN_MODE: usize = 13;
pub const DF_LEN_EV: usize = 12;
pub const DF_LEN_VIBE: usize = 27;
pub const DF_LEN_XKF1: usize = 35;

/// ArduPilot 标准 `EV` 事件 ID 常量
pub const DF_EV_ARMED: u8 = 10;
pub const DF_EV_DISARMED: u8 = 11;
pub const DF_EV_AUTO_ARMED: u8 = 15;
pub const DF_EV_LAND_COMPLETE_MAYBE: u8 = 17;
pub const DF_EV_LAND_COMPLETE: u8 = 18;
pub const DF_EV_SET_HOME: u8 = 25;
pub const DF_EV_NOT_LANDED: u8 = 28;
pub const DF_EV_EKF_ALT_RESET: u8 = 57;

/// DataFlash `FMT` 自描述规格条目
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DfFmtSpec {
    pub msg_type: u8,
    pub msg_len: u8,
    pub name: &'static str,
    pub format: &'static str,
    pub columns: &'static str,
}

/// RustPilot 完整标准 DataFlash `FMT` 描述表（首条必须是 `FMT` 自身）
pub const DF_STANDARD_FMTS: &[DfFmtSpec] = &[
    DfFmtSpec {
        msg_type: DF_MSG_FMT,
        msg_len: DF_LEN_FMT as u8,
        name: "FMT",
        format: "BBnNZ",
        columns: "Type,Length,Name,Format,Columns",
    },
    DfFmtSpec {
        msg_type: DF_MSG_PARM,
        msg_len: DF_LEN_PARM as u8,
        name: "PARM",
        format: "QNf",
        columns: "TimeUS,Name,Value",
    },
    DfFmtSpec {
        msg_type: DF_MSG_ATT,
        msg_len: DF_LEN_ATT as u8,
        name: "ATT",
        format: "Qffffff",
        columns: "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
    },
    DfFmtSpec {
        msg_type: DF_MSG_IMU,
        msg_len: DF_LEN_IMU as u8,
        name: "IMU",
        format: "QffffffI",
        columns: "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ,I",
    },
    DfFmtSpec {
        msg_type: DF_MSG_RCOU,
        msg_len: DF_LEN_RCOU as u8,
        name: "RCOU",
        format: "QHHHH",
        columns: "TimeUS,C1,C2,C3,C4",
    },
    DfFmtSpec {
        msg_type: DF_MSG_BARO,
        msg_len: DF_LEN_BARO as u8,
        name: "BARO",
        format: "Qffh",
        columns: "TimeUS,Alt,Press,Temp",
    },
    DfFmtSpec {
        msg_type: DF_MSG_MAG,
        msg_len: DF_LEN_MAG as u8,
        name: "MAG",
        format: "Qhhh",
        columns: "TimeUS,MagX,MagY,MagZ",
    },
    DfFmtSpec {
        msg_type: DF_MSG_MSG,
        msg_len: DF_LEN_MSG as u8,
        name: "MSG",
        format: "QZ",
        columns: "TimeUS,Message",
    },
    DfFmtSpec {
        msg_type: DF_MSG_GPS,
        msg_len: DF_LEN_GPS as u8,
        name: "GPS",
        format: "QBBBfiiiff",
        columns: "TimeUS,Status,NSats,Fix,HDop,Lat,Lng,Alt,Spd,VZ",
    },
    DfFmtSpec {
        msg_type: DF_MSG_MODE,
        msg_len: DF_LEN_MODE as u8,
        name: "MODE",
        format: "QBB",
        columns: "TimeUS,Mode,Rsn",
    },
    DfFmtSpec {
        msg_type: DF_MSG_EV,
        msg_len: DF_LEN_EV as u8,
        name: "EV",
        format: "QB",
        columns: "TimeUS,Id",
    },
    DfFmtSpec {
        msg_type: DF_MSG_VIBE,
        msg_len: DF_LEN_VIBE as u8,
        name: "VIBE",
        format: "QfffI",
        columns: "TimeUS,VibeX,VibeY,VibeZ,Clip",
    },
    DfFmtSpec {
        msg_type: DF_MSG_XKF1,
        msg_len: DF_LEN_XKF1 as u8,
        name: "XKF1",
        format: "Qffffff",
        columns: "TimeUS,Roll,Pitch,Yaw,VN,VE,VD",
    },
];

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
        b'Z' => Some(64),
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_standard_fmt_specs_match_declared_lengths() {
        assert_eq!(DF_STANDARD_FMTS.len(), 13);
        let mut seen = [false; 256];
        for spec in DF_STANDARD_FMTS {
            assert!(
                !seen[spec.msg_type as usize],
                "duplicate DF msg_type {} for {}",
                spec.msg_type, spec.name
            );
            seen[spec.msg_type as usize] = true;
            assert_eq!(
                df_format_total_len(spec.format),
                Some(spec.msg_len as usize),
                "FMT length mismatch for {}",
                spec.name
            );
            assert!(spec.name.len() <= 4);
            assert!(spec.format.len() <= 16);
            assert!(spec.columns.len() <= 64);
            // 列名数量与格式串字段数量一致
            let col_count = spec.columns.split(',').count();
            assert_eq!(
                col_count,
                spec.format.len(),
                "column count mismatch for {}",
                spec.name
            );
        }
    }

    #[test]
    fn extended_records_encode_exact_fields() {
        let mut imu = [0u8; DF_LEN_IMU];
        df_encode_imu(123_456, 0.1, -0.2, 0.3, 0.0, 0.0, -9.81, 2, &mut imu);
        assert_eq!(&imu[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_IMU]);
        assert_eq!(u64::from_le_bytes(imu[3..11].try_into().unwrap()), 123_456);
        assert!((f32::from_le_bytes(imu[11..15].try_into().unwrap()) - 0.1).abs() < 1e-6);
        assert!((f32::from_le_bytes(imu[31..35].try_into().unwrap()) - (-9.81)).abs() < 1e-5);
        assert_eq!(u32::from_le_bytes(imu[35..39].try_into().unwrap()), 2);

        let mut baro = [0u8; DF_LEN_BARO];
        df_encode_baro(200_000, 12.5, 101_325.0, 2650, &mut baro);
        assert_eq!(&baro[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_BARO]);
        assert_eq!(u64::from_le_bytes(baro[3..11].try_into().unwrap()), 200_000);
        assert!((f32::from_le_bytes(baro[11..15].try_into().unwrap()) - 12.5).abs() < 1e-6);
        assert!((f32::from_le_bytes(baro[15..19].try_into().unwrap()) - 101_325.0).abs() < 1e-3);
        assert_eq!(i16::from_le_bytes(baro[19..21].try_into().unwrap()), 2650);

        let mut mag = [0u8; DF_LEN_MAG];
        df_encode_mag(300_000, 210, -45, 420, &mut mag);
        assert_eq!(&mag[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_MAG]);
        assert_eq!(i16::from_le_bytes(mag[11..13].try_into().unwrap()), 210);
        assert_eq!(i16::from_le_bytes(mag[13..15].try_into().unwrap()), -45);
        assert_eq!(i16::from_le_bytes(mag[15..17].try_into().unwrap()), 420);

        let mut msg = [0u8; DF_LEN_MSG];
        df_encode_msg(400_000, "RustPilot X7+ Boot", &mut msg);
        assert_eq!(&msg[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_MSG]);
        assert_eq!(u64::from_le_bytes(msg[3..11].try_into().unwrap()), 400_000);
        assert_eq!(&msg[11..29], b"RustPilot X7+ Boot");
        assert_eq!(msg[29], 0);

        let mut gps = [0u8; DF_LEN_GPS];
        df_encode_gps(
            500_000,
            3,
            15,
            3,
            0.85,
            312_304_160,
            1_214_737_010,
            45_600,
            6.25,
            -0.4,
            &mut gps,
        );
        assert_eq!(&gps[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_GPS]);
        assert_eq!(u64::from_le_bytes(gps[3..11].try_into().unwrap()), 500_000);
        assert_eq!((gps[11], gps[12], gps[13]), (3, 15, 3));
        assert!((f32::from_le_bytes(gps[14..18].try_into().unwrap()) - 0.85).abs() < 1e-6);
        assert_eq!(
            i32::from_le_bytes(gps[18..22].try_into().unwrap()),
            312_304_160
        );
        assert_eq!(
            i32::from_le_bytes(gps[22..26].try_into().unwrap()),
            1_214_737_010
        );
        assert_eq!(i32::from_le_bytes(gps[26..30].try_into().unwrap()), 45_600);
        assert!((f32::from_le_bytes(gps[30..34].try_into().unwrap()) - 6.25).abs() < 1e-6);
        assert!((f32::from_le_bytes(gps[34..38].try_into().unwrap()) - (-0.4)).abs() < 1e-6);

        let mut mode = [0u8; DF_LEN_MODE];
        df_encode_mode(600_000, 5, 1, &mut mode);
        assert_eq!(&mode[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_MODE]);
        assert_eq!(u64::from_le_bytes(mode[3..11].try_into().unwrap()), 600_000);
        assert_eq!((mode[11], mode[12]), (5, 1));

        let mut ev = [0u8; DF_LEN_EV];
        df_encode_ev(700_000, DF_EV_ARMED, &mut ev);
        assert_eq!(&ev[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_EV]);
        assert_eq!(u64::from_le_bytes(ev[3..11].try_into().unwrap()), 700_000);
        assert_eq!(ev[11], DF_EV_ARMED);

        let mut vibe = [0u8; DF_LEN_VIBE];
        df_encode_vibe(800_000, 4.2, 3.8, 6.1, 12, &mut vibe);
        assert_eq!(&vibe[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_VIBE]);
        assert!((f32::from_le_bytes(vibe[11..15].try_into().unwrap()) - 4.2).abs() < 1e-5);
        assert!((f32::from_le_bytes(vibe[19..23].try_into().unwrap()) - 6.1).abs() < 1e-5);
        assert_eq!(u32::from_le_bytes(vibe[23..27].try_into().unwrap()), 12);

        let mut xkf1 = [0u8; DF_LEN_XKF1];
        df_encode_xkf1(900_000, 1.5, -2.5, 180.0, 3.0, -1.2, 0.25, &mut xkf1);
        assert_eq!(&xkf1[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_XKF1]);
        assert!((f32::from_le_bytes(xkf1[11..15].try_into().unwrap()) - 1.5).abs() < 1e-6);
        assert!((f32::from_le_bytes(xkf1[19..23].try_into().unwrap()) - 180.0).abs() < 1e-5);
        assert!((f32::from_le_bytes(xkf1[31..35].try_into().unwrap()) - 0.25).abs() < 1e-6);
    }
}
