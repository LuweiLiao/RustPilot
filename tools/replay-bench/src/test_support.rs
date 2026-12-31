//! 测试用 DataFlash 记录编码器与合成飞行日志。

use rp_ap_compat::{df_encode_att, df_encode_fmt, df_encode_parm, DF_HEAD1, DF_HEAD2};
use rp_ap_compat::{DF_MSG_ATT, DF_MSG_FMT, DF_MSG_IMU, DF_MSG_PARM};
use rp_math::{BodyFrd, EulerRpy, Mps2, Quat, RadPerSec, Vec3, WorldNed};

use crate::{DEG2RAD, RAD2DEG};

pub(crate) const MSG_BARO: u8 = 0x85;
pub(crate) const MSG_MAG: u8 = 0x86;
pub(crate) const MSG_XKF1: u8 = 0x87;

pub(crate) fn push_fmt(
    buf: &mut Vec<u8>,
    msg_type: u8,
    msg_len: u8,
    name: &str,
    fmt: &str,
    cols: &str,
) {
    let mut rec = [0u8; 89];
    df_encode_fmt(msg_type, msg_len, name, fmt, cols, &mut rec);
    buf.extend_from_slice(&rec);
}

pub(crate) fn push_imu(buf: &mut Vec<u8>, time_us: u64, inst: u8, gyro: [f32; 3], accel: [f32; 3]) {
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

pub(crate) fn push_baro(
    buf: &mut Vec<u8>,
    time_us: u64,
    inst: u8,
    alt_m: f32,
    press_pa: f32,
    temp_c: f32,
) {
    // 格式 QBffc -> 总长 3 + 8 + 1 + 4 + 4 + 2 = 22
    buf.extend_from_slice(&[DF_HEAD1, DF_HEAD2, MSG_BARO]);
    buf.extend_from_slice(&time_us.to_le_bytes());
    buf.push(inst);
    buf.extend_from_slice(&alt_m.to_le_bytes());
    buf.extend_from_slice(&press_pa.to_le_bytes());
    let temp_centic = (temp_c * 100.0) as i16;
    buf.extend_from_slice(&temp_centic.to_le_bytes());
}

pub(crate) fn push_mag_mgauss(buf: &mut Vec<u8>, time_us: u64, inst: u8, mag_ut: [f32; 3]) {
    // ArduPilot 标准 MAG：格式 QBhhh (mGauss) -> 总长 3 + 8 + 1 + 6 = 18
    buf.extend_from_slice(&[DF_HEAD1, DF_HEAD2, MSG_MAG]);
    buf.extend_from_slice(&time_us.to_le_bytes());
    buf.push(inst);
    for v in mag_ut {
        let mg = (v * 10.0).round() as i16;
        buf.extend_from_slice(&mg.to_le_bytes());
    }
}

pub(crate) fn push_xkf1(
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
    let yaw_wrapped_0_360 = if yaw_deg < 0.0 {
        yaw_deg + 360.0
    } else {
        yaw_deg
    };
    buf.extend_from_slice(&((yaw_wrapped_0_360 * 100.0).round() as u16).to_le_bytes());
    // VN, VE, VD, PN, PE, PD
    for v in [0.0f32, 0.0, 0.0, 0.0, 0.0, pd_m] {
        buf.extend_from_slice(&v.to_le_bytes());
    }
}

/// 合成 6 秒、200 Hz 动态机动飞行日志（含 BARO/MAG/ATT/XKF1 参考）
pub(crate) fn synthetic_flight_bin() -> Vec<u8> {
    let mut bin = Vec::new();
    push_fmt(
        &mut bin,
        DF_MSG_FMT,
        89,
        "FMT",
        "BBnNZ",
        "Type,Length,Name,Format,Columns",
    );
    push_fmt(
        &mut bin,
        DF_MSG_PARM,
        31,
        "PARM",
        "QNf",
        "TimeUS,Name,Value",
    );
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
            push_baro(
                &mut bin,
                time_us,
                0,
                true_alt,
                101_325.0 - true_alt * 12.0,
                22.5,
            );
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

    bin
}
