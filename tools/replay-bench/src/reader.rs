//! DataFlash `.bin` 流解析：帧同步、`FMT` 表与记录分发。

use rp_ap_compat::{DF_HEAD1, DF_HEAD2, DF_MSG_FMT};

use crate::decode::{
    decode_record_fields, find_f32, find_f32_and_fmt, find_str, find_u64, trim_nul_ascii,
};
use crate::log::{FormatDef, LogEvent, ParsedLog};
use crate::reader_ext;

/// 解析完整的 ArduPilot DataFlash `.bin` 二进制流
pub fn parse_dataflash_bin(bytes: &[u8]) -> ParsedLog {
    let mut parsed = ParsedLog::default();
    parsed.counts.total_bytes = bytes.len();

    let mut pos = 0usize;
    while pos + 3 <= bytes.len() {
        if bytes[pos] != DF_HEAD1 || bytes[pos + 1] != DF_HEAD2 {
            pos += 1;
            parsed.counts.skipped_bytes += 1;
            continue;
        }

        let msg_type = bytes[pos + 2];

        // 1. FMT (0x80) 固定 89 字节自描述格式表
        if msg_type == DF_MSG_FMT {
            if pos + 89 > bytes.len() {
                parsed.counts.skipped_bytes += bytes.len() - pos;
                break;
            }
            let rec = &bytes[pos..pos + 89];
            let def_type = rec[3];
            let def_len = rec[4] as usize;
            let name = trim_nul_ascii(&rec[5..9]);
            let fmt_str = trim_nul_ascii(&rec[9..25]);
            let cols_str = trim_nul_ascii(&rec[25..89]);
            let columns: Vec<String> = if cols_str.is_empty() {
                Vec::new()
            } else {
                cols_str.split(',').map(|s| s.trim().to_string()).collect()
            };
            if def_len >= 3 {
                parsed.formats.insert(
                    def_type,
                    FormatDef {
                        msg_type: def_type,
                        msg_len: def_len,
                        name,
                        format: fmt_str.chars().collect(),
                        columns,
                    },
                );
            }
            parsed.counts.fmt += 1;
            parsed.counts.total_packets += 1;
            pos += 89;
            continue;
        }

        // 2. 查 FMT 动态格式表解析常规消息
        let Some(def) = parsed.formats.get(&msg_type).cloned() else {
            pos += 1;
            parsed.counts.skipped_bytes += 1;
            continue;
        };

        if def.msg_len < 3 || pos + def.msg_len > bytes.len() {
            parsed.counts.skipped_bytes += bytes.len() - pos;
            break;
        }

        let payload = &bytes[pos + 3..pos + def.msg_len];
        parsed.counts.total_packets += 1;
        pos += def.msg_len;

        let Some(fields) = decode_record_fields(&def, payload) else {
            parsed.counts.decode_errors += 1;
            continue;
        };

        let time_us = find_u64(&fields, "TimeUS").unwrap_or(0);
        match def.name.as_str() {
            "IMU" | "IMU2" | "IMU3" => {
                let default_inst = match def.name.as_str() {
                    "IMU2" => 1,
                    "IMU3" => 2,
                    _ => 0,
                };
                let instance = find_u64(&fields, "I")
                    .map(|v| v as u8)
                    .unwrap_or(default_inst);
                if let (Some(gx), Some(gy), Some(gz), Some(ax), Some(ay), Some(az)) = (
                    find_f32(&fields, "GyrX"),
                    find_f32(&fields, "GyrY"),
                    find_f32(&fields, "GyrZ"),
                    find_f32(&fields, "AccX"),
                    find_f32(&fields, "AccY"),
                    find_f32(&fields, "AccZ"),
                ) {
                    parsed.counts.imu += 1;
                    parsed.events.push(LogEvent::Imu {
                        time_us,
                        instance,
                        gyro_rad_s: [gx, gy, gz],
                        accel_mps2: [ax, ay, az],
                    });
                }
            }
            "BARO" | "BAR2" | "BAR3" => {
                let default_inst = match def.name.as_str() {
                    "BAR2" => 1,
                    "BAR3" => 2,
                    _ => 0,
                };
                let instance = find_u64(&fields, "I")
                    .map(|v| v as u8)
                    .unwrap_or(default_inst);
                if let Some(alt_m) = find_f32(&fields, "Alt") {
                    let press_pa = find_f32(&fields, "Press").unwrap_or(101_325.0);
                    let temp_c = match find_f32_and_fmt(&fields, "Temp") {
                        Some((t, 'h')) => t * 0.01,
                        Some((t, _)) => t,
                        None => 20.0,
                    };
                    parsed.counts.baro += 1;
                    parsed.events.push(LogEvent::Baro {
                        time_us,
                        instance,
                        alt_m,
                        press_pa,
                        temp_c,
                    });
                }
            }
            "MAG" | "MAG2" | "MAG3" => {
                let default_inst = match def.name.as_str() {
                    "MAG2" => 1,
                    "MAG3" => 2,
                    _ => 0,
                };
                let instance = find_u64(&fields, "I")
                    .map(|v| v as u8)
                    .unwrap_or(default_inst);
                if let (Some((mx, ch_x)), Some((my, _)), Some((mz, _))) = (
                    find_f32_and_fmt(&fields, "MagX"),
                    find_f32_and_fmt(&fields, "MagY"),
                    find_f32_and_fmt(&fields, "MagZ"),
                ) {
                    // ArduPilot 标准 MAG 记录以 int16 ('h') 毫高斯（mGauss）存储，1 uT = 10 mGauss
                    let norm = (mx * mx + my * my + mz * mz).sqrt();
                    let scale = if ch_x == 'h' || ch_x == 'i' || norm > 150.0 {
                        0.1
                    } else {
                        1.0
                    };
                    parsed.counts.mag += 1;
                    parsed.events.push(LogEvent::Mag {
                        time_us,
                        instance,
                        mag_ut: [mx * scale, my * scale, mz * scale],
                    });
                }
            }
            "ATT" => {
                if let (Some(roll), Some(pitch), Some(yaw)) = (
                    find_f32(&fields, "Roll"),
                    find_f32(&fields, "Pitch"),
                    find_f32(&fields, "Yaw"),
                ) {
                    let des_roll = find_f32(&fields, "DesRoll").unwrap_or(0.0);
                    let des_pitch = find_f32(&fields, "DesPitch").unwrap_or(0.0);
                    let des_yaw = find_f32(&fields, "DesYaw").unwrap_or(0.0);
                    parsed.counts.att += 1;
                    parsed.events.push(LogEvent::Att {
                        time_us,
                        des_roll_deg: des_roll,
                        roll_deg: roll,
                        des_pitch_deg: des_pitch,
                        pitch_deg: pitch,
                        des_yaw_deg: des_yaw,
                        yaw_deg: yaw,
                    });
                }
            }
            "XKF1" | "NKF1" => {
                let core = find_u64(&fields, "C").map(|v| v as u8).unwrap_or(0);
                if let (Some(roll), Some(pitch), Some(yaw)) = (
                    find_f32(&fields, "Roll"),
                    find_f32(&fields, "Pitch"),
                    find_f32(&fields, "Yaw"),
                ) {
                    let vn = find_f32(&fields, "VN").unwrap_or(0.0);
                    let ve = find_f32(&fields, "VE").unwrap_or(0.0);
                    let vd = find_f32(&fields, "VD").unwrap_or(0.0);
                    let pn = find_f32(&fields, "PN").unwrap_or(0.0);
                    let pe = find_f32(&fields, "PE").unwrap_or(0.0);
                    let pd = find_f32(&fields, "PD").unwrap_or(0.0);
                    parsed.counts.xkf1 += 1;
                    parsed.events.push(LogEvent::Xkf1 {
                        time_us,
                        core,
                        roll_deg: roll,
                        pitch_deg: pitch,
                        yaw_deg: yaw,
                        vn,
                        ve,
                        vd,
                        pn,
                        pe,
                        pd,
                    });
                }
            }
            "PARM" => {
                if let (Some(name), Some(value)) =
                    (find_str(&fields, "Name"), find_f32(&fields, "Value"))
                {
                    parsed.counts.parm += 1;
                    parsed.params.insert(name.to_string(), value);
                    parsed.events.push(LogEvent::Parm {
                        time_us,
                        name: name.to_string(),
                        value,
                    });
                }
            }
            other => reader_ext::parse_extended(&mut parsed, other, time_us, &fields),
        }
    }

    reader_ext::finish(&mut parsed);
    parsed
}
