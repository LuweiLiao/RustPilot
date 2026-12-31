//! 周期遥测：运动状态组（位置、IMU、气压、舵机、导航、姿态目标）。

use super::super::{TelemetryBoardInfo, TelemetrySnapshotInput};
use super::Tx;
use crate::mavlink_ardupilot::{
    encode_attitude_target, encode_local_position_ned, encode_nav_controller_output,
    encode_raw_imu, encode_scaled_imu2, encode_scaled_imu3, encode_scaled_pressure2,
    AttitudeTargetMsg, LocalPositionNed, NavControllerOutput, RawImu,
};
use crate::mavlink_ext::{
    encode_scaled_imu, encode_scaled_pressure, encode_servo_output_raw, ScaledImu,
};
use crate::mavlink_gcs::{encode_global_position_int, GlobalPositionInt};

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_motion<F: FnMut(&[u8])>(
    tx: &mut Tx<'_, F>,
    sys_id: u8,
    tick: u32,
    boot_ms: u32,
    scaled_div: u32,
    heading: u16,
    s: &TelemetrySnapshotInput,
    board: &TelemetryBoardInfo,
) {
    tx.put(|seq, out| {
        encode_local_position_ned(
            sys_id,
            1,
            seq,
            &LocalPositionNed {
                time_boot_ms: boot_ms,
                x: s.pos_ned[0],
                y: s.pos_ned[1],
                z: s.pos_ned[2],
                vx: s.vel_ned[0],
                vy: s.vel_ned[1],
                vz: s.vel_ned[2],
            },
            out,
        )
    });
    emit_imu(tx, sys_id, boot_ms, scaled_div, tick, s);
    tx.put(|seq, out| {
        encode_scaled_pressure(
            sys_id,
            1,
            seq,
            boot_ms,
            s.pressure_pa * 0.01,
            0.0,
            (s.baro_temp_c * 100.0) as i16,
            out,
        )
    });
    if let Some(pa) = s.baro2_pressure_pa {
        if board.baro2_ok {
            tx.put(|seq, out| {
                encode_scaled_pressure2(
                    sys_id,
                    1,
                    seq,
                    boot_ms,
                    pa * 0.01,
                    0.0,
                    (s.baro2_temp_c * 100.0) as i16,
                    out,
                )
            });
        }
    }
    let mut servo = [0u16; 8];
    servo.copy_from_slice(&s.pwm_us[..8]);
    tx.put(|seq, out| {
        encode_servo_output_raw(sys_id, 1, seq, s.timestamp_us as u32, 0, &servo, out)
    });
    tx.put(|seq, out| {
        encode_global_position_int(
            sys_id,
            1,
            seq,
            &GlobalPositionInt {
                time_boot_ms: boot_ms,
                lat: s.gps_lat_e7,
                lon: s.gps_lon_e7,
                alt: s.gps_alt_mm,
                relative_alt: (s.alt_m * 1000.0) as i32,
                vx: (s.vel_ned[0] * 100.0) as i16,
                vy: (s.vel_ned[1] * 100.0) as i16,
                vz: (s.vel_ned[2] * 100.0) as i16,
                hdg: heading,
            },
            out,
        )
    });
    tx.put(|seq, out| {
        encode_nav_controller_output(
            sys_id,
            1,
            seq,
            &NavControllerOutput {
                nav_roll_deg: s.roll_rad * 57.29578,
                nav_pitch_deg: s.pitch_rad * 57.29578,
                alt_error_m: 0.0,
                aspd_error_mps: 0.0,
                xtrack_error_m: 0.0,
                nav_bearing_deg: (heading / 100) as i16,
                target_bearing_deg: (heading / 100) as i16,
                wp_dist_m: 0,
            },
            out,
        )
    });
    let target = AttitudeTargetMsg {
        time_boot_ms: boot_ms,
        q: s.target_att_q,
        body_roll_rate: s.target_rates_rad_s[0],
        body_pitch_rate: s.target_rates_rad_s[1],
        body_yaw_rate: s.target_rates_rad_s[2],
        thrust: s.target_thrust.clamp(0.0, 1.0),
        type_mask: 0,
    };
    tx.put(|seq, out| encode_attitude_target(sys_id, 1, seq, &target, out));
}

fn emit_imu<F: FnMut(&[u8])>(
    tx: &mut Tx<'_, F>,
    sys_id: u8,
    boot_ms: u32,
    scaled_div: u32,
    tick: u32,
    s: &TelemetrySnapshotInput,
) {
    let g = 1000.0 / 9.80665;
    let a = [
        (s.accel_mps2[0] * g) as i16,
        (s.accel_mps2[1] * g) as i16,
        (s.accel_mps2[2] * g) as i16,
    ];
    let w = [
        (s.gyro_rad_s[0] * 1000.0) as i16,
        (s.gyro_rad_s[1] * 1000.0) as i16,
        (s.gyro_rad_s[2] * 1000.0) as i16,
    ];
    let imu = ScaledImu {
        time_boot_ms: boot_ms,
        acc_mg: a,
        gyro_mrad_s: w,
        mag_mgauss: s.mag_mgauss,
        temperature_cdegc: (s.temp_c * 100.0) as i16,
    };
    if tick.is_multiple_of(scaled_div) {
        tx.put(|seq, out| encode_scaled_imu(sys_id, 1, seq, &imu, out));
        tx.put(|seq, out| {
            encode_raw_imu(
                sys_id,
                1,
                seq,
                &RawImu {
                    time_usec: s.timestamp_us,
                    acc_mg: a,
                    gyro_mrad_s: w,
                    mag_mgauss: s.mag_mgauss,
                    id: 0,
                    temperature_cdegc: (s.temp_c * 100.0) as i16,
                },
                out,
            )
        });
        if s.imu2_ok {
            let i2 = ScaledImu {
                time_boot_ms: boot_ms,
                acc_mg: [
                    (s.imu2_accel_mps2[0] * g) as i16,
                    (s.imu2_accel_mps2[1] * g) as i16,
                    (s.imu2_accel_mps2[2] * g) as i16,
                ],
                gyro_mrad_s: [
                    (s.imu2_gyro_rad_s[0] * 1000.0) as i16,
                    (s.imu2_gyro_rad_s[1] * 1000.0) as i16,
                    (s.imu2_gyro_rad_s[2] * 1000.0) as i16,
                ],
                mag_mgauss: s.mag_mgauss,
                temperature_cdegc: (s.temp_c * 100.0) as i16,
            };
            tx.put(|seq, out| encode_scaled_imu2(sys_id, 1, seq, &i2, out));
        }
        if s.imu3_ok {
            let i3 = ScaledImu {
                time_boot_ms: boot_ms,
                acc_mg: [
                    (s.imu3_accel_mps2[0] * g) as i16,
                    (s.imu3_accel_mps2[1] * g) as i16,
                    (s.imu3_accel_mps2[2] * g) as i16,
                ],
                gyro_mrad_s: [
                    (s.imu3_gyro_rad_s[0] * 1000.0) as i16,
                    (s.imu3_gyro_rad_s[1] * 1000.0) as i16,
                    (s.imu3_gyro_rad_s[2] * 1000.0) as i16,
                ],
                mag_mgauss: s.mag_mgauss,
                temperature_cdegc: (s.temp_c * 100.0) as i16,
            };
            tx.put(|seq, out| encode_scaled_imu3(sys_id, 1, seq, &i3, out));
        }
    }
}
