#![forbid(unsafe_code)]

//! 统一的 ArduPilot MAVLink v2 周期遥测发射器。

use core::fmt::{self, Write};
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::{FlightMode, VehicleClass};

use crate::mavlink_ardupilot::*;
use crate::mavlink_ext::*;
use crate::mavlink_gcs::*;
use crate::{
    encode_attitude, encode_heartbeat_with_state, encode_param_value_raw, MAV_SEVERITY_INFO,
    MAV_STATE_ACTIVE, MAV_STATE_CALIBRATING, MAV_STATE_STANDBY,
};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TelemetryLinkKind {
    PrimaryUsb,
    TelemRadio,
    RenodeCoSim,
}

struct FmtBuf {
    bytes: [u8; 50],
    len: usize,
}

impl FmtBuf {
    fn new() -> Self {
        Self {
            bytes: [0; 50],
            len: 0,
        }
    }
    fn clear(&mut self) {
        self.len = 0;
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
}

impl Write for FmtBuf {
    fn write_str(&mut self, value: &str) -> fmt::Result {
        let bytes = value.as_bytes();
        if self.len + bytes.len() > self.bytes.len() {
            return Err(fmt::Error);
        }
        self.bytes[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
        Ok(())
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct TelemetryBoardInfo {
    pub fw_banner: &'static str,
    pub platform_banner: &'static str,
    pub board_name: &'static str,
    pub uid_words: (u32, u32, u32),
    pub icm42688_ok: bool,
    pub icm20689_1_ok: bool,
    pub icm20689_2_ok: bool,
    pub baro1_ok: bool,
    pub baro2_ok: bool,
    pub rm3100_spi1_ok: bool,
    pub rm3100_spi2_ok: bool,
    pub i2c_mag_kind: u8,
    pub fram_ok: bool,
    pub sd_card_ok: bool,
    pub renode_sim: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TelemetrySnapshotInput {
    pub timestamp_us: u64,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub alt_m: f32,
    pub pos_ned: [f32; 3],
    pub vel_ned: [f32; 3],
    pub pressure_pa: f32,
    pub baro_temp_c: f32,
    pub baro2_pressure_pa: Option<f32>,
    pub baro2_temp_c: f32,
    pub gyro_rad_s: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub temp_c: f32,
    pub imu2_gyro_rad_s: [f32; 3],
    pub imu2_accel_mps2: [f32; 3],
    pub imu2_ok: bool,
    pub imu3_gyro_rad_s: [f32; 3],
    pub imu3_accel_mps2: [f32; 3],
    pub imu3_ok: bool,
    pub mag_mgauss: [i16; 3],
    pub mag_ok: bool,
    pub pwm_us: [u16; 16],
    pub rc_channels_us: [u16; 16],
    pub rc_rssi: u8,
    pub rc_failsafe: bool,
    pub armed: bool,
    pub safety_engaged: bool,
    pub prearm_mask: u8,
    pub cal_active: bool,
    pub imu_healthy: bool,
    pub attitude_healthy: bool,
    pub position_healthy: bool,
    pub baro_ok: bool,
    pub ekf_ok: bool,
    pub vehicle_class: VehicleClass,
    pub mode: FlightMode,
    pub batt_voltage_v: f32,
    pub batt_current_a: f32,
    pub batt_remaining_pct: i8,
    pub batt_healthy: bool,
    pub vdd_5v_v: f32,
    pub vservo_v: f32,
    pub usb_connected: bool,
    pub gps_fix_type: u8,
    pub gps_sats: u8,
    pub gps_lat_e7: i32,
    pub gps_lon_e7: i32,
    pub gps_alt_mm: i32,
    pub gps_eph: u16,
    pub gps_epv: u16,
    pub gps_vel_cms: u16,
    pub gps_cog_cdeg: u16,
    pub gps_has_origin: bool,
    pub home_lat_e7: i32,
    pub home_lon_e7: i32,
    pub home_alt_mm: i32,
    pub home_valid: bool,
    pub target_att_q: [f32; 4],
    pub target_rates_rad_s: [f32; 3],
    pub target_thrust: f32,
    pub ekf_variances: [f32; 5],
    pub ekf_flags: u16,
    pub vibe_mps2: [f32; 3],
    pub vibe_clips: [u32; 3],
    pub cpu_load_permille: u16,
    pub free_mem_bytes: u32,
    pub throttle_pct: u16,
}

impl Default for TelemetrySnapshotInput {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rad: 0.0,
            alt_m: 0.0,
            pos_ned: [0.0; 3],
            vel_ned: [0.0; 3],
            pressure_pa: 0.0,
            baro_temp_c: 0.0,
            baro2_pressure_pa: None,
            baro2_temp_c: 0.0,
            gyro_rad_s: [0.0; 3],
            accel_mps2: [0.0; 3],
            temp_c: 0.0,
            imu2_gyro_rad_s: [0.0; 3],
            imu2_accel_mps2: [0.0; 3],
            imu2_ok: false,
            imu3_gyro_rad_s: [0.0; 3],
            imu3_accel_mps2: [0.0; 3],
            imu3_ok: false,
            mag_mgauss: [0; 3],
            mag_ok: false,
            pwm_us: [0; 16],
            rc_channels_us: [0; 16],
            rc_rssi: 0,
            rc_failsafe: true,
            armed: false,
            safety_engaged: true,
            prearm_mask: 0,
            cal_active: false,
            imu_healthy: false,
            attitude_healthy: false,
            position_healthy: false,
            baro_ok: false,
            ekf_ok: false,
            vehicle_class: VehicleClass::QuadCopter,
            mode: FlightMode::Stabilize,
            batt_voltage_v: 0.0,
            batt_current_a: 0.0,
            batt_remaining_pct: -1,
            batt_healthy: false,
            vdd_5v_v: 0.0,
            vservo_v: 0.0,
            usb_connected: false,
            gps_fix_type: 0,
            gps_sats: 0,
            gps_lat_e7: 0,
            gps_lon_e7: 0,
            gps_alt_mm: 0,
            gps_eph: u16::MAX,
            gps_epv: u16::MAX,
            gps_vel_cms: u16::MAX,
            gps_cog_cdeg: u16::MAX,
            gps_has_origin: false,
            home_lat_e7: 0,
            home_lon_e7: 0,
            home_alt_mm: 0,
            home_valid: false,
            target_att_q: [1.0, 0.0, 0.0, 0.0],
            target_rates_rad_s: [0.0; 3],
            target_thrust: 0.0,
            ekf_variances: [0.0; 5],
            ekf_flags: 0,
            vibe_mps2: [0.0; 3],
            vibe_clips: [0; 3],
            cpu_load_permille: 0,
            free_mem_bytes: 0,
            throttle_pct: 0,
        }
    }
}

pub const fn frame_class_banner(frame_class: u8) -> &'static str {
    match frame_class {
        1 => "QUAD/X",
        2 => "HEXA/X",
        3 => "OCTA/X",
        4 => "OCTAQUAD",
        5 => "Y6",
        7 => "TRI/TILT",
        10 => "PLANE",
        11 => "ROVER",
        12 => "BOAT",
        13 => "SUB",
        14 => "HELI",
        15 => "QUADPLANE",
        _ => "CUSTOM",
    }
}

pub const fn heartbeat_sys_state(armed: bool, prearm_ok: bool, cal_active: bool) -> u8 {
    if armed {
        MAV_STATE_ACTIVE
    } else if cal_active || !prearm_ok {
        MAV_STATE_CALIBRATING
    } else {
        MAV_STATE_STANDBY
    }
}

fn sqrt_approx(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    let mut y = x.max(1.0);
    for _ in 0..6 {
        y = 0.5 * (y + x / y);
    }
    y
}

fn send<F: FnMut(&[u8])>(seq: &mut u8, emit: &mut F, out: &[u8; 280], n: Option<usize>) {
    if let Some(n) = n {
        emit(&out[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub fn emit_ardupilot_banner<F: FnMut(&[u8])>(
    board: &TelemetryBoardInfo,
    params: &CoreParams,
    sys_id: u8,
    seq: &mut u8,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let mut line = FmtBuf::new();
    let mut emit_text = |text: &str| {
        let n = crate::mavlink_ext::encode_statustext(
            sys_id,
            1,
            *seq,
            MAV_SEVERITY_INFO,
            text,
            &mut out,
        );
        send(seq, &mut emit, &out, n);
    };
    emit_text(board.fw_banner);
    emit_text(board.platform_banner);
    line.clear();
    let _ = write!(
        line,
        "{} {:08X} {:08X} {:08X}",
        board.board_name, board.uid_words.0, board.uid_words.1, board.uid_words.2
    );
    emit_text(line.as_str());
    line.clear();
    let rate = if board.renode_sim {
        "P1=200Hz P2=100Hz ESKF"
    } else {
        "P1=4kHz P2=500Hz ESKF"
    };
    let _ = write!(
        line,
        "Frame: {} | {}",
        frame_class_banner(params.frame_class),
        rate
    );
    emit_text(line.as_str());
    emit_text("RCOut: PWM400:1-4 PWM50:5-8");
    line.clear();
    let _ = write!(
        line,
        "IMU0:{} IMU1:{} IMU2:{}",
        if board.icm42688_ok {
            "ICM42688P"
        } else {
            "NONE"
        },
        if board.icm20689_1_ok {
            "ICM20689"
        } else {
            "NONE"
        },
        if board.icm20689_2_ok {
            "ICM20689"
        } else {
            "NONE"
        }
    );
    emit_text(line.as_str());
    let baro_count = board.baro1_ok as u8 + board.baro2_ok as u8;
    let mag = if board.rm3100_spi1_ok {
        "RM3100(SPI1)"
    } else if board.rm3100_spi2_ok {
        "RM3100(SPI2)"
    } else if board.i2c_mag_kind == 1 {
        "IST8310(I2C3)"
    } else if board.i2c_mag_kind == 2 {
        "QMC5883L(I2C3)"
    } else {
        "NONE"
    };
    line.clear();
    let _ = write!(
        line,
        "BARO:{}xMS5611 MAG:{} FRAM:{}",
        baro_count,
        mag,
        if board.fram_ok { "32KiB" } else { "ERR" }
    );
    emit_text(line.as_str());
    emit_text(if board.sd_card_ok {
        "SD: FAT32 /APM/LOGS/00000000.BIN"
    } else if board.renode_sim {
        "SD: RAM Blackbox (Renode STM32H743 Co-Sim)"
    } else {
        "SD: Initializing SDMMC1 FAT32..."
    });
}

pub fn emit_autopilot_version<F: FnMut(&[u8])>(
    sys_id: u8,
    seq: &mut u8,
    uid_u64: u64,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let ver = AutopilotVersion::rustpilot(4, 6, 0, 0x1209, 0x5740, uid_u64);
    let n = encode_autopilot_version(sys_id, 1, *seq, &ver, &mut out);
    send(seq, &mut emit, &out, n);
}

pub fn emit_protocol_version<F: FnMut(&[u8])>(sys_id: u8, seq: &mut u8, mut emit: F) {
    let mut out = [0u8; 280];
    let n = encode_protocol_version(sys_id, 1, *seq, &mut out);
    send(seq, &mut emit, &out, n);
}

pub fn emit_home_position<F: FnMut(&[u8])>(
    sys_id: u8,
    seq: &mut u8,
    s: &TelemetrySnapshotInput,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let h = MavHomePosition {
        latitude_e7: s.home_lat_e7,
        longitude_e7: s.home_lon_e7,
        altitude_mm: s.home_alt_mm,
        local_xyz: [0.0; 3],
        q: [1.0, 0.0, 0.0, 0.0],
        approach_xyz: [0.0, 0.0, -1.0],
    };
    let n = encode_home_position(sys_id, 1, *seq, &h, &mut out);
    send(seq, &mut emit, &out, n);
    let n = encode_gps_global_origin(
        sys_id,
        1,
        *seq,
        s.home_lat_e7,
        s.home_lon_e7,
        s.home_alt_mm,
        s.timestamp_us,
        &mut out,
    );
    send(seq, &mut emit, &out, n);
}

pub fn emit_sensor_offsets<F: FnMut(&[u8])>(
    sys_id: u8,
    seq: &mut u8,
    s: &TelemetrySnapshotInput,
    p: &CoreParams,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let x = SensorOffsets {
        mag_declination_rad: p.compass_dec_rad,
        raw_press_pa: s.pressure_pa as i32,
        raw_temp_cdeg: (s.baro_temp_c * 100.0) as i32,
        gyro_cal: [p.ins_gyroffs_x, p.ins_gyroffs_y, p.ins_gyroffs_z],
        accel_cal: [p.ins_accoffs_x, p.ins_accoffs_y, p.ins_accoffs_z],
        mag_ofs: [
            p.compass_ofs_x as i16,
            p.compass_ofs_y as i16,
            p.compass_ofs_z as i16,
        ],
    };
    let n = encode_sensor_offsets(sys_id, 1, *seq, &x, &mut out);
    send(seq, &mut emit, &out, n);
}

pub fn emit_attitude_target<F: FnMut(&[u8])>(
    sys_id: u8,
    seq: &mut u8,
    boot_ms: u32,
    s: &TelemetrySnapshotInput,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let x = AttitudeTargetMsg {
        time_boot_ms: boot_ms,
        q: s.target_att_q,
        body_roll_rate: s.target_rates_rad_s[0],
        body_pitch_rate: s.target_rates_rad_s[1],
        body_yaw_rate: s.target_rates_rad_s[2],
        thrust: s.target_thrust.clamp(0.0, 1.0),
        type_mask: 0,
    };
    let n = encode_attitude_target(sys_id, 1, *seq, &x, &mut out);
    send(seq, &mut emit, &out, n);
}

pub fn emit_param_by_combined_index<F: FnMut(&[u8])>(
    sys_id: u8,
    seq: &mut u8,
    core: &CoreParams,
    ext: &ExtendedParams,
    idx: usize,
    mut emit: F,
) -> bool {
    let mut out = [0u8; 280];
    let total = CoreParams::param_count() + ext.count();
    let encoded = if idx < CoreParams::param_count() {
        core.get_ap_by_index(idx)
            .and_then(|(m, v)| encode_param_value_raw(sys_id, 1, *seq, m, v, total, idx, &mut out))
    } else {
        ext.get_ap_by_index(idx - CoreParams::param_count())
            .and_then(|(m, v)| encode_param_value_raw(sys_id, 1, *seq, m, v, total, idx, &mut out))
    };
    if let Some(n) = encoded {
        emit(&out[..n]);
        *seq = seq.wrapping_add(1);
        true
    } else {
        false
    }
}

#[allow(clippy::too_many_arguments)]
pub fn emit_periodic_telemetry<F: FnMut(&[u8])>(
    kind: TelemetryLinkKind,
    tick: u32,
    boot_ms: u32,
    sys_id: u8,
    seq: &mut u8,
    s: &TelemetrySnapshotInput,
    p: &CoreParams,
    board: &TelemetryBoardInfo,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let every = match kind {
        TelemetryLinkKind::PrimaryUsb => 1,
        _ => 2,
    };
    let hb_div = match kind {
        TelemetryLinkKind::PrimaryUsb => 20,
        TelemetryLinkKind::TelemRadio => 5,
        TelemetryLinkKind::RenodeCoSim => 10,
    };
    let scaled_div = match kind {
        TelemetryLinkKind::PrimaryUsb => 2,
        _ => 2,
    };
    let mut heading_f = s.yaw_rad * 57.29578 * 100.0;
    while heading_f < 0.0 {
        heading_f += 36000.0;
    }
    while heading_f >= 36000.0 {
        heading_f -= 36000.0;
    }
    let heading = heading_f as u16;
    macro_rules! put {
        ($e:expr) => {{
            let n = $e;
            if let Some(n) = n {
                emit(&out[..n]);
                *seq = seq.wrapping_add(1);
            }
        }};
    }
    put!(encode_attitude(
        sys_id,
        1,
        *seq,
        boot_ms,
        s.roll_rad,
        s.pitch_rad,
        s.yaw_rad,
        s.gyro_rad_s[0],
        s.gyro_rad_s[1],
        s.gyro_rad_s[2],
        &mut out
    ));
    if tick.is_multiple_of(every) {
        put!(encode_local_position_ned(
            sys_id,
            1,
            *seq,
            &LocalPositionNed {
                time_boot_ms: boot_ms,
                x: s.pos_ned[0],
                y: s.pos_ned[1],
                z: s.pos_ned[2],
                vx: s.vel_ned[0],
                vy: s.vel_ned[1],
                vz: s.vel_ned[2]
            },
            &mut out
        ));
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
            put!(encode_scaled_imu(sys_id, 1, *seq, &imu, &mut out));
            put!(encode_raw_imu(
                sys_id,
                1,
                *seq,
                &RawImu {
                    time_usec: s.timestamp_us,
                    acc_mg: a,
                    gyro_mrad_s: w,
                    mag_mgauss: s.mag_mgauss,
                    id: 0,
                    temperature_cdegc: (s.temp_c * 100.0) as i16
                },
                &mut out
            ));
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
                put!(encode_scaled_imu2(sys_id, 1, *seq, &i2, &mut out));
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
                put!(encode_scaled_imu3(sys_id, 1, *seq, &i3, &mut out));
            }
        }
        put!(encode_scaled_pressure(
            sys_id,
            1,
            *seq,
            boot_ms,
            s.pressure_pa * 0.01,
            0.0,
            (s.baro_temp_c * 100.0) as i16,
            &mut out
        ));
        if let Some(pa) = s.baro2_pressure_pa {
            if board.baro2_ok {
                put!(encode_scaled_pressure2(
                    sys_id,
                    1,
                    *seq,
                    boot_ms,
                    pa * 0.01,
                    0.0,
                    (s.baro2_temp_c * 100.0) as i16,
                    &mut out
                ));
            }
        }
        let mut servo = [0u16; 8];
        servo.copy_from_slice(&s.pwm_us[..8]);
        put!(encode_servo_output_raw(
            sys_id,
            1,
            *seq,
            s.timestamp_us as u32,
            0,
            &servo,
            &mut out
        ));
        put!(encode_global_position_int(
            sys_id,
            1,
            *seq,
            &GlobalPositionInt {
                time_boot_ms: boot_ms,
                lat: s.gps_lat_e7,
                lon: s.gps_lon_e7,
                alt: s.gps_alt_mm,
                relative_alt: (s.alt_m * 1000.0) as i32,
                vx: (s.vel_ned[0] * 100.0) as i16,
                vy: (s.vel_ned[1] * 100.0) as i16,
                vz: (s.vel_ned[2] * 100.0) as i16,
                hdg: heading
            },
            &mut out
        ));
        put!(encode_nav_controller_output(
            sys_id,
            1,
            *seq,
            &NavControllerOutput {
                nav_roll_deg: s.roll_rad * 57.29578,
                nav_pitch_deg: s.pitch_rad * 57.29578,
                alt_error_m: 0.0,
                aspd_error_mps: 0.0,
                xtrack_error_m: 0.0,
                nav_bearing_deg: (heading / 100) as i16,
                target_bearing_deg: (heading / 100) as i16,
                wp_dist_m: 0
            },
            &mut out
        ));
        let target = AttitudeTargetMsg {
            time_boot_ms: boot_ms,
            q: s.target_att_q,
            body_roll_rate: s.target_rates_rad_s[0],
            body_pitch_rate: s.target_rates_rad_s[1],
            body_yaw_rate: s.target_rates_rad_s[2],
            thrust: s.target_thrust.clamp(0.0, 1.0),
            type_mask: 0,
        };
        put!(encode_attitude_target(sys_id, 1, *seq, &target, &mut out));
    }
    if tick.is_multiple_of(hb_div) {
        put!(encode_heartbeat_with_state(
            sys_id,
            1,
            *seq,
            s.vehicle_class,
            s.mode,
            s.armed,
            heartbeat_sys_state(s.armed, s.prearm_mask == 0, s.cal_active),
            &mut out
        ));
        let mut present = MAV_SYS_STATUS_SENSOR_3D_GYRO
            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
            | MAV_SYS_STATUS_SENSOR_3D_MAG
            | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
            | MAV_SYS_STATUS_SENSOR_GPS
            | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
            | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
            | MAV_SYS_STATUS_SENSOR_YAW_POSITION
            | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
            | MAV_SYS_STATUS_SENSOR_RC_RECEIVER
            | MAV_SYS_STATUS_SENSOR_AHRS
            | MAV_SYS_STATUS_SENSOR_BATTERY
            | MAV_SYS_STATUS_PREARM_CHECK;
        if board.sd_card_ok {
            present |= MAV_SYS_STATUS_SENSOR_LOGGING;
        }
        let mut health = MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
        if s.batt_healthy {
            health |= MAV_SYS_STATUS_SENSOR_BATTERY;
        }
        if s.imu_healthy {
            health |= MAV_SYS_STATUS_SENSOR_3D_GYRO
                | MAV_SYS_STATUS_SENSOR_3D_ACCEL
                | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
                | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
                | MAV_SYS_STATUS_SENSOR_YAW_POSITION
                | MAV_SYS_STATUS_SENSOR_AHRS;
        }
        if s.baro_ok {
            health |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
        }
        if s.mag_ok {
            health |= MAV_SYS_STATUS_SENSOR_3D_MAG;
        }
        if !s.rc_failsafe {
            health |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
        }
        if s.gps_fix_type >= 3 {
            health |= MAV_SYS_STATUS_SENSOR_GPS;
        }
        if board.sd_card_ok {
            health |= MAV_SYS_STATUS_SENSOR_LOGGING;
        }
        if s.prearm_mask == 0 {
            health |= MAV_SYS_STATUS_PREARM_CHECK;
        }
        put!(encode_sys_status(
            sys_id,
            1,
            *seq,
            &SysStatus {
                sensors_present: present,
                sensors_enabled: present,
                sensors_health: health,
                load_dpercent: s.cpu_load_permille,
                voltage_battery_mv: (s.batt_voltage_v * 1000.0) as u16,
                current_battery_ca: (s.batt_current_a * 100.0) as i16,
                battery_remaining_pct: s.batt_remaining_pct,
                drop_rate_comm: 0,
                errors_comm: 0,
                errors_count: [0; 4]
            },
            &mut out
        ));
        put!(encode_system_time(sys_id, 1, *seq, 0, boot_ms, &mut out));
        let mut b = MavBatteryStatus::default();
        b.voltages_mv[0] = (s.batt_voltage_v * 1000.0) as u16;
        b.current_battery_ca = (s.batt_current_a * 100.0) as i16;
        b.battery_remaining_pct = s.batt_remaining_pct;
        put!(encode_battery_status(sys_id, 1, *seq, &b, &mut out));
        let mut power_flags = 0;
        if s.batt_healthy {
            power_flags |= MAV_POWER_STATUS_BRICK_VALID;
        }
        if s.vservo_v >= 4.0 {
            power_flags |= MAV_POWER_STATUS_SERVO_VALID;
        }
        if s.usb_connected {
            power_flags |= MAV_POWER_STATUS_USB_CONNECTED;
        }
        put!(encode_power_status(
            sys_id,
            1,
            *seq,
            &PowerStatus {
                vcc_mv: (s.vdd_5v_v * 1000.0) as u16,
                vservo_mv: (s.vservo_v * 1000.0) as u16,
                flags: power_flags
            },
            &mut out
        ));
        put!(encode_meminfo(
            sys_id,
            1,
            *seq,
            0,
            u16::MAX,
            s.free_mem_bytes,
            &mut out
        ));
        put!(encode_hwstatus(
            sys_id,
            1,
            *seq,
            (s.vdd_5v_v * 1000.0) as u16,
            0,
            &mut out
        ));
        put!(encode_ekf_status_report(
            sys_id,
            1,
            *seq,
            &EkfStatusReport {
                velocity_variance: s.ekf_variances[0],
                pos_horiz_variance: s.ekf_variances[1],
                pos_vert_variance: s.ekf_variances[2],
                compass_variance: s.ekf_variances[3],
                terrain_alt_variance: s.ekf_variances[4],
                flags: s.ekf_flags
            },
            &mut out
        ));
        let mut c = [u16::MAX; 18];
        c[..16].copy_from_slice(&s.rc_channels_us);
        put!(encode_rc_channels(
            sys_id,
            1,
            *seq,
            &RcChannels {
                time_boot_ms: boot_ms,
                chan_raw: c,
                chancount: 16,
                rssi: s.rc_rssi
            },
            &mut out
        ));
        put!(encode_vfr_hud(
            sys_id,
            1,
            *seq,
            &VfrHud {
                airspeed: 0.0,
                groundspeed: sqrt_approx(s.vel_ned[0] * s.vel_ned[0] + s.vel_ned[1] * s.vel_ned[1]),
                alt: s.alt_m,
                climb: -s.vel_ned[2],
                heading: (heading / 100) as i16,
                throttle: s.throttle_pct
            },
            &mut out
        ));
        emit_sensor_offsets(sys_id, seq, s, p, &mut emit);
    }
    if tick % 10 == 3 {
        put!(encode_gps_raw_int(
            sys_id,
            1,
            *seq,
            &GpsRawInt {
                time_usec: s.timestamp_us,
                lat: s.gps_lat_e7,
                lon: s.gps_lon_e7,
                alt: s.gps_alt_mm,
                eph: s.gps_eph,
                epv: s.gps_epv,
                vel: s.gps_vel_cms,
                cog: s.gps_cog_cdeg,
                fix_type: s.gps_fix_type,
                satellites_visible: s.gps_sats
            },
            &mut out
        ));
        put!(encode_vibration(
            sys_id,
            1,
            *seq,
            &VibrationReport {
                time_usec: s.timestamp_us,
                vibration_mps2: s.vibe_mps2,
                clipping: s.vibe_clips
            },
            &mut out
        ));
        put!(encode_ahrs(
            sys_id,
            1,
            *seq,
            &AhrsStatus::default(),
            &mut out
        ));
        put!(encode_ahrs2(
            sys_id,
            1,
            *seq,
            &Ahrs2Status {
                roll_rad: s.roll_rad,
                pitch_rad: s.pitch_rad,
                yaw_rad: s.yaw_rad,
                altitude_m: s.alt_m,
                lat_e7: s.gps_lat_e7,
                lng_e7: s.gps_lon_e7
            },
            &mut out
        ));
    }
    if tick % 100 == 10 && (s.home_valid || s.gps_has_origin) {
        emit_home_position(sys_id, seq, s, &mut emit);
    }
    let _ = board;
}

#[cfg(test)]
extern crate std;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{mavlink_crc_bytes, CRC_EXTRA_ATTITUDE, CRC_EXTRA_HEARTBEAT, MAVLINK_V2_STX};
    use std::vec::Vec;
    fn board() -> TelemetryBoardInfo {
        TelemetryBoardInfo {
            fw_banner: "ArduCopter V4.6.0-RustPilot (v1.0.0)",
            platform_banner: "ChibiOS-compat: RustPilot STM32H743 RevV 480MHz",
            board_name: "CUAV-X7Plus",
            uid_words: (0x1234_5678, 0x9abc_def0, 0x0102_0304),
            icm42688_ok: true,
            icm20689_1_ok: true,
            icm20689_2_ok: false,
            baro1_ok: true,
            baro2_ok: true,
            rm3100_spi1_ok: true,
            rm3100_spi2_ok: false,
            i2c_mag_kind: 0,
            fram_ok: true,
            sd_card_ok: true,
            renode_sim: false,
        }
    }

    fn crc_extra(msg_id: u32) -> u8 {
        match msg_id {
            0 => CRC_EXTRA_HEARTBEAT,
            1 => CRC_EXTRA_SYS_STATUS,
            2 => CRC_EXTRA_SYSTEM_TIME,
            24 => CRC_EXTRA_GPS_RAW_INT,
            26 => CRC_EXTRA_SCALED_IMU,
            27 => CRC_EXTRA_RAW_IMU,
            29 => CRC_EXTRA_SCALED_PRESSURE,
            30 => CRC_EXTRA_ATTITUDE,
            32 => CRC_EXTRA_LOCAL_POSITION_NED,
            33 => CRC_EXTRA_GLOBAL_POSITION_INT,
            36 => CRC_EXTRA_SERVO_OUTPUT_RAW,
            62 => CRC_EXTRA_NAV_CONTROLLER_OUTPUT,
            65 => CRC_EXTRA_RC_CHANNELS,
            74 => CRC_EXTRA_VFR_HUD,
            116 => CRC_EXTRA_SCALED_IMU2,
            129 => CRC_EXTRA_SCALED_IMU3,
            137 => CRC_EXTRA_SCALED_PRESSURE2,
            147 => CRC_EXTRA_BATTERY_STATUS,
            150 => CRC_EXTRA_SENSOR_OFFSETS,
            152 => CRC_EXTRA_MEMINFO,
            163 => CRC_EXTRA_AHRS,
            165 => CRC_EXTRA_HWSTATUS,
            178 => CRC_EXTRA_AHRS2,
            193 => CRC_EXTRA_EKF_STATUS_REPORT,
            241 => CRC_EXTRA_VIBRATION,
            242 => CRC_EXTRA_HOME_POSITION,
            253 => CRC_EXTRA_STATUSTEXT,
            83 => CRC_EXTRA_ATTITUDE_TARGET,
            49 => CRC_EXTRA_GPS_GLOBAL_ORIGIN,
            300 => CRC_EXTRA_PROTOCOL_VERSION,
            125 => CRC_EXTRA_POWER_STATUS,
            _ => panic!("unexpected message id {msg_id}"),
        }
    }

    fn assert_valid_frames(frames: &[Vec<u8>]) {
        assert!(!frames.is_empty());
        for frame in frames {
            assert_eq!(frame[0], MAVLINK_V2_STX);
            let len = frame[1] as usize;
            assert_eq!(frame.len(), 12 + len);
            let id = frame[7] as u32 | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
            let crc = mavlink_crc_bytes(&frame[1..10 + len], crc_extra(id));
            assert_eq!(u16::from_le_bytes([frame[10 + len], frame[11 + len]]), crc);
        }
    }

    #[test]
    fn helper_values_are_stable() {
        assert_eq!(frame_class_banner(1), "QUAD/X");
        assert_eq!(heartbeat_sys_state(false, true, false), MAV_STATE_STANDBY);
    }

    #[test]
    fn banner_frames_have_valid_v2_crc() {
        let mut frames = Vec::new();
        let mut seq = 0;
        emit_ardupilot_banner(&board(), &CoreParams::default(), 1, &mut seq, |f| {
            frames.push(f.to_vec())
        });
        assert_eq!(frames.len(), 8);
        assert_valid_frames(&frames);
    }

    #[test]
    fn periodic_frames_have_valid_crc_on_both_links() {
        for kind in [TelemetryLinkKind::PrimaryUsb, TelemetryLinkKind::TelemRadio] {
            let mut frames = Vec::new();
            let mut seq = 0;
            let snap = TelemetrySnapshotInput {
                home_valid: true,
                gps_has_origin: true,
                imu2_ok: true,
                imu3_ok: true,
                ..Default::default()
            };
            for tick in 0..=20 {
                emit_periodic_telemetry(
                    kind,
                    tick,
                    tick * 50,
                    1,
                    &mut seq,
                    &snap,
                    &CoreParams::default(),
                    &board(),
                    |f| frames.push(f.to_vec()),
                );
            }
            assert_valid_frames(&frames);
        }
    }

    #[test]
    fn sys_status_prearm_bit_tracks_prearm_mask() {
        let mut seq = 0;
        let mut frame = Vec::new();
        let snap = TelemetrySnapshotInput {
            prearm_mask: 1,
            ..Default::default()
        };
        emit_periodic_telemetry(
            TelemetryLinkKind::PrimaryUsb,
            0,
            0,
            1,
            &mut seq,
            &snap,
            &CoreParams::default(),
            &board(),
            |f| {
                if f[7] == 1 {
                    frame = f.to_vec();
                }
            },
        );
        assert_eq!(
            u32::from_le_bytes(frame[18..22].try_into().unwrap()) & MAV_SYS_STATUS_PREARM_CHECK,
            0
        );
        let mut seq = 0;
        let mut frame = Vec::new();
        emit_periodic_telemetry(
            TelemetryLinkKind::PrimaryUsb,
            0,
            0,
            1,
            &mut seq,
            &TelemetrySnapshotInput::default(),
            &CoreParams::default(),
            &board(),
            |f| {
                if f[7] == 1 {
                    frame = f.to_vec();
                }
            },
        );
        assert_ne!(
            u32::from_le_bytes(frame[18..22].try_into().unwrap()) & MAV_SYS_STATUS_PREARM_CHECK,
            0
        );
    }

    #[test]
    fn combined_parameter_indices_cover_core_and_extended() {
        let core = CoreParams::default();
        let ext = ExtendedParams::new();
        let mut seq = 0;
        assert!(emit_param_by_combined_index(
            1,
            &mut seq,
            &core,
            &ext,
            0,
            |_| {}
        ));
        assert!(emit_param_by_combined_index(
            1,
            &mut seq,
            &core,
            &ext,
            CoreParams::param_count(),
            |_| {}
        ));
        assert!(!emit_param_by_combined_index(
            1,
            &mut seq,
            &core,
            &ext,
            CoreParams::param_count() + ext.count(),
            |_| {}
        ));
    }

    #[test]
    fn home_position_and_attitude_target_are_framed() {
        let snap = TelemetrySnapshotInput {
            home_valid: true,
            ..Default::default()
        };
        let mut seq = 0;
        let mut home = Vec::new();
        emit_home_position(1, &mut seq, &snap, |f| home.push(f.to_vec()));
        assert_eq!(home.len(), 2);
        assert_valid_frames(&home);
        let mut target = Vec::new();
        emit_attitude_target(1, &mut seq, 10, &snap, |f| target.push(f.to_vec()));
        assert_eq!(target.len(), 1);
        assert_valid_frames(&target);
    }
}
