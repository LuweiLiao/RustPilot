//! 按需发送的单次消息与发送辅助函数。

use super::TelemetrySnapshotInput;
use crate::mavlink_ardupilot::{
    encode_attitude_target, encode_gps_global_origin, encode_home_position,
    encode_protocol_version, encode_sensor_offsets, AttitudeTargetMsg, MavHomePosition,
    SensorOffsets,
};
use crate::mavlink_gcs::{encode_autopilot_version, AutopilotVersion};
use crate::{encode_param_value_raw, MAV_STATE_ACTIVE, MAV_STATE_CALIBRATING, MAV_STATE_STANDBY};
use rp_params::{CoreParams, ExtendedParams};

pub const fn heartbeat_sys_state(armed: bool, prearm_ok: bool, cal_active: bool) -> u8 {
    if armed {
        MAV_STATE_ACTIVE
    } else if cal_active || !prearm_ok {
        MAV_STATE_CALIBRATING
    } else {
        MAV_STATE_STANDBY
    }
}

pub(super) fn sqrt_approx(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    let mut y = x.max(1.0);
    for _ in 0..6 {
        y = 0.5 * (y + x / y);
    }
    y
}

pub(super) fn send<F: FnMut(&[u8])>(seq: &mut u8, emit: &mut F, out: &[u8; 280], n: Option<usize>) {
    if let Some(n) = n {
        emit(&out[..n]);
        *seq = seq.wrapping_add(1);
    }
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
