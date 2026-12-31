//! 传感器与机载状态类消息的编码器。

use super::{
    Ahrs2Status, AhrsStatus, MavBatteryStatus, RawImu, SensorOffsets, VibrationReport,
    CRC_EXTRA_AHRS, CRC_EXTRA_AHRS2, CRC_EXTRA_BATTERY_STATUS, CRC_EXTRA_HWSTATUS,
    CRC_EXTRA_MEMINFO, CRC_EXTRA_RAW_IMU, CRC_EXTRA_SCALED_IMU2, CRC_EXTRA_SCALED_IMU3,
    CRC_EXTRA_SCALED_PRESSURE2, CRC_EXTRA_SENSOR_OFFSETS, CRC_EXTRA_VIBRATION, MSG_ID_AHRS,
    MSG_ID_AHRS2, MSG_ID_BATTERY_STATUS, MSG_ID_HWSTATUS, MSG_ID_MEMINFO, MSG_ID_RAW_IMU,
    MSG_ID_SCALED_IMU2, MSG_ID_SCALED_IMU3, MSG_ID_SCALED_PRESSURE2, MSG_ID_SENSOR_OFFSETS,
    MSG_ID_VIBRATION,
};
use crate::encode_mavlink_v2;
use crate::mavlink_ext::ScaledImu;

pub fn encode_raw_imu(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    imu: &RawImu,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 29];
    payload[0..8].copy_from_slice(&imu.time_usec.to_le_bytes());
    payload[8..10].copy_from_slice(&imu.acc_mg[0].to_le_bytes());
    payload[10..12].copy_from_slice(&imu.acc_mg[1].to_le_bytes());
    payload[12..14].copy_from_slice(&imu.acc_mg[2].to_le_bytes());
    payload[14..16].copy_from_slice(&imu.gyro_mrad_s[0].to_le_bytes());
    payload[16..18].copy_from_slice(&imu.gyro_mrad_s[1].to_le_bytes());
    payload[18..20].copy_from_slice(&imu.gyro_mrad_s[2].to_le_bytes());
    payload[20..22].copy_from_slice(&imu.mag_mgauss[0].to_le_bytes());
    payload[22..24].copy_from_slice(&imu.mag_mgauss[1].to_le_bytes());
    payload[24..26].copy_from_slice(&imu.mag_mgauss[2].to_le_bytes());
    payload[26] = imu.id;
    payload[27..29].copy_from_slice(&imu.temperature_cdegc.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_RAW_IMU,
        CRC_EXTRA_RAW_IMU,
        &payload,
        out,
    )
}

// SCALED_IMU2 (msg 116) & SCALED_IMU3 (msg 129) & SCALED_PRESSURE2 (msg 137)
fn encode_scaled_imu_with_id(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    msg_id: u32,
    crc_extra: u8,
    imu: &ScaledImu,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 24];
    payload[0..4].copy_from_slice(&imu.time_boot_ms.to_le_bytes());
    payload[4..6].copy_from_slice(&imu.acc_mg[0].to_le_bytes());
    payload[6..8].copy_from_slice(&imu.acc_mg[1].to_le_bytes());
    payload[8..10].copy_from_slice(&imu.acc_mg[2].to_le_bytes());
    payload[10..12].copy_from_slice(&imu.gyro_mrad_s[0].to_le_bytes());
    payload[12..14].copy_from_slice(&imu.gyro_mrad_s[1].to_le_bytes());
    payload[14..16].copy_from_slice(&imu.gyro_mrad_s[2].to_le_bytes());
    payload[16..18].copy_from_slice(&imu.mag_mgauss[0].to_le_bytes());
    payload[18..20].copy_from_slice(&imu.mag_mgauss[1].to_le_bytes());
    payload[20..22].copy_from_slice(&imu.mag_mgauss[2].to_le_bytes());
    payload[22..24].copy_from_slice(&imu.temperature_cdegc.to_le_bytes());
    encode_mavlink_v2(sys_id, comp_id, seq, msg_id, crc_extra, &payload, out)
}

pub fn encode_scaled_imu2(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    imu: &ScaledImu,
    out: &mut [u8],
) -> Option<usize> {
    encode_scaled_imu_with_id(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SCALED_IMU2,
        CRC_EXTRA_SCALED_IMU2,
        imu,
        out,
    )
}

pub fn encode_scaled_imu3(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    imu: &ScaledImu,
    out: &mut [u8],
) -> Option<usize> {
    encode_scaled_imu_with_id(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SCALED_IMU3,
        CRC_EXTRA_SCALED_IMU3,
        imu,
        out,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn encode_scaled_pressure2(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_boot_ms: u32,
    press_abs_hpa: f32,
    press_diff_hpa: f32,
    temperature_cdegc: i16,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 14];
    payload[0..4].copy_from_slice(&time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&press_abs_hpa.to_le_bytes());
    payload[8..12].copy_from_slice(&press_diff_hpa.to_le_bytes());
    payload[12..14].copy_from_slice(&temperature_cdegc.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SCALED_PRESSURE2,
        CRC_EXTRA_SCALED_PRESSURE2,
        &payload,
        out,
    )
}

pub fn encode_battery_status(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    b: &MavBatteryStatus,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 41];
    payload[0..4].copy_from_slice(&b.current_consumed_mah.to_le_bytes());
    payload[4..8].copy_from_slice(&b.energy_consumed_hj.to_le_bytes());
    payload[8..10].copy_from_slice(&b.temperature_cdegc.to_le_bytes());
    for (i, &mv) in b.voltages_mv.iter().enumerate() {
        payload[10 + i * 2..12 + i * 2].copy_from_slice(&mv.to_le_bytes());
    }
    payload[30..32].copy_from_slice(&b.current_battery_ca.to_le_bytes());
    payload[32] = b.id;
    payload[33] = b.battery_function;
    payload[34] = b.battery_type;
    payload[35] = b.battery_remaining_pct as u8;
    payload[36..40].copy_from_slice(&b.time_remaining_s.to_le_bytes());
    payload[40] = b.charge_state;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_BATTERY_STATUS,
        CRC_EXTRA_BATTERY_STATUS,
        &payload,
        out,
    )
}

// MEMINFO (152), AHRS (163), HWSTATUS (165), AHRS2 (178)
pub fn encode_meminfo(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    brkval: u16,
    freemem: u16,
    freemem32: u32,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 8];
    payload[0..2].copy_from_slice(&brkval.to_le_bytes());
    payload[2..4].copy_from_slice(&freemem.to_le_bytes());
    payload[4..8].copy_from_slice(&freemem32.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MEMINFO,
        CRC_EXTRA_MEMINFO,
        &payload,
        out,
    )
}

pub fn encode_ahrs(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    a: &AhrsStatus,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 28];
    payload[0..4].copy_from_slice(&a.omega_ix.to_le_bytes());
    payload[4..8].copy_from_slice(&a.omega_iy.to_le_bytes());
    payload[8..12].copy_from_slice(&a.omega_iz.to_le_bytes());
    payload[12..16].copy_from_slice(&a.accel_weight.to_le_bytes());
    payload[16..20].copy_from_slice(&a.renorm_val.to_le_bytes());
    payload[20..24].copy_from_slice(&a.error_rp.to_le_bytes());
    payload[24..28].copy_from_slice(&a.error_yaw.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_AHRS,
        CRC_EXTRA_AHRS,
        &payload,
        out,
    )
}

pub fn encode_hwstatus(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    vcc_mv: u16,
    i2c_err: u8,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 3];
    payload[0..2].copy_from_slice(&vcc_mv.to_le_bytes());
    payload[2] = i2c_err;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_HWSTATUS,
        CRC_EXTRA_HWSTATUS,
        &payload,
        out,
    )
}

pub fn encode_ahrs2(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    a: &Ahrs2Status,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 24];
    payload[0..4].copy_from_slice(&a.roll_rad.to_le_bytes());
    payload[4..8].copy_from_slice(&a.pitch_rad.to_le_bytes());
    payload[8..12].copy_from_slice(&a.yaw_rad.to_le_bytes());
    payload[12..16].copy_from_slice(&a.altitude_m.to_le_bytes());
    payload[16..20].copy_from_slice(&a.lat_e7.to_le_bytes());
    payload[20..24].copy_from_slice(&a.lng_e7.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_AHRS2,
        CRC_EXTRA_AHRS2,
        &payload,
        out,
    )
}

pub fn encode_vibration(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    v: &VibrationReport,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 32];
    payload[0..8].copy_from_slice(&v.time_usec.to_le_bytes());
    payload[8..12].copy_from_slice(&v.vibration_mps2[0].to_le_bytes());
    payload[12..16].copy_from_slice(&v.vibration_mps2[1].to_le_bytes());
    payload[16..20].copy_from_slice(&v.vibration_mps2[2].to_le_bytes());
    payload[20..24].copy_from_slice(&v.clipping[0].to_le_bytes());
    payload[24..28].copy_from_slice(&v.clipping[1].to_le_bytes());
    payload[28..32].copy_from_slice(&v.clipping[2].to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_VIBRATION,
        CRC_EXTRA_VIBRATION,
        &payload,
        out,
    )
}

pub fn encode_sensor_offsets(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    o: &SensorOffsets,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 42];
    payload[0..4].copy_from_slice(&o.mag_declination_rad.to_le_bytes());
    payload[4..8].copy_from_slice(&o.raw_press_pa.to_le_bytes());
    payload[8..12].copy_from_slice(&o.raw_temp_cdeg.to_le_bytes());
    payload[12..16].copy_from_slice(&o.gyro_cal[0].to_le_bytes());
    payload[16..20].copy_from_slice(&o.gyro_cal[1].to_le_bytes());
    payload[20..24].copy_from_slice(&o.gyro_cal[2].to_le_bytes());
    payload[24..28].copy_from_slice(&o.accel_cal[0].to_le_bytes());
    payload[28..32].copy_from_slice(&o.accel_cal[1].to_le_bytes());
    payload[32..36].copy_from_slice(&o.accel_cal[2].to_le_bytes());
    payload[36..38].copy_from_slice(&o.mag_ofs[0].to_le_bytes());
    payload[38..40].copy_from_slice(&o.mag_ofs[1].to_le_bytes());
    payload[40..42].copy_from_slice(&o.mag_ofs[2].to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SENSOR_OFFSETS,
        CRC_EXTRA_SENSOR_OFFSETS,
        &payload,
        out,
    )
}
