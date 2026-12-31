//! 扩展消息编码器。

use super::{
    FileTransferProtocol, ScaledImu, SysStatus, CRC_EXTRA_COMMAND_ACK, CRC_EXTRA_COMMAND_LONG,
    CRC_EXTRA_FILE_TRANSFER_PROTOCOL, CRC_EXTRA_SCALED_IMU, CRC_EXTRA_SCALED_PRESSURE,
    CRC_EXTRA_SERVO_OUTPUT_RAW, CRC_EXTRA_STATUSTEXT, CRC_EXTRA_SYS_STATUS, MSG_ID_COMMAND_ACK,
    MSG_ID_COMMAND_LONG, MSG_ID_FILE_TRANSFER_PROTOCOL, MSG_ID_SCALED_IMU, MSG_ID_SCALED_PRESSURE,
    MSG_ID_SERVO_OUTPUT_RAW, MSG_ID_STATUSTEXT, MSG_ID_SYS_STATUS,
};
use crate::encode_mavlink_v2;

/// 编码 `SYS_STATUS`（msg_id = 1, CRC_EXTRA = 124，基础载荷 31 字节）
pub fn encode_sys_status(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    status: &SysStatus,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 31];
    payload[0..4].copy_from_slice(&status.sensors_present.to_le_bytes());
    payload[4..8].copy_from_slice(&status.sensors_enabled.to_le_bytes());
    payload[8..12].copy_from_slice(&status.sensors_health.to_le_bytes());
    payload[12..14].copy_from_slice(&status.load_dpercent.to_le_bytes());
    payload[14..16].copy_from_slice(&status.voltage_battery_mv.to_le_bytes());
    payload[16..18].copy_from_slice(&status.current_battery_ca.to_le_bytes());
    payload[18..20].copy_from_slice(&status.drop_rate_comm.to_le_bytes());
    payload[20..22].copy_from_slice(&status.errors_comm.to_le_bytes());
    payload[22..24].copy_from_slice(&status.errors_count[0].to_le_bytes());
    payload[24..26].copy_from_slice(&status.errors_count[1].to_le_bytes());
    payload[26..28].copy_from_slice(&status.errors_count[2].to_le_bytes());
    payload[28..30].copy_from_slice(&status.errors_count[3].to_le_bytes());
    payload[30] = status.battery_remaining_pct as u8;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SYS_STATUS,
        CRC_EXTRA_SYS_STATUS,
        &payload,
        out,
    )
}

/// 编码 `SCALED_IMU`（msg_id = 26, CRC_EXTRA = 170，22 字节基础 + 2 字节 v2 扩展温度 = 24 字节）
pub fn encode_scaled_imu(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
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
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SCALED_IMU,
        CRC_EXTRA_SCALED_IMU,
        &payload,
        out,
    )
}

/// 编码 `SCALED_PRESSURE`（msg_id = 29, CRC_EXTRA = 115，基础载荷 14 字节）
///
/// - `press_abs_hpa`: 绝对气压（hPa = mbar）
/// - `press_diff_hpa`: 差压（hPa，无空速计时填 0.0）
/// - `temperature_cdegc`: 温度（0.01 °C）
#[allow(clippy::too_many_arguments)]
pub fn encode_scaled_pressure(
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
        MSG_ID_SCALED_PRESSURE,
        CRC_EXTRA_SCALED_PRESSURE,
        &payload,
        out,
    )
}

/// 编码 `SERVO_OUTPUT_RAW`（msg_id = 36, CRC_EXTRA = 222，基础载荷 21 字节，8 路 PWM）
pub fn encode_servo_output_raw(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_usec: u32,
    port: u8,
    servo_raw: &[u16; 8],
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 21];
    payload[0..4].copy_from_slice(&time_usec.to_le_bytes());
    for (i, &val) in servo_raw.iter().enumerate() {
        let off = 4 + i * 2;
        payload[off..off + 2].copy_from_slice(&val.to_le_bytes());
    }
    payload[20] = port;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SERVO_OUTPUT_RAW,
        CRC_EXTRA_SERVO_OUTPUT_RAW,
        &payload,
        out,
    )
}

/// 编码 `STATUSTEXT`（msg_id = 253, CRC_EXTRA = 83，基础载荷 51 字节：severity + text[50]）
pub fn encode_statustext(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    severity: u8,
    text: &str,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 51];
    payload[0] = severity;
    let bytes = text.as_bytes();
    let n = bytes.len().min(50);
    payload[1..1 + n].copy_from_slice(&bytes[..n]);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_STATUSTEXT,
        CRC_EXTRA_STATUSTEXT,
        &payload,
        out,
    )
}

/// 编码 `COMMAND_LONG`（msg_id = 76, CRC_EXTRA = 152，载荷 33 字节）
#[allow(clippy::too_many_arguments)]
pub fn encode_command_long(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    command: u16,
    confirmation: u8,
    params: [f32; 7],
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 33];
    for (i, p) in params.iter().enumerate() {
        let off = i * 4;
        payload[off..off + 4].copy_from_slice(&p.to_le_bytes());
    }
    payload[28..30].copy_from_slice(&command.to_le_bytes());
    payload[30] = target_system;
    payload[31] = target_component;
    payload[32] = confirmation;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_COMMAND_LONG,
        CRC_EXTRA_COMMAND_LONG,
        &payload,
        out,
    )
}

/// 编码 `COMMAND_ACK`（msg_id = 77, CRC_EXTRA = 143，基础 3 字节）
pub fn encode_command_ack(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    command: u16,
    result: u8,
    out: &mut [u8],
) -> Option<usize> {
    encode_command_ack_targeted(sys_id, comp_id, seq, command, result, 0, 0, out)
}

/// 编码带 MAVLink v2 目标地址扩展字段的 `COMMAND_ACK`（target 为 0 时自动零截断为 3 字节）
#[allow(clippy::too_many_arguments)]
pub fn encode_command_ack_targeted(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    command: u16,
    result: u8,
    target_system: u8,
    target_component: u8,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 10];
    payload[0..2].copy_from_slice(&command.to_le_bytes());
    payload[2] = result;
    // payload[3] = progress (0), payload[4..8] = result_param2 (0)
    payload[8] = target_system;
    payload[9] = target_component;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_COMMAND_ACK,
        CRC_EXTRA_COMMAND_ACK,
        &payload,
        out,
    )
}

/// 编码 `FILE_TRANSFER_PROTOCOL`（msg_id = 110, CRC_EXTRA = 84，最大帧长 266 字节，自动尾零截断）
pub fn encode_file_transfer_protocol(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    ftp: &FileTransferProtocol,
    out: &mut [u8],
) -> Option<usize> {
    let mut wire = [0u8; 254];
    wire[0] = ftp.target_network;
    wire[1] = ftp.target_system;
    wire[2] = ftp.target_component;
    wire[3..254].copy_from_slice(&ftp.payload);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_FILE_TRANSFER_PROTOCOL,
        CRC_EXTRA_FILE_TRANSFER_PROTOCOL,
        &wire,
        out,
    )
}
