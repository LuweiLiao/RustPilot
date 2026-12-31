//! ArduPilot 全量常用 MAVLink v2 遥测与握手消息扩展（纯 `no_std`，零堆分配）。
//!
//! 补齐 Mission Planner / QGroundControl / MAVProxy 在连接 ArduPilot 飞控时
//! 标准读取与展示的全部核心消息（严格对齐 `common.xml` & `ardupilotmega.xml` 线缆排序与 `CRC_EXTRA`）：
//! - `SYSTEM_TIME` (2), `RAW_IMU` (27), `LOCAL_POSITION_NED` (32), `NAV_CONTROLLER_OUTPUT` (62)
//! - `REQUEST_DATA_STREAM` (66, 入站), `RC_CHANNELS_OVERRIDE` (70, 入站)
//! - `SCALED_IMU2` (116), `SCALED_IMU3` (129), `SCALED_PRESSURE2` (137)
//! - `BATTERY_STATUS` (147), `MEMINFO` (152), `AHRS` (163), `HWSTATUS` (165), `AHRS2` (178)
//! - `VIBRATION` (241), `HOME_POSITION` (242), `PROTOCOL_VERSION` (300)

use crate::mavlink_ext::ScaledImu;
use crate::{encode_mavlink_v2, mavlink_crc_bytes, MAVLINK_V2_STX};

pub const MAVLINK_V1_STX: u8 = 0xFE;

// ============================================================================
// 官方 MAVLink 消息 ID 与 CRC_EXTRA（均由单测按 XML 字段表自动复算校验）
// ============================================================================

pub const MSG_ID_SYSTEM_TIME: u32 = 2;
pub const MSG_ID_RAW_IMU: u32 = 27;
pub const MSG_ID_LOCAL_POSITION_NED: u32 = 32;
pub const MSG_ID_SET_GPS_GLOBAL_ORIGIN: u32 = 48;
pub const MSG_ID_GPS_GLOBAL_ORIGIN: u32 = 49;
pub const MSG_ID_NAV_CONTROLLER_OUTPUT: u32 = 62;
pub const MSG_ID_REQUEST_DATA_STREAM: u32 = 66;
pub const MSG_ID_RC_CHANNELS_OVERRIDE: u32 = 70;
pub const MSG_ID_ATTITUDE_TARGET: u32 = 83;
pub const MSG_ID_TIMESYNC: u32 = 111;
pub const MSG_ID_SCALED_IMU2: u32 = 116;
pub const MSG_ID_LOG_REQUEST_LIST: u32 = 117;
pub const MSG_ID_LOG_ENTRY: u32 = 118;
pub const MSG_ID_LOG_REQUEST_DATA: u32 = 119;
pub const MSG_ID_LOG_DATA: u32 = 120;
pub const MSG_ID_LOG_ERASE: u32 = 121;
pub const MSG_ID_LOG_REQUEST_END: u32 = 122;
pub const MSG_ID_SCALED_IMU3: u32 = 129;
pub const MSG_ID_SCALED_PRESSURE2: u32 = 137;
pub const MSG_ID_BATTERY_STATUS: u32 = 147;
pub const MSG_ID_SENSOR_OFFSETS: u32 = 150;
pub const MSG_ID_MEMINFO: u32 = 152;
pub const MSG_ID_AHRS: u32 = 163;
pub const MSG_ID_HWSTATUS: u32 = 165;
pub const MSG_ID_AHRS2: u32 = 178;
pub const MSG_ID_VIBRATION: u32 = 241;
pub const MSG_ID_HOME_POSITION: u32 = 242;
pub const MSG_ID_PROTOCOL_VERSION: u32 = 300;

pub const CRC_EXTRA_SYSTEM_TIME: u8 = 137;
pub const CRC_EXTRA_RAW_IMU: u8 = 144;
pub const CRC_EXTRA_LOCAL_POSITION_NED: u8 = 185;
pub const CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN: u8 = 41;
pub const CRC_EXTRA_GPS_GLOBAL_ORIGIN: u8 = 39;
pub const CRC_EXTRA_NAV_CONTROLLER_OUTPUT: u8 = 183;
pub const CRC_EXTRA_REQUEST_DATA_STREAM: u8 = 148;
pub const CRC_EXTRA_RC_CHANNELS_OVERRIDE: u8 = 124;
pub const CRC_EXTRA_ATTITUDE_TARGET: u8 = 22;
pub const CRC_EXTRA_TIMESYNC: u8 = 34;
pub const CRC_EXTRA_SCALED_IMU2: u8 = 76;
pub const CRC_EXTRA_LOG_REQUEST_LIST: u8 = 128;
pub const CRC_EXTRA_LOG_ENTRY: u8 = 56;
pub const CRC_EXTRA_LOG_REQUEST_DATA: u8 = 116;
pub const CRC_EXTRA_LOG_DATA: u8 = 134;
pub const CRC_EXTRA_LOG_ERASE: u8 = 237;
pub const CRC_EXTRA_LOG_REQUEST_END: u8 = 203;
pub const CRC_EXTRA_SCALED_IMU3: u8 = 46;
pub const CRC_EXTRA_SCALED_PRESSURE2: u8 = 195;
pub const CRC_EXTRA_BATTERY_STATUS: u8 = 154;
pub const CRC_EXTRA_SENSOR_OFFSETS: u8 = 134;
pub const CRC_EXTRA_MEMINFO: u8 = 208;
pub const CRC_EXTRA_AHRS: u8 = 127;
pub const CRC_EXTRA_HWSTATUS: u8 = 21;
pub const CRC_EXTRA_AHRS2: u8 = 47;
pub const CRC_EXTRA_VIBRATION: u8 = 90;
pub const CRC_EXTRA_HOME_POSITION: u8 = 104;
pub const CRC_EXTRA_PROTOCOL_VERSION: u8 = 217;

pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;
pub const MAV_CMD_NAV_LAND: u16 = 21;
pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;
pub const MAV_CMD_DO_CHANGE_SPEED: u16 = 178;
pub const MAV_CMD_DO_SET_HOME: u16 = 179;
pub const MAV_CMD_DO_SET_SERVO: u16 = 183;
pub const MAV_CMD_PREFLIGHT_STORAGE: u16 = 245;
pub const MAV_CMD_MISSION_START: u16 = 300;
pub const MAV_CMD_SET_MESSAGE_INTERVAL: u16 = 511;
pub const MAV_CMD_DO_SEND_BANNER: u16 = 42428;

// ============================================================================
// 1. SYSTEM_TIME (msg 2, 12B)
// ============================================================================

pub fn encode_system_time(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_unix_usec: u64,
    time_boot_ms: u32,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 12];
    payload[0..8].copy_from_slice(&time_unix_usec.to_le_bytes());
    payload[8..12].copy_from_slice(&time_boot_ms.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SYSTEM_TIME,
        CRC_EXTRA_SYSTEM_TIME,
        &payload,
        out,
    )
}

// ============================================================================
// 2. RAW_IMU (msg 27, 26B base + 3B ext = 29B)
// ============================================================================

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RawImu {
    pub time_usec: u64,
    pub acc_mg: [i16; 3],
    pub gyro_mrad_s: [i16; 3],
    pub mag_mgauss: [i16; 3],
    pub id: u8,
    pub temperature_cdegc: i16,
}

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

// ============================================================================
// 3. SCALED_IMU2 (msg 116) & SCALED_IMU3 (msg 129) & SCALED_PRESSURE2 (msg 137)
// ============================================================================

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

// ============================================================================
// 4. LOCAL_POSITION_NED (msg 32, 28B) & NAV_CONTROLLER_OUTPUT (msg 62, 26B)
// ============================================================================

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LocalPositionNed {
    pub time_boot_ms: u32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub vx: f32,
    pub vy: f32,
    pub vz: f32,
}

pub fn encode_local_position_ned(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    pos: &LocalPositionNed,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 28];
    payload[0..4].copy_from_slice(&pos.time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&pos.x.to_le_bytes());
    payload[8..12].copy_from_slice(&pos.y.to_le_bytes());
    payload[12..16].copy_from_slice(&pos.z.to_le_bytes());
    payload[16..20].copy_from_slice(&pos.vx.to_le_bytes());
    payload[20..24].copy_from_slice(&pos.vy.to_le_bytes());
    payload[24..28].copy_from_slice(&pos.vz.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_LOCAL_POSITION_NED,
        CRC_EXTRA_LOCAL_POSITION_NED,
        &payload,
        out,
    )
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct NavControllerOutput {
    pub nav_roll_deg: f32,
    pub nav_pitch_deg: f32,
    pub alt_error_m: f32,
    pub aspd_error_mps: f32,
    pub xtrack_error_m: f32,
    pub nav_bearing_deg: i16,
    pub target_bearing_deg: i16,
    pub wp_dist_m: u16,
}

pub fn encode_nav_controller_output(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    nav: &NavControllerOutput,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 26];
    payload[0..4].copy_from_slice(&nav.nav_roll_deg.to_le_bytes());
    payload[4..8].copy_from_slice(&nav.nav_pitch_deg.to_le_bytes());
    payload[8..12].copy_from_slice(&nav.alt_error_m.to_le_bytes());
    payload[12..16].copy_from_slice(&nav.aspd_error_mps.to_le_bytes());
    payload[16..20].copy_from_slice(&nav.xtrack_error_m.to_le_bytes());
    payload[20..22].copy_from_slice(&nav.nav_bearing_deg.to_le_bytes());
    payload[22..24].copy_from_slice(&nav.target_bearing_deg.to_le_bytes());
    payload[24..26].copy_from_slice(&nav.wp_dist_m.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_NAV_CONTROLLER_OUTPUT,
        CRC_EXTRA_NAV_CONTROLLER_OUTPUT,
        &payload,
        out,
    )
}

// ============================================================================
// 5. BATTERY_STATUS (msg 147, 36B base + 5B ext = 41B)
// ============================================================================

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MavBatteryStatus {
    pub current_consumed_mah: i32,
    pub energy_consumed_hj: i32,
    pub temperature_cdegc: i16,
    pub voltages_mv: [u16; 10],
    pub current_battery_ca: i16,
    pub id: u8,
    pub battery_function: u8,
    pub battery_type: u8,
    pub battery_remaining_pct: i8,
    pub time_remaining_s: i32,
    pub charge_state: u8,
}

impl Default for MavBatteryStatus {
    fn default() -> Self {
        Self {
            current_consumed_mah: -1,
            energy_consumed_hj: -1,
            temperature_cdegc: i16::MAX,
            voltages_mv: [u16::MAX; 10],
            current_battery_ca: -1,
            id: 0,
            battery_function: 1, // MAV_BATTERY_FUNCTION_ALL
            battery_type: 1,     // MAV_BATTERY_TYPE_LIPO
            battery_remaining_pct: -1,
            time_remaining_s: 0,
            charge_state: 1, // MAV_BATTERY_CHARGE_STATE_OK
        }
    }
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

// ============================================================================
// 6. MEMINFO (152), AHRS (163), HWSTATUS (165), AHRS2 (178)
// ============================================================================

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

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AhrsStatus {
    pub omega_ix: f32,
    pub omega_iy: f32,
    pub omega_iz: f32,
    pub accel_weight: f32,
    pub renorm_val: f32,
    pub error_rp: f32,
    pub error_yaw: f32,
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

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Ahrs2Status {
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub altitude_m: f32,
    pub lat_e7: i32,
    pub lng_e7: i32,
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

// ============================================================================
// 7. VIBRATION (241), HOME_POSITION (242), PROTOCOL_VERSION (300)
// ============================================================================

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct VibrationReport {
    pub time_usec: u64,
    pub vibration_mps2: [f32; 3],
    pub clipping: [u32; 3],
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

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MavHomePosition {
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_mm: i32,
    pub local_xyz: [f32; 3],
    pub q: [f32; 4],
    pub approach_xyz: [f32; 3],
}

pub fn encode_home_position(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    h: &MavHomePosition,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 52];
    payload[0..4].copy_from_slice(&h.latitude_e7.to_le_bytes());
    payload[4..8].copy_from_slice(&h.longitude_e7.to_le_bytes());
    payload[8..12].copy_from_slice(&h.altitude_mm.to_le_bytes());
    payload[12..16].copy_from_slice(&h.local_xyz[0].to_le_bytes());
    payload[16..20].copy_from_slice(&h.local_xyz[1].to_le_bytes());
    payload[20..24].copy_from_slice(&h.local_xyz[2].to_le_bytes());
    payload[24..28].copy_from_slice(&h.q[0].to_le_bytes());
    payload[28..32].copy_from_slice(&h.q[1].to_le_bytes());
    payload[32..36].copy_from_slice(&h.q[2].to_le_bytes());
    payload[36..40].copy_from_slice(&h.q[3].to_le_bytes());
    payload[40..44].copy_from_slice(&h.approach_xyz[0].to_le_bytes());
    payload[44..48].copy_from_slice(&h.approach_xyz[1].to_le_bytes());
    payload[48..52].copy_from_slice(&h.approach_xyz[2].to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_HOME_POSITION,
        CRC_EXTRA_HOME_POSITION,
        &payload,
        out,
    )
}

pub fn encode_protocol_version(sys_id: u8, comp_id: u8, seq: u8, out: &mut [u8]) -> Option<usize> {
    let mut payload = [0u8; 22];
    payload[0..2].copy_from_slice(&200u16.to_le_bytes());
    payload[2..4].copy_from_slice(&100u16.to_le_bytes());
    payload[4..6].copy_from_slice(&200u16.to_le_bytes());
    payload[6..14].copy_from_slice(b"mavlink2");
    payload[14..22].copy_from_slice(b"rp-v0.70");
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_PROTOCOL_VERSION,
        CRC_EXTRA_PROTOCOL_VERSION,
        &payload,
        out,
    )
}

// ============================================================================
// 8. 入站 REQUEST_DATA_STREAM (66) & RC_CHANNELS_OVERRIDE (70) 解码
// ============================================================================

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RequestDataStream {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub req_message_rate: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub req_stream_id: u8,
    pub start_stop: u8,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RcChannelsOverride {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub chan_raw: [u16; 8],
    pub target_system: u8,
    pub target_component: u8,
}

/// 统一校验 MAVLink v2 (`0xFD`) 或 MAVLink v1 (`0xFE`) 单帧并返回 `(src_sys, src_comp, msg_id, payload)`
pub fn unpack_mavlink_v1_or_v2(
    frame: &[u8],
    expected_crc_extra: u8,
) -> Option<(u8, u8, u32, &[u8])> {
    if frame.is_empty() {
        return None;
    }
    match frame[0] {
        MAVLINK_V2_STX => {
            if frame.len() < 12 {
                return None;
            }
            let len = frame[1] as usize;
            let sig = if (frame[2] & 0x01) != 0 { 13 } else { 0 };
            if frame.len() != 12 + len + sig {
                return None;
            }
            let msg_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
            let expect = mavlink_crc_bytes(&frame[1..10 + len], expected_crc_extra);
            let actual = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
            if actual != expect {
                return None;
            }
            Some((frame[5], frame[6], msg_id, &frame[10..10 + len]))
        }
        MAVLINK_V1_STX => {
            if frame.len() < 8 {
                return None;
            }
            let len = frame[1] as usize;
            if frame.len() != 8 + len {
                return None;
            }
            let msg_id = frame[5] as u32;
            let expect = mavlink_crc_bytes(&frame[1..6 + len], expected_crc_extra);
            let actual = u16::from_le_bytes([frame[6 + len], frame[7 + len]]);
            if actual != expect {
                return None;
            }
            Some((frame[3], frame[4], msg_id, &frame[6..6 + len]))
        }
        _ => None,
    }
}

pub fn decode_request_data_stream(frame: &[u8]) -> Option<RequestDataStream> {
    let (sys, comp, msg_id, payload) =
        unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_REQUEST_DATA_STREAM)?;
    if msg_id != MSG_ID_REQUEST_DATA_STREAM {
        return None;
    }
    let mut full = [0u8; 6];
    let n = payload.len().min(6);
    full[..n].copy_from_slice(&payload[..n]);
    Some(RequestDataStream {
        src_sys_id: sys,
        src_comp_id: comp,
        req_message_rate: u16::from_le_bytes([full[0], full[1]]),
        target_system: full[2],
        target_component: full[3],
        req_stream_id: full[4],
        start_stop: full[5],
    })
}

pub fn decode_rc_channels_override(frame: &[u8]) -> Option<RcChannelsOverride> {
    let (sys, comp, msg_id, payload) =
        unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_RC_CHANNELS_OVERRIDE)?;
    if msg_id != MSG_ID_RC_CHANNELS_OVERRIDE {
        return None;
    }
    let mut full = [0u8; 18];
    let n = payload.len().min(18);
    full[..n].copy_from_slice(&payload[..n]);
    let mut chan_raw = [0u16; 8];
    for i in 0..8 {
        chan_raw[i] = u16::from_le_bytes([full[i * 2], full[i * 2 + 1]]);
    }
    Some(RcChannelsOverride {
        src_sys_id: sys,
        src_comp_id: comp,
        chan_raw,
        target_system: full[16],
        target_component: full[17],
    })
}

// ============================================================================
// 9. v0.8 Mission Planner 全页面交互扩展：
//    SENSOR_OFFSETS (150), GPS_GLOBAL_ORIGIN (49) / SET_GPS_GLOBAL_ORIGIN (48),
//    ATTITUDE_TARGET (83), TIMESYNC (111), LOG_REQUEST_LIST/ENTRY/DATA/ERASE/END (117..122)
// ============================================================================

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct SensorOffsets {
    pub mag_declination_rad: f32,
    pub raw_press_pa: i32,
    pub raw_temp_cdeg: i32,
    pub gyro_cal: [f32; 3],
    pub accel_cal: [f32; 3],
    pub mag_ofs: [i16; 3],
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

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SetGpsGlobalOrigin {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_mm: i32,
    pub target_system: u8,
}

pub fn decode_set_gps_global_origin(frame: &[u8]) -> Option<SetGpsGlobalOrigin> {
    let (sys, comp, msg_id, payload) =
        unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN)?;
    if msg_id != MSG_ID_SET_GPS_GLOBAL_ORIGIN {
        return None;
    }
    let mut full = [0u8; 13];
    let n = payload.len().min(13);
    full[..n].copy_from_slice(&payload[..n]);
    Some(SetGpsGlobalOrigin {
        src_sys_id: sys,
        src_comp_id: comp,
        latitude_e7: i32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        longitude_e7: i32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        altitude_mm: i32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        target_system: full[12],
    })
}

#[allow(clippy::too_many_arguments)]
pub fn encode_gps_global_origin(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    latitude_e7: i32,
    longitude_e7: i32,
    altitude_mm: i32,
    time_usec: u64,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 20];
    payload[0..4].copy_from_slice(&latitude_e7.to_le_bytes());
    payload[4..8].copy_from_slice(&longitude_e7.to_le_bytes());
    payload[8..12].copy_from_slice(&altitude_mm.to_le_bytes());
    payload[12..20].copy_from_slice(&time_usec.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_GPS_GLOBAL_ORIGIN,
        CRC_EXTRA_GPS_GLOBAL_ORIGIN,
        &payload,
        out,
    )
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AttitudeTargetMsg {
    pub time_boot_ms: u32,
    pub q: [f32; 4],
    pub body_roll_rate: f32,
    pub body_pitch_rate: f32,
    pub body_yaw_rate: f32,
    pub thrust: f32,
    pub type_mask: u8,
}

pub fn encode_attitude_target(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    t: &AttitudeTargetMsg,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 37];
    payload[0..4].copy_from_slice(&t.time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&t.q[0].to_le_bytes());
    payload[8..12].copy_from_slice(&t.q[1].to_le_bytes());
    payload[12..16].copy_from_slice(&t.q[2].to_le_bytes());
    payload[16..20].copy_from_slice(&t.q[3].to_le_bytes());
    payload[20..24].copy_from_slice(&t.body_roll_rate.to_le_bytes());
    payload[24..28].copy_from_slice(&t.body_pitch_rate.to_le_bytes());
    payload[28..32].copy_from_slice(&t.body_yaw_rate.to_le_bytes());
    payload[32..36].copy_from_slice(&t.thrust.to_le_bytes());
    payload[36] = t.type_mask;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_ATTITUDE_TARGET,
        CRC_EXTRA_ATTITUDE_TARGET,
        &payload,
        out,
    )
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TimesyncMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub tc1: i64,
    pub ts1: i64,
}

pub fn decode_timesync(frame: &[u8]) -> Option<TimesyncMsg> {
    let (sys, comp, msg_id, payload) = unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_TIMESYNC)?;
    if msg_id != MSG_ID_TIMESYNC {
        return None;
    }
    let mut full = [0u8; 16];
    let n = payload.len().min(16);
    full[..n].copy_from_slice(&payload[..n]);
    Some(TimesyncMsg {
        src_sys_id: sys,
        src_comp_id: comp,
        tc1: i64::from_le_bytes(full[0..8].try_into().unwrap()),
        ts1: i64::from_le_bytes(full[8..16].try_into().unwrap()),
    })
}

pub fn encode_timesync(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    tc1: i64,
    ts1: i64,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 16];
    payload[0..8].copy_from_slice(&tc1.to_le_bytes());
    payload[8..16].copy_from_slice(&ts1.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_TIMESYNC,
        CRC_EXTRA_TIMESYNC,
        &payload,
        out,
    )
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogRequestList {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub start: u16,
    pub end: u16,
    pub target_system: u8,
    pub target_component: u8,
}

pub fn decode_log_request_list(frame: &[u8]) -> Option<LogRequestList> {
    let (sys, comp, msg_id, payload) = unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_LOG_REQUEST_LIST)?;
    if msg_id != MSG_ID_LOG_REQUEST_LIST {
        return None;
    }
    let mut full = [0u8; 6];
    let n = payload.len().min(6);
    full[..n].copy_from_slice(&payload[..n]);
    Some(LogRequestList {
        src_sys_id: sys,
        src_comp_id: comp,
        start: u16::from_le_bytes([full[0], full[1]]),
        end: u16::from_le_bytes([full[2], full[3]]),
        target_system: full[4],
        target_component: full[5],
    })
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogEntryMsg {
    pub time_utc: u32,
    pub size: u32,
    pub id: u16,
    pub num_logs: u16,
    pub last_log_num: u16,
}

pub fn encode_log_entry(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    e: &LogEntryMsg,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 14];
    payload[0..4].copy_from_slice(&e.time_utc.to_le_bytes());
    payload[4..8].copy_from_slice(&e.size.to_le_bytes());
    payload[8..10].copy_from_slice(&e.id.to_le_bytes());
    payload[10..12].copy_from_slice(&e.num_logs.to_le_bytes());
    payload[12..14].copy_from_slice(&e.last_log_num.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_LOG_ENTRY,
        CRC_EXTRA_LOG_ENTRY,
        &payload,
        out,
    )
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogRequestData {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub ofs: u32,
    pub count: u32,
    pub id: u16,
    pub target_system: u8,
    pub target_component: u8,
}

pub fn decode_log_request_data(frame: &[u8]) -> Option<LogRequestData> {
    let (sys, comp, msg_id, payload) = unpack_mavlink_v1_or_v2(frame, CRC_EXTRA_LOG_REQUEST_DATA)?;
    if msg_id != MSG_ID_LOG_REQUEST_DATA {
        return None;
    }
    let mut full = [0u8; 12];
    let n = payload.len().min(12);
    full[..n].copy_from_slice(&payload[..n]);
    Some(LogRequestData {
        src_sys_id: sys,
        src_comp_id: comp,
        ofs: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        count: u32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        id: u16::from_le_bytes([full[8], full[9]]),
        target_system: full[10],
        target_component: full[11],
    })
}

pub fn encode_log_data(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    id: u16,
    ofs: u32,
    chunk: &[u8],
    out: &mut [u8],
) -> Option<usize> {
    let n = chunk.len().min(90);
    let mut payload = [0u8; 97];
    payload[0..4].copy_from_slice(&ofs.to_le_bytes());
    payload[4..6].copy_from_slice(&id.to_le_bytes());
    payload[6] = n as u8;
    payload[7..7 + n].copy_from_slice(&chunk[..n]);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_LOG_DATA,
        CRC_EXTRA_LOG_DATA,
        &payload,
        out,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mavlink_crc_accumulate;

    fn compute_crc_extra(name: &str, fields: &[(&str, &str, u8)]) -> u8 {
        let mut crc = 0xFFFFu16;
        for &b in name.as_bytes() {
            crc = mavlink_crc_accumulate(b, crc);
        }
        crc = mavlink_crc_accumulate(b' ', crc);
        for &(ftype, fname, arr_len) in fields {
            for &b in ftype.as_bytes() {
                crc = mavlink_crc_accumulate(b, crc);
            }
            crc = mavlink_crc_accumulate(b' ', crc);
            for &b in fname.as_bytes() {
                crc = mavlink_crc_accumulate(b, crc);
            }
            crc = mavlink_crc_accumulate(b' ', crc);
            if arr_len > 0 {
                crc = mavlink_crc_accumulate(arr_len, crc);
            }
        }
        ((crc & 0xFF) ^ (crc >> 8)) as u8
    }

    #[test]
    fn all_17_ardupilot_crc_extra_values_match_official_mavlink_xml() {
        assert_eq!(
            CRC_EXTRA_SYSTEM_TIME,
            compute_crc_extra(
                "SYSTEM_TIME",
                &[
                    ("uint64_t", "time_unix_usec", 0),
                    ("uint32_t", "time_boot_ms", 0)
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_RAW_IMU,
            compute_crc_extra(
                "RAW_IMU",
                &[
                    ("uint64_t", "time_usec", 0),
                    ("int16_t", "xacc", 0),
                    ("int16_t", "yacc", 0),
                    ("int16_t", "zacc", 0),
                    ("int16_t", "xgyro", 0),
                    ("int16_t", "ygyro", 0),
                    ("int16_t", "zgyro", 0),
                    ("int16_t", "xmag", 0),
                    ("int16_t", "ymag", 0),
                    ("int16_t", "zmag", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_LOCAL_POSITION_NED,
            compute_crc_extra(
                "LOCAL_POSITION_NED",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("float", "x", 0),
                    ("float", "y", 0),
                    ("float", "z", 0),
                    ("float", "vx", 0),
                    ("float", "vy", 0),
                    ("float", "vz", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_NAV_CONTROLLER_OUTPUT,
            compute_crc_extra(
                "NAV_CONTROLLER_OUTPUT",
                &[
                    ("float", "nav_roll", 0),
                    ("float", "nav_pitch", 0),
                    ("float", "alt_error", 0),
                    ("float", "aspd_error", 0),
                    ("float", "xtrack_error", 0),
                    ("int16_t", "nav_bearing", 0),
                    ("int16_t", "target_bearing", 0),
                    ("uint16_t", "wp_dist", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_REQUEST_DATA_STREAM,
            compute_crc_extra(
                "REQUEST_DATA_STREAM",
                &[
                    ("uint16_t", "req_message_rate", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                    ("uint8_t", "req_stream_id", 0),
                    ("uint8_t", "start_stop", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_RC_CHANNELS_OVERRIDE,
            compute_crc_extra(
                "RC_CHANNELS_OVERRIDE",
                &[
                    ("uint16_t", "chan1_raw", 0),
                    ("uint16_t", "chan2_raw", 0),
                    ("uint16_t", "chan3_raw", 0),
                    ("uint16_t", "chan4_raw", 0),
                    ("uint16_t", "chan5_raw", 0),
                    ("uint16_t", "chan6_raw", 0),
                    ("uint16_t", "chan7_raw", 0),
                    ("uint16_t", "chan8_raw", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        for (crc, name) in [
            (CRC_EXTRA_SCALED_IMU2, "SCALED_IMU2"),
            (CRC_EXTRA_SCALED_IMU3, "SCALED_IMU3"),
        ] {
            assert_eq!(
                crc,
                compute_crc_extra(
                    name,
                    &[
                        ("uint32_t", "time_boot_ms", 0),
                        ("int16_t", "xacc", 0),
                        ("int16_t", "yacc", 0),
                        ("int16_t", "zacc", 0),
                        ("int16_t", "xgyro", 0),
                        ("int16_t", "ygyro", 0),
                        ("int16_t", "zgyro", 0),
                        ("int16_t", "xmag", 0),
                        ("int16_t", "ymag", 0),
                        ("int16_t", "zmag", 0),
                    ]
                )
            );
        }
        assert_eq!(
            CRC_EXTRA_SCALED_PRESSURE2,
            compute_crc_extra(
                "SCALED_PRESSURE2",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("float", "press_abs", 0),
                    ("float", "press_diff", 0),
                    ("int16_t", "temperature", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_BATTERY_STATUS,
            compute_crc_extra(
                "BATTERY_STATUS",
                &[
                    ("int32_t", "current_consumed", 0),
                    ("int32_t", "energy_consumed", 0),
                    ("int16_t", "temperature", 0),
                    ("uint16_t", "voltages", 10),
                    ("int16_t", "current_battery", 0),
                    ("uint8_t", "id", 0),
                    ("uint8_t", "battery_function", 0),
                    ("uint8_t", "type", 0),
                    ("int8_t", "battery_remaining", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_MEMINFO,
            compute_crc_extra(
                "MEMINFO",
                &[("uint16_t", "brkval", 0), ("uint16_t", "freemem", 0)]
            )
        );
        assert_eq!(
            CRC_EXTRA_AHRS,
            compute_crc_extra(
                "AHRS",
                &[
                    ("float", "omegaIx", 0),
                    ("float", "omegaIy", 0),
                    ("float", "omegaIz", 0),
                    ("float", "accel_weight", 0),
                    ("float", "renorm_val", 0),
                    ("float", "error_rp", 0),
                    ("float", "error_yaw", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_HWSTATUS,
            compute_crc_extra(
                "HWSTATUS",
                &[("uint16_t", "Vcc", 0), ("uint8_t", "I2Cerr", 0)]
            )
        );
        assert_eq!(
            CRC_EXTRA_AHRS2,
            compute_crc_extra(
                "AHRS2",
                &[
                    ("float", "roll", 0),
                    ("float", "pitch", 0),
                    ("float", "yaw", 0),
                    ("float", "altitude", 0),
                    ("int32_t", "lat", 0),
                    ("int32_t", "lng", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_VIBRATION,
            compute_crc_extra(
                "VIBRATION",
                &[
                    ("uint64_t", "time_usec", 0),
                    ("float", "vibration_x", 0),
                    ("float", "vibration_y", 0),
                    ("float", "vibration_z", 0),
                    ("uint32_t", "clipping_0", 0),
                    ("uint32_t", "clipping_1", 0),
                    ("uint32_t", "clipping_2", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_HOME_POSITION,
            compute_crc_extra(
                "HOME_POSITION",
                &[
                    ("int32_t", "latitude", 0),
                    ("int32_t", "longitude", 0),
                    ("int32_t", "altitude", 0),
                    ("float", "x", 0),
                    ("float", "y", 0),
                    ("float", "z", 0),
                    ("float", "q", 4),
                    ("float", "approach_x", 0),
                    ("float", "approach_y", 0),
                    ("float", "approach_z", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_PROTOCOL_VERSION,
            compute_crc_extra(
                "PROTOCOL_VERSION",
                &[
                    ("uint16_t", "version", 0),
                    ("uint16_t", "min_version", 0),
                    ("uint16_t", "max_version", 0),
                    ("uint8_t", "spec_version_hash", 8),
                    ("uint8_t", "library_version_hash", 8),
                ]
            )
        );
        // v0.8 Mission Planner 交互消息 CRC_EXTRA 全量校验
        assert_eq!(
            CRC_EXTRA_SET_GPS_GLOBAL_ORIGIN,
            compute_crc_extra(
                "SET_GPS_GLOBAL_ORIGIN",
                &[
                    ("int32_t", "latitude", 0),
                    ("int32_t", "longitude", 0),
                    ("int32_t", "altitude", 0),
                    ("uint8_t", "target_system", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_GPS_GLOBAL_ORIGIN,
            compute_crc_extra(
                "GPS_GLOBAL_ORIGIN",
                &[
                    ("int32_t", "latitude", 0),
                    ("int32_t", "longitude", 0),
                    ("int32_t", "altitude", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_ATTITUDE_TARGET,
            compute_crc_extra(
                "ATTITUDE_TARGET",
                &[
                    ("uint32_t", "time_boot_ms", 0),
                    ("float", "q", 4),
                    ("float", "body_roll_rate", 0),
                    ("float", "body_pitch_rate", 0),
                    ("float", "body_yaw_rate", 0),
                    ("float", "thrust", 0),
                    ("uint8_t", "type_mask", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_TIMESYNC,
            compute_crc_extra("TIMESYNC", &[("int64_t", "tc1", 0), ("int64_t", "ts1", 0)])
        );
        assert_eq!(
            CRC_EXTRA_LOG_REQUEST_LIST,
            compute_crc_extra(
                "LOG_REQUEST_LIST",
                &[
                    ("uint16_t", "start", 0),
                    ("uint16_t", "end", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_LOG_ENTRY,
            compute_crc_extra(
                "LOG_ENTRY",
                &[
                    ("uint32_t", "time_utc", 0),
                    ("uint32_t", "size", 0),
                    ("uint16_t", "id", 0),
                    ("uint16_t", "num_logs", 0),
                    ("uint16_t", "last_log_num", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_LOG_REQUEST_DATA,
            compute_crc_extra(
                "LOG_REQUEST_DATA",
                &[
                    ("uint32_t", "ofs", 0),
                    ("uint32_t", "count", 0),
                    ("uint16_t", "id", 0),
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_LOG_DATA,
            compute_crc_extra(
                "LOG_DATA",
                &[
                    ("uint32_t", "ofs", 0),
                    ("uint16_t", "id", 0),
                    ("uint8_t", "count", 0),
                    ("uint8_t", "data", 90),
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_LOG_ERASE,
            compute_crc_extra(
                "LOG_ERASE",
                &[
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0)
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_LOG_REQUEST_END,
            compute_crc_extra(
                "LOG_REQUEST_END",
                &[
                    ("uint8_t", "target_system", 0),
                    ("uint8_t", "target_component", 0)
                ]
            )
        );
        assert_eq!(
            CRC_EXTRA_SENSOR_OFFSETS,
            compute_crc_extra(
                "SENSOR_OFFSETS",
                &[
                    ("float", "mag_declination", 0),
                    ("int32_t", "raw_press", 0),
                    ("int32_t", "raw_temp", 0),
                    ("float", "gyro_cal_x", 0),
                    ("float", "gyro_cal_y", 0),
                    ("float", "gyro_cal_z", 0),
                    ("float", "accel_cal_x", 0),
                    ("float", "accel_cal_y", 0),
                    ("float", "accel_cal_z", 0),
                    ("int16_t", "mag_ofs_x", 0),
                    ("int16_t", "mag_ofs_y", 0),
                    ("int16_t", "mag_ofs_z", 0),
                ]
            )
        );
    }

    #[test]
    fn encodes_all_extended_ardupilot_messages_and_decodes_v1_and_v2_inbound() {
        let mut buf = [0u8; 128];
        let n = encode_system_time(1, 1, 1, 0, 1234, &mut buf).unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_SYSTEM_TIME).is_some());

        let n = encode_raw_imu(
            1,
            1,
            2,
            &RawImu {
                time_usec: 1000,
                acc_mg: [1, -2, -1000],
                gyro_mrad_s: [0, 0, 0],
                mag_mgauss: [100, -500, 200],
                id: 0,
                temperature_cdegc: 3500,
            },
            &mut buf,
        )
        .unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_RAW_IMU).is_some());

        let n = encode_vibration(
            1,
            1,
            3,
            &VibrationReport {
                time_usec: 2000,
                vibration_mps2: [0.1, 0.2, 0.3],
                clipping: [0, 0, 0],
            },
            &mut buf,
        )
        .unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_VIBRATION).is_some());

        let n = encode_battery_status(1, 1, 4, &MavBatteryStatus::default(), &mut buf).unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_BATTERY_STATUS).is_some());

        let n = encode_meminfo(1, 1, 5, 0, 65535, 410_000, &mut buf).unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_MEMINFO).is_some());

        let n = encode_hwstatus(1, 1, 6, 4580, 0, &mut buf).unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_HWSTATUS).is_some());

        let n = encode_protocol_version(1, 1, 7, &mut buf).unwrap();
        assert!(unpack_mavlink_v1_or_v2(&buf[..n], CRC_EXTRA_PROTOCOL_VERSION).is_some());

        // 构造一帧 MAVLink v1 (0xFE) REQUEST_DATA_STREAM 并验证解包
        let mut v1 = [0u8; 8 + 6];
        v1[0] = MAVLINK_V1_STX;
        v1[1] = 6;
        v1[2] = 7;
        v1[3] = 255;
        v1[4] = 190;
        v1[5] = MSG_ID_REQUEST_DATA_STREAM as u8;
        v1[6..8].copy_from_slice(&10u16.to_le_bytes());
        v1[8] = 1;
        v1[9] = 1;
        v1[10] = 0; // ALL
        v1[11] = 1; // start
        let crc = mavlink_crc_bytes(&v1[1..12], CRC_EXTRA_REQUEST_DATA_STREAM);
        v1[12..14].copy_from_slice(&crc.to_le_bytes());
        let rds = decode_request_data_stream(&v1).expect("v1 REQUEST_DATA_STREAM");
        assert_eq!(rds.req_message_rate, 10);
        assert_eq!(rds.start_stop, 1);
    }
}
