//! 遥测、模式与参数读取类单条消息的解码器。

use super::decode::validate_frame;
use super::{
    AutopilotVersion, EkfStatusReport, GlobalPositionInt, GpsRawInt, MagCalProgress, MagCalReport,
    ParamRequestRead, PowerStatus, RcChannels, SetMode, VfrHud, CRC_EXTRA_AUTOPILOT_VERSION,
    CRC_EXTRA_EKF_STATUS_REPORT, CRC_EXTRA_GLOBAL_POSITION_INT, CRC_EXTRA_GPS_RAW_INT,
    CRC_EXTRA_MAG_CAL_PROGRESS, CRC_EXTRA_MAG_CAL_REPORT, CRC_EXTRA_PARAM_REQUEST_READ,
    CRC_EXTRA_POWER_STATUS, CRC_EXTRA_RC_CHANNELS, CRC_EXTRA_SET_MODE, CRC_EXTRA_VFR_HUD,
    MSG_ID_AUTOPILOT_VERSION, MSG_ID_EKF_STATUS_REPORT, MSG_ID_GLOBAL_POSITION_INT,
    MSG_ID_GPS_RAW_INT, MSG_ID_MAG_CAL_PROGRESS, MSG_ID_MAG_CAL_REPORT, MSG_ID_PARAM_REQUEST_READ,
    MSG_ID_POWER_STATUS, MSG_ID_RC_CHANNELS, MSG_ID_SET_MODE, MSG_ID_VFR_HUD,
};

/// 解码 `AUTOPILOT_VERSION`（用于环回测试与诊断）
pub fn decode_autopilot_version(frame: &[u8]) -> Option<AutopilotVersion> {
    let (_, _, payload) =
        validate_frame(frame, MSG_ID_AUTOPILOT_VERSION, CRC_EXTRA_AUTOPILOT_VERSION)?;
    let mut full = [0u8; 78];
    let cpy = payload.len().min(78);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut flight_custom_version = [0u8; 8];
    let mut middleware_custom_version = [0u8; 8];
    let mut os_custom_version = [0u8; 8];
    let mut uid2 = [0u8; 18];
    flight_custom_version.copy_from_slice(&full[36..44]);
    middleware_custom_version.copy_from_slice(&full[44..52]);
    os_custom_version.copy_from_slice(&full[52..60]);
    uid2.copy_from_slice(&full[60..78]);
    Some(AutopilotVersion {
        capabilities: u64::from_le_bytes([
            full[0], full[1], full[2], full[3], full[4], full[5], full[6], full[7],
        ]),
        uid: u64::from_le_bytes([
            full[8], full[9], full[10], full[11], full[12], full[13], full[14], full[15],
        ]),
        flight_sw_version: u32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        middleware_sw_version: u32::from_le_bytes([full[20], full[21], full[22], full[23]]),
        os_sw_version: u32::from_le_bytes([full[24], full[25], full[26], full[27]]),
        board_version: u32::from_le_bytes([full[28], full[29], full[30], full[31]]),
        vendor_id: u16::from_le_bytes([full[32], full[33]]),
        product_id: u16::from_le_bytes([full[34], full[35]]),
        flight_custom_version,
        middleware_custom_version,
        os_custom_version,
        uid2,
    })
}

/// 解码 `GLOBAL_POSITION_INT`
pub fn decode_global_position_int(frame: &[u8]) -> Option<GlobalPositionInt> {
    let (_, _, payload) = validate_frame(
        frame,
        MSG_ID_GLOBAL_POSITION_INT,
        CRC_EXTRA_GLOBAL_POSITION_INT,
    )?;
    let mut full = [0u8; 28];
    let cpy = payload.len().min(28);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(GlobalPositionInt {
        time_boot_ms: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        lat: i32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        lon: i32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        alt: i32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        relative_alt: i32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        vx: i16::from_le_bytes([full[20], full[21]]),
        vy: i16::from_le_bytes([full[22], full[23]]),
        vz: i16::from_le_bytes([full[24], full[25]]),
        hdg: u16::from_le_bytes([full[26], full[27]]),
    })
}

/// 解码 `VFR_HUD`
pub fn decode_vfr_hud(frame: &[u8]) -> Option<VfrHud> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_VFR_HUD, CRC_EXTRA_VFR_HUD)?;
    let mut full = [0u8; 20];
    let cpy = payload.len().min(20);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(VfrHud {
        airspeed: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        groundspeed: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        alt: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        climb: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        heading: i16::from_le_bytes([full[16], full[17]]),
        throttle: u16::from_le_bytes([full[18], full[19]]),
    })
}

/// 解码 `GPS_RAW_INT`
pub fn decode_gps_raw_int(frame: &[u8]) -> Option<GpsRawInt> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_GPS_RAW_INT, CRC_EXTRA_GPS_RAW_INT)?;
    let mut full = [0u8; 30];
    let cpy = payload.len().min(30);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(GpsRawInt {
        time_usec: u64::from_le_bytes([
            full[0], full[1], full[2], full[3], full[4], full[5], full[6], full[7],
        ]),
        lat: i32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        lon: i32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        alt: i32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        eph: u16::from_le_bytes([full[20], full[21]]),
        epv: u16::from_le_bytes([full[22], full[23]]),
        vel: u16::from_le_bytes([full[24], full[25]]),
        cog: u16::from_le_bytes([full[26], full[27]]),
        fix_type: full[28],
        satellites_visible: full[29],
    })
}

/// 解码 `RC_CHANNELS`
pub fn decode_rc_channels(frame: &[u8]) -> Option<RcChannels> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_RC_CHANNELS, CRC_EXTRA_RC_CHANNELS)?;
    let mut full = [0u8; 42];
    let cpy = payload.len().min(42);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut chan_raw = [0u16; 18];
    for (i, slot) in chan_raw.iter_mut().enumerate() {
        let off = 4 + i * 2;
        *slot = u16::from_le_bytes([full[off], full[off + 1]]);
    }
    Some(RcChannels {
        time_boot_ms: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        chan_raw,
        chancount: full[40],
        rssi: full[41],
    })
}

/// 解码 `EKF_STATUS_REPORT`
pub fn decode_ekf_status_report(frame: &[u8]) -> Option<EkfStatusReport> {
    let (_, _, payload) =
        validate_frame(frame, MSG_ID_EKF_STATUS_REPORT, CRC_EXTRA_EKF_STATUS_REPORT)?;
    let mut full = [0u8; 22];
    let cpy = payload.len().min(22);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(EkfStatusReport {
        velocity_variance: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        pos_horiz_variance: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        pos_vert_variance: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        compass_variance: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        terrain_alt_variance: f32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        flags: u16::from_le_bytes([full[20], full[21]]),
    })
}

pub(super) fn decode_set_mode_payload(src_sys_id: u8, src_comp_id: u8, payload: &[u8]) -> SetMode {
    let mut full = [0u8; 6];
    let cpy = payload.len().min(6);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    SetMode {
        src_sys_id,
        src_comp_id,
        custom_mode: u32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        target_system: full[4],
        base_mode: full[5],
    }
}

/// 解码 `SET_MODE`（msg_id = 11, CRC_EXTRA = 89）
pub fn decode_set_mode(frame: &[u8]) -> Option<SetMode> {
    let (src_sys, src_comp, payload) = validate_frame(frame, MSG_ID_SET_MODE, CRC_EXTRA_SET_MODE)?;
    Some(decode_set_mode_payload(src_sys, src_comp, payload))
}

pub(super) fn decode_param_request_read_payload(
    src_sys_id: u8,
    src_comp_id: u8,
    payload: &[u8],
) -> ParamRequestRead {
    let mut full = [0u8; 20];
    let cpy = payload.len().min(20);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut param_id = [0u8; 16];
    param_id.copy_from_slice(&full[4..20]);
    let param_id_len = param_id.iter().position(|&b| b == 0).unwrap_or(16);
    ParamRequestRead {
        src_sys_id,
        src_comp_id,
        param_index: i16::from_le_bytes([full[0], full[1]]),
        target_system: full[2],
        target_component: full[3],
        param_id,
        param_id_len,
    }
}

/// 解码 `PARAM_REQUEST_READ`（msg_id = 20, CRC_EXTRA = 214）
pub fn decode_param_request_read(frame: &[u8]) -> Option<ParamRequestRead> {
    let (src_sys, src_comp, payload) = validate_frame(
        frame,
        MSG_ID_PARAM_REQUEST_READ,
        CRC_EXTRA_PARAM_REQUEST_READ,
    )?;
    Some(decode_param_request_read_payload(
        src_sys, src_comp, payload,
    ))
}

/// 解码 `POWER_STATUS`（msg_id = 125, CRC_EXTRA = 203）
pub fn decode_power_status(frame: &[u8]) -> Option<PowerStatus> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_POWER_STATUS, CRC_EXTRA_POWER_STATUS)?;
    let mut full = [0u8; 6];
    let cpy = payload.len().min(6);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(PowerStatus {
        vcc_mv: u16::from_le_bytes([full[0], full[1]]),
        vservo_mv: u16::from_le_bytes([full[2], full[3]]),
        flags: u16::from_le_bytes([full[4], full[5]]),
    })
}

/// 解码 `MAG_CAL_PROGRESS`（msg_id = 191, CRC_EXTRA = 92）
pub fn decode_mag_cal_progress(frame: &[u8]) -> Option<MagCalProgress> {
    let (_, _, payload) =
        validate_frame(frame, MSG_ID_MAG_CAL_PROGRESS, CRC_EXTRA_MAG_CAL_PROGRESS)?;
    let mut full = [0u8; 27];
    let cpy = payload.len().min(27);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    let mut completion_mask = [0u8; 10];
    completion_mask.copy_from_slice(&full[17..27]);
    Some(MagCalProgress {
        direction_x: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        direction_y: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        direction_z: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        compass_id: full[12],
        cal_mask: full[13],
        cal_status: full[14],
        attempt: full[15],
        completion_pct: full[16],
        completion_mask,
    })
}

/// 解码 `MAG_CAL_REPORT`（msg_id = 192, CRC_EXTRA = 36）
pub fn decode_mag_cal_report(frame: &[u8]) -> Option<MagCalReport> {
    let (_, _, payload) = validate_frame(frame, MSG_ID_MAG_CAL_REPORT, CRC_EXTRA_MAG_CAL_REPORT)?;
    let mut full = [0u8; 44];
    let cpy = payload.len().min(44);
    full[..cpy].copy_from_slice(&payload[..cpy]);
    Some(MagCalReport {
        fitness: f32::from_le_bytes([full[0], full[1], full[2], full[3]]),
        ofs_x: f32::from_le_bytes([full[4], full[5], full[6], full[7]]),
        ofs_y: f32::from_le_bytes([full[8], full[9], full[10], full[11]]),
        ofs_z: f32::from_le_bytes([full[12], full[13], full[14], full[15]]),
        diag_x: f32::from_le_bytes([full[16], full[17], full[18], full[19]]),
        diag_y: f32::from_le_bytes([full[20], full[21], full[22], full[23]]),
        diag_z: f32::from_le_bytes([full[24], full[25], full[26], full[27]]),
        offdiag_x: f32::from_le_bytes([full[28], full[29], full[30], full[31]]),
        offdiag_y: f32::from_le_bytes([full[32], full[33], full[34], full[35]]),
        offdiag_z: f32::from_le_bytes([full[36], full[37], full[38], full[39]]),
        compass_id: full[40],
        cal_mask: full[41],
        cal_status: full[42],
        autosaved: full[43],
    })
}
