//! 遥测类消息（版本/位置/GPS/RC/EKF/供电/磁罗盘校准）的编码器。

use super::{
    AutopilotVersion, EkfStatusReport, GlobalPositionInt, GpsRawInt, MagCalProgress, MagCalReport,
    PowerStatus, RcChannels, VfrHud, CRC_EXTRA_AUTOPILOT_VERSION, CRC_EXTRA_EKF_STATUS_REPORT,
    CRC_EXTRA_GLOBAL_POSITION_INT, CRC_EXTRA_GPS_RAW_INT, CRC_EXTRA_MAG_CAL_PROGRESS,
    CRC_EXTRA_MAG_CAL_REPORT, CRC_EXTRA_POWER_STATUS, CRC_EXTRA_RC_CHANNELS, CRC_EXTRA_VFR_HUD,
    MSG_ID_AUTOPILOT_VERSION, MSG_ID_EKF_STATUS_REPORT, MSG_ID_GLOBAL_POSITION_INT,
    MSG_ID_GPS_RAW_INT, MSG_ID_MAG_CAL_PROGRESS, MSG_ID_MAG_CAL_REPORT, MSG_ID_POWER_STATUS,
    MSG_ID_RC_CHANNELS, MSG_ID_VFR_HUD,
};
use crate::encode_mavlink_v2;

/// 编码 `AUTOPILOT_VERSION`（msg_id = 148, CRC_EXTRA = 178，基础 60 字节 + 扩展 `uid2` 18 字节 = 78 字节）
pub fn encode_autopilot_version(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    ver: &AutopilotVersion,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 78];
    payload[0..8].copy_from_slice(&ver.capabilities.to_le_bytes());
    payload[8..16].copy_from_slice(&ver.uid.to_le_bytes());
    payload[16..20].copy_from_slice(&ver.flight_sw_version.to_le_bytes());
    payload[20..24].copy_from_slice(&ver.middleware_sw_version.to_le_bytes());
    payload[24..28].copy_from_slice(&ver.os_sw_version.to_le_bytes());
    payload[28..32].copy_from_slice(&ver.board_version.to_le_bytes());
    payload[32..34].copy_from_slice(&ver.vendor_id.to_le_bytes());
    payload[34..36].copy_from_slice(&ver.product_id.to_le_bytes());
    payload[36..44].copy_from_slice(&ver.flight_custom_version);
    payload[44..52].copy_from_slice(&ver.middleware_custom_version);
    payload[52..60].copy_from_slice(&ver.os_custom_version);
    payload[60..78].copy_from_slice(&ver.uid2);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_AUTOPILOT_VERSION,
        CRC_EXTRA_AUTOPILOT_VERSION,
        &payload,
        out,
    )
}

/// 编码 `GLOBAL_POSITION_INT`（msg_id = 33, CRC_EXTRA = 104，28 字节）
pub fn encode_global_position_int(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    pos: &GlobalPositionInt,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 28];
    payload[0..4].copy_from_slice(&pos.time_boot_ms.to_le_bytes());
    payload[4..8].copy_from_slice(&pos.lat.to_le_bytes());
    payload[8..12].copy_from_slice(&pos.lon.to_le_bytes());
    payload[12..16].copy_from_slice(&pos.alt.to_le_bytes());
    payload[16..20].copy_from_slice(&pos.relative_alt.to_le_bytes());
    payload[20..22].copy_from_slice(&pos.vx.to_le_bytes());
    payload[22..24].copy_from_slice(&pos.vy.to_le_bytes());
    payload[24..26].copy_from_slice(&pos.vz.to_le_bytes());
    payload[26..28].copy_from_slice(&pos.hdg.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_GLOBAL_POSITION_INT,
        CRC_EXTRA_GLOBAL_POSITION_INT,
        &payload,
        out,
    )
}

/// 编码 `VFR_HUD`（msg_id = 74, CRC_EXTRA = 20，20 字节）
pub fn encode_vfr_hud(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    hud: &VfrHud,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 20];
    payload[0..4].copy_from_slice(&hud.airspeed.to_le_bytes());
    payload[4..8].copy_from_slice(&hud.groundspeed.to_le_bytes());
    payload[8..12].copy_from_slice(&hud.alt.to_le_bytes());
    payload[12..16].copy_from_slice(&hud.climb.to_le_bytes());
    payload[16..18].copy_from_slice(&hud.heading.to_le_bytes());
    payload[18..20].copy_from_slice(&hud.throttle.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_VFR_HUD,
        CRC_EXTRA_VFR_HUD,
        &payload,
        out,
    )
}

/// 编码 `GPS_RAW_INT`（msg_id = 24, CRC_EXTRA = 24，30 字节基础载荷）
pub fn encode_gps_raw_int(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    gps: &GpsRawInt,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 30];
    payload[0..8].copy_from_slice(&gps.time_usec.to_le_bytes());
    payload[8..12].copy_from_slice(&gps.lat.to_le_bytes());
    payload[12..16].copy_from_slice(&gps.lon.to_le_bytes());
    payload[16..20].copy_from_slice(&gps.alt.to_le_bytes());
    payload[20..22].copy_from_slice(&gps.eph.to_le_bytes());
    payload[22..24].copy_from_slice(&gps.epv.to_le_bytes());
    payload[24..26].copy_from_slice(&gps.vel.to_le_bytes());
    payload[26..28].copy_from_slice(&gps.cog.to_le_bytes());
    payload[28] = gps.fix_type;
    payload[29] = gps.satellites_visible;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_GPS_RAW_INT,
        CRC_EXTRA_GPS_RAW_INT,
        &payload,
        out,
    )
}

/// 编码 `RC_CHANNELS`（msg_id = 65, CRC_EXTRA = 118，42 字节）
pub fn encode_rc_channels(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    rc: &RcChannels,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 42];
    payload[0..4].copy_from_slice(&rc.time_boot_ms.to_le_bytes());
    for (i, &ch) in rc.chan_raw.iter().enumerate() {
        let off = 4 + i * 2;
        payload[off..off + 2].copy_from_slice(&ch.to_le_bytes());
    }
    payload[40] = rc.chancount;
    payload[41] = rc.rssi;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_RC_CHANNELS,
        CRC_EXTRA_RC_CHANNELS,
        &payload,
        out,
    )
}

/// 编码 `EKF_STATUS_REPORT`（msg_id = 193, CRC_EXTRA = 71，22 字节）
pub fn encode_ekf_status_report(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    ekf: &EkfStatusReport,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 22];
    payload[0..4].copy_from_slice(&ekf.velocity_variance.to_le_bytes());
    payload[4..8].copy_from_slice(&ekf.pos_horiz_variance.to_le_bytes());
    payload[8..12].copy_from_slice(&ekf.pos_vert_variance.to_le_bytes());
    payload[12..16].copy_from_slice(&ekf.compass_variance.to_le_bytes());
    payload[16..20].copy_from_slice(&ekf.terrain_alt_variance.to_le_bytes());
    payload[20..22].copy_from_slice(&ekf.flags.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_EKF_STATUS_REPORT,
        CRC_EXTRA_EKF_STATUS_REPORT,
        &payload,
        out,
    )
}

/// 编码 `POWER_STATUS`（msg_id = 125, CRC_EXTRA = 203，6 字节）
pub fn encode_power_status(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    status: &PowerStatus,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 6];
    payload[0..2].copy_from_slice(&status.vcc_mv.to_le_bytes());
    payload[2..4].copy_from_slice(&status.vservo_mv.to_le_bytes());
    payload[4..6].copy_from_slice(&status.flags.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_POWER_STATUS,
        CRC_EXTRA_POWER_STATUS,
        &payload,
        out,
    )
}

/// 编码 `MAG_CAL_PROGRESS`（msg_id = 191, CRC_EXTRA = 92，27 字节）
pub fn encode_mag_cal_progress(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    progress: &MagCalProgress,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 27];
    payload[0..4].copy_from_slice(&progress.direction_x.to_le_bytes());
    payload[4..8].copy_from_slice(&progress.direction_y.to_le_bytes());
    payload[8..12].copy_from_slice(&progress.direction_z.to_le_bytes());
    payload[12] = progress.compass_id;
    payload[13] = progress.cal_mask;
    payload[14] = progress.cal_status;
    payload[15] = progress.attempt;
    payload[16] = progress.completion_pct;
    payload[17..27].copy_from_slice(&progress.completion_mask);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MAG_CAL_PROGRESS,
        CRC_EXTRA_MAG_CAL_PROGRESS,
        &payload,
        out,
    )
}

/// 编码 `MAG_CAL_REPORT`（msg_id = 192, CRC_EXTRA = 36，44 字节基础载荷）
pub fn encode_mag_cal_report(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    report: &MagCalReport,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 44];
    payload[0..4].copy_from_slice(&report.fitness.to_le_bytes());
    payload[4..8].copy_from_slice(&report.ofs_x.to_le_bytes());
    payload[8..12].copy_from_slice(&report.ofs_y.to_le_bytes());
    payload[12..16].copy_from_slice(&report.ofs_z.to_le_bytes());
    payload[16..20].copy_from_slice(&report.diag_x.to_le_bytes());
    payload[20..24].copy_from_slice(&report.diag_y.to_le_bytes());
    payload[24..28].copy_from_slice(&report.diag_z.to_le_bytes());
    payload[28..32].copy_from_slice(&report.offdiag_x.to_le_bytes());
    payload[32..36].copy_from_slice(&report.offdiag_y.to_le_bytes());
    payload[36..40].copy_from_slice(&report.offdiag_z.to_le_bytes());
    payload[40] = report.compass_id;
    payload[41] = report.cal_mask;
    payload[42] = report.cal_status;
    payload[43] = report.autosaved;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_MAG_CAL_REPORT,
        CRC_EXTRA_MAG_CAL_REPORT,
        &payload,
        out,
    )
}
