//! 位置、导航与姿态目标类消息的编码器。

use super::{
    AttitudeTargetMsg, LocalPositionNed, MavHomePosition, NavControllerOutput,
    CRC_EXTRA_ATTITUDE_TARGET, CRC_EXTRA_GPS_GLOBAL_ORIGIN, CRC_EXTRA_HOME_POSITION,
    CRC_EXTRA_LOCAL_POSITION_NED, CRC_EXTRA_NAV_CONTROLLER_OUTPUT, MSG_ID_ATTITUDE_TARGET,
    MSG_ID_GPS_GLOBAL_ORIGIN, MSG_ID_HOME_POSITION, MSG_ID_LOCAL_POSITION_NED,
    MSG_ID_NAV_CONTROLLER_OUTPUT,
};
use crate::encode_mavlink_v2;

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
