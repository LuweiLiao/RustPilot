//! MAVLink 2 传感器服务消息，供地形、避障和精确降落服务使用。

use crate::{mavlink_crc_bytes, MAVLINK_V2_STX};

pub const MSG_ID_DISTANCE_SENSOR: u32 = 132;
pub const MSG_ID_TERRAIN_DATA: u32 = 134;
pub const MSG_ID_LANDING_TARGET: u32 = 149;
pub const MSG_ID_OBSTACLE_DISTANCE: u32 = 330;
pub const MSG_ID_ADSB_VEHICLE: u32 = 246;

pub const CRC_EXTRA_DISTANCE_SENSOR: u8 = 85;
pub const CRC_EXTRA_TERRAIN_DATA: u8 = 229;
pub const CRC_EXTRA_LANDING_TARGET: u8 = 200;
pub const CRC_EXTRA_OBSTACLE_DISTANCE: u8 = 23;
pub const CRC_EXTRA_ADSB_VEHICLE: u8 = 184;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct DistanceSensorMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub time_boot_ms: u32,
    pub min_distance_cm: u16,
    pub max_distance_cm: u16,
    pub current_distance_cm: u16,
    pub sensor_type: u8,
    pub sensor_id: u8,
    pub orientation: u8,
    pub covariance: u8,
    pub horizontal_fov_rad: f32,
    pub vertical_fov_rad: f32,
    pub signal_quality: u8,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ObstacleDistanceMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub time_usec: u64,
    pub distances_cm: [u16; 72],
    pub min_distance_cm: u16,
    pub max_distance_cm: u16,
    pub sensor_type: u8,
    pub increment_deg: u8,
    pub increment_f_rad: f32,
    pub angle_offset_rad: f32,
    pub frame: u8,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LandingTargetMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub time_usec: u64,
    pub angle_x_rad: f32,
    pub angle_y_rad: f32,
    pub distance_m: f32,
    pub size_x_rad: f32,
    pub size_y_rad: f32,
    pub target_num: u8,
    pub frame: u8,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub target_type: u8,
    pub position_valid: u8,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TerrainDataMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub grid_spacing_m: u16,
    pub heights_dm: [i16; 16],
    pub gridbit: u8,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AdsbVehicleMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub icao: u32,
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_m: f32,
    pub heading_rad: f32,
    pub horizontal_speed_mps: f32,
    pub vertical_speed_mps: f32,
    pub flags: u16,
    pub squawk: u16,
    pub altitude_type: u8,
    pub emitter_type: u8,
    pub tslc_s: u8,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ServiceInbound {
    DistanceSensor(DistanceSensorMsg),
    ObstacleDistance(ObstacleDistanceMsg),
    LandingTarget(LandingTargetMsg),
    TerrainData(TerrainDataMsg),
    AdsbVehicle(AdsbVehicleMsg),
}

fn payload<const N: usize>(frame: &[u8], msg_id: u32, crc_extra: u8) -> Option<(u8, u8, [u8; N])> {
    if frame.len() < 12 || frame[0] != MAVLINK_V2_STX {
        return None;
    }
    let len = frame[1] as usize;
    if len == 0 || len > N || frame.len() < 12 + len {
        return None;
    }
    let got_id = (frame[7] as u32) | ((frame[8] as u32) << 8) | ((frame[9] as u32) << 16);
    if got_id != msg_id {
        return None;
    }
    let crc = u16::from_le_bytes([frame[10 + len], frame[11 + len]]);
    if mavlink_crc_bytes(&frame[1..10 + len], crc_extra) != crc {
        return None;
    }
    let mut out = [0u8; N];
    out[..len].copy_from_slice(&frame[10..10 + len]);
    Some((frame[5], frame[6], out))
}

#[inline]
fn u16_at(p: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([p[o], p[o + 1]])
}

#[inline]
fn i16_at(p: &[u8], o: usize) -> i16 {
    i16::from_le_bytes([p[o], p[o + 1]])
}

#[inline]
fn i32_at(p: &[u8], o: usize) -> i32 {
    i32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]])
}

#[inline]
fn u64_at(p: &[u8], o: usize) -> u64 {
    u64::from_le_bytes([
        p[o],
        p[o + 1],
        p[o + 2],
        p[o + 3],
        p[o + 4],
        p[o + 5],
        p[o + 6],
        p[o + 7],
    ])
}

#[inline]
fn f32_at(p: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]])
}

pub fn decode_distance_sensor(frame: &[u8]) -> Option<DistanceSensorMsg> {
    let (src_sys_id, src_comp_id, p) =
        payload::<39>(frame, MSG_ID_DISTANCE_SENSOR, CRC_EXTRA_DISTANCE_SENSOR)?;
    Some(DistanceSensorMsg {
        src_sys_id,
        src_comp_id,
        time_boot_ms: u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
        min_distance_cm: u16_at(&p, 4),
        max_distance_cm: u16_at(&p, 6),
        current_distance_cm: u16_at(&p, 8),
        sensor_type: p[10],
        sensor_id: p[11],
        orientation: p[12],
        covariance: p[13],
        horizontal_fov_rad: f32_at(&p, 14),
        vertical_fov_rad: f32_at(&p, 18),
        signal_quality: p[38],
    })
}

pub fn decode_obstacle_distance(frame: &[u8]) -> Option<ObstacleDistanceMsg> {
    let (src_sys_id, src_comp_id, p) =
        payload::<167>(frame, MSG_ID_OBSTACLE_DISTANCE, CRC_EXTRA_OBSTACLE_DISTANCE)?;
    let mut distances_cm = [0u16; 72];
    for (i, distance) in distances_cm.iter_mut().enumerate() {
        *distance = u16_at(&p, 8 + i * 2);
    }
    Some(ObstacleDistanceMsg {
        src_sys_id,
        src_comp_id,
        time_usec: u64_at(&p, 0),
        distances_cm,
        min_distance_cm: u16_at(&p, 152),
        max_distance_cm: u16_at(&p, 154),
        sensor_type: p[156],
        increment_deg: p[157],
        increment_f_rad: f32_at(&p, 158),
        angle_offset_rad: f32_at(&p, 162),
        frame: p[166],
    })
}

pub fn decode_landing_target(frame: &[u8]) -> Option<LandingTargetMsg> {
    let (src_sys_id, src_comp_id, p) =
        payload::<60>(frame, MSG_ID_LANDING_TARGET, CRC_EXTRA_LANDING_TARGET)?;
    Some(LandingTargetMsg {
        src_sys_id,
        src_comp_id,
        time_usec: u64_at(&p, 0),
        angle_x_rad: f32_at(&p, 8),
        angle_y_rad: f32_at(&p, 12),
        distance_m: f32_at(&p, 16),
        size_x_rad: f32_at(&p, 20),
        size_y_rad: f32_at(&p, 24),
        target_num: p[28],
        frame: p[29],
        x: f32_at(&p, 30),
        y: f32_at(&p, 34),
        z: f32_at(&p, 38),
        target_type: p[58],
        position_valid: p[59],
    })
}

pub fn decode_terrain_data(frame: &[u8]) -> Option<TerrainDataMsg> {
    let (src_sys_id, src_comp_id, p) =
        payload::<43>(frame, MSG_ID_TERRAIN_DATA, CRC_EXTRA_TERRAIN_DATA)?;
    let mut heights_dm = [0i16; 16];
    for (i, height) in heights_dm.iter_mut().enumerate() {
        *height = i16_at(&p, 10 + i * 2);
    }
    Some(TerrainDataMsg {
        src_sys_id,
        src_comp_id,
        latitude_e7: i32_at(&p, 0),
        longitude_e7: i32_at(&p, 4),
        grid_spacing_m: u16_at(&p, 8),
        heights_dm,
        gridbit: p[42],
    })
}

pub fn decode_adsb_vehicle(frame: &[u8]) -> Option<AdsbVehicleMsg> {
    let (src_sys_id, src_comp_id, p) =
        payload::<39>(frame, MSG_ID_ADSB_VEHICLE, CRC_EXTRA_ADSB_VEHICLE)?;
    Some(AdsbVehicleMsg {
        src_sys_id,
        src_comp_id,
        icao: u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
        latitude_e7: i32_at(&p, 4),
        longitude_e7: i32_at(&p, 8),
        altitude_m: i32_at(&p, 12) as f32 * 0.01,
        heading_rad: u16_at(&p, 16) as f32 * core::f32::consts::PI / 18000.0,
        horizontal_speed_mps: u16_at(&p, 18) as f32 * 0.01,
        vertical_speed_mps: i16_at(&p, 20) as f32 * 0.01,
        flags: u16_at(&p, 22),
        squawk: u16_at(&p, 24),
        altitude_type: p[26],
        emitter_type: p[37],
        tslc_s: p[38],
    })
}

pub fn decode_service_inbound(frame: &[u8]) -> Option<ServiceInbound> {
    if let Some(msg) = decode_distance_sensor(frame) {
        return Some(ServiceInbound::DistanceSensor(msg));
    }
    if let Some(msg) = decode_obstacle_distance(frame) {
        return Some(ServiceInbound::ObstacleDistance(msg));
    }
    if let Some(msg) = decode_landing_target(frame) {
        return Some(ServiceInbound::LandingTarget(msg));
    }
    if let Some(msg) = decode_terrain_data(frame) {
        return Some(ServiceInbound::TerrainData(msg));
    }
    decode_adsb_vehicle(frame).map(ServiceInbound::AdsbVehicle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::encode_mavlink_v2;

    #[test]
    fn distance_sensor_wire_layout_decodes_exactly() {
        let mut payload = [0u8; 39];
        payload[0..4].copy_from_slice(&123u32.to_le_bytes());
        payload[4..6].copy_from_slice(&10u16.to_le_bytes());
        payload[6..8].copy_from_slice(&1000u16.to_le_bytes());
        payload[8..10].copy_from_slice(&250u16.to_le_bytes());
        payload[10] = 0;
        payload[11] = 2;
        payload[12] = 0;
        payload[14..18].copy_from_slice(&0.2f32.to_le_bytes());
        payload[18..22].copy_from_slice(&0.3f32.to_le_bytes());
        payload[38] = 200;
        let mut frame = [0u8; 80];
        let n = encode_mavlink_v2(
            1,
            1,
            1,
            MSG_ID_DISTANCE_SENSOR,
            CRC_EXTRA_DISTANCE_SENSOR,
            &payload,
            &mut frame,
        )
        .unwrap();
        let msg = decode_distance_sensor(&frame[..n]).unwrap();
        assert_eq!(msg.current_distance_cm, 250);
        assert_eq!(msg.signal_quality, 200);
    }
}
