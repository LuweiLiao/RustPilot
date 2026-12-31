//! 机载服务消息：测距、避障、精准降落、地形与 ADS-B。

use rp_ap_compat::ServiceInbound;
use rp_flight_core::{LandingTargetObservation, TrafficTarget};

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn handle_service_inbound(&mut self, service: ServiceInbound) {
        match service {
            ServiceInbound::DistanceSensor(msg) => {
                let sector = (msg.orientation as usize) % rp_flight_core::AVOIDANCE_SECTORS;
                if msg.current_distance_cm > 0 {
                    let _ = self
                        .mode_mgr
                        .update_obstacle_sector(sector, msg.current_distance_cm as f32 * 0.01);
                }
            }
            ServiceInbound::ObstacleDistance(msg) => {
                for (index, distance) in msg.distances_cm.iter().enumerate() {
                    if *distance == 0 || *distance == u16::MAX {
                        continue;
                    }
                    let angle = msg.angle_offset_rad + index as f32 * msg.increment_f_rad;
                    let _ = self
                        .mode_mgr
                        .avoidance
                        .update_angle(angle, *distance as f32 * 0.01);
                }
            }
            ServiceInbound::LandingTarget(msg) => {
                let distance = msg.distance_m.max(0.0);
                let x = if msg.position_valid != 0 {
                    msg.x
                } else {
                    msg.angle_x_rad.tan() * distance
                };
                let y = if msg.position_valid != 0 {
                    msg.y
                } else {
                    msg.angle_y_rad.tan() * distance
                };
                let _ = msg.z;
                self.mode_mgr
                    .update_landing_target(LandingTargetObservation {
                        timestamp_us: msg.time_usec,
                        x_body_m: x,
                        y_body_m: y,
                        distance_m: distance,
                        size_rad: msg.size_x_rad.max(msg.size_y_rad),
                        valid: msg.position_valid != 0 || distance > 0.0,
                    });
            }
            ServiceInbound::TerrainData(msg) => {
                let spacing = msg.grid_spacing_m.max(1) as f32;
                let ned = self.home.geo_to_ned(
                    msg.latitude_e7 as f64 * 1e-7,
                    msg.longitude_e7 as f64 * 1e-7,
                    0.0,
                );
                self.mode_mgr
                    .configure_terrain([ned[0] - spacing * 2.0, ned[1] - spacing * 2.0], spacing);
                for (index, height_dm) in msg.heights_dm.iter().enumerate() {
                    let x = index % 4;
                    let y = index / 4;
                    let _ = self
                        .mode_mgr
                        .set_terrain_cell(x, y, *height_dm as f32 * 0.1);
                }
                self.mode_mgr.terrain_follower.enabled = true;
            }
            ServiceInbound::AdsbVehicle(msg) => {
                self.mode_mgr.update_adsb_target(TrafficTarget {
                    icao: msg.icao,
                    lat_e7: msg.latitude_e7,
                    lon_e7: msg.longitude_e7,
                    altitude_m: msg.altitude_m,
                    heading_rad: msg.heading_rad,
                    horizontal_speed_mps: msg.horizontal_speed_mps,
                    vertical_speed_mps: msg.vertical_speed_mps,
                    age_s: 0.0,
                    valid: true,
                });
            }
        }
    }
}
