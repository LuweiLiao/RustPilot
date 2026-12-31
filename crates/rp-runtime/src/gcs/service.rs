//! Routing of obstacle, landing target and ADS-B service messages.

use super::GcsHost;
use rp_ap_compat::mavlink_services::ServiceInbound;
use rp_flight_core::{LandingTargetObservation, TrafficTarget};

pub fn handle_service_frame<H: GcsHost>(h: &mut H, service: ServiceInbound) {
    match service {
        ServiceInbound::DistanceSensor(m) if m.current_distance_cm > 0 => h
            .request_obstacle_sector(
                m.orientation as usize % rp_flight_core::AVOIDANCE_SECTORS,
                m.current_distance_cm as f32 * 0.01,
            ),
        ServiceInbound::ObstacleDistance(m) => {
            for (i, d) in m.distances_cm.iter().enumerate() {
                if *d != 0 && *d != u16::MAX {
                    let mut a = libm::fmodf(
                        m.angle_offset_rad + i as f32 * m.increment_f_rad,
                        core::f32::consts::TAU,
                    );
                    if a < 0.0 {
                        a += core::f32::consts::TAU;
                    }
                    h.request_obstacle_sector(
                        (a / core::f32::consts::TAU * rp_flight_core::AVOIDANCE_SECTORS as f32)
                            as usize
                            % rp_flight_core::AVOIDANCE_SECTORS,
                        *d as f32 * 0.01,
                    );
                }
            }
        }
        ServiceInbound::LandingTarget(m) => {
            let d = m.distance_m.max(0.0);
            h.request_landing_target(LandingTargetObservation {
                timestamp_us: m.time_usec,
                x_body_m: if m.position_valid != 0 {
                    m.x
                } else {
                    libm::tanf(m.angle_x_rad) * d
                },
                y_body_m: if m.position_valid != 0 {
                    m.y
                } else {
                    libm::tanf(m.angle_y_rad) * d
                },
                distance_m: d,
                size_rad: m.size_x_rad.max(m.size_y_rad),
                valid: m.position_valid != 0 || d > 0.0,
            });
        }
        ServiceInbound::AdsbVehicle(m) => h.request_adsb_target(TrafficTarget {
            icao: m.icao,
            lat_e7: m.latitude_e7,
            lon_e7: m.longitude_e7,
            altitude_m: m.altitude_m,
            heading_rad: m.heading_rad,
            horizontal_speed_mps: m.horizontal_speed_mps,
            vertical_speed_mps: m.vertical_speed_mps,
            age_s: 0.0,
            valid: true,
        }),
        ServiceInbound::TerrainData(_) | ServiceInbound::DistanceSensor(_) => {}
    }
}
