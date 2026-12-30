//! ADS-B 交通目标跟踪和近距威胁评估。

use libm::sqrtf;
use rp_math::clamp_f32;

pub const ADSB_TRACKS: usize = 16;

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct TrafficTarget {
    pub icao: u32,
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub altitude_m: f32,
    pub heading_rad: f32,
    pub horizontal_speed_mps: f32,
    pub vertical_speed_mps: f32,
    pub age_s: f32,
    pub valid: bool,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AdsbThreat {
    pub icao: u32,
    pub distance_m: f32,
    pub relative_altitude_m: f32,
    pub closing_speed_mps: f32,
    pub threat_level: u8,
    pub valid: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AdsbTracker {
    targets: [TrafficTarget; ADSB_TRACKS],
    pub max_age_s: f32,
    pub warn_distance_m: f32,
    pub critical_distance_m: f32,
    pub warn_altitude_m: f32,
}

impl Default for AdsbTracker {
    fn default() -> Self {
        Self {
            targets: [TrafficTarget::default(); ADSB_TRACKS],
            max_age_s: 10.0,
            warn_distance_m: 500.0,
            critical_distance_m: 100.0,
            warn_altitude_m: 80.0,
        }
    }
}

impl AdsbTracker {
    pub fn update(&mut self, target: TrafficTarget) {
        if let Some(existing) = self
            .targets
            .iter_mut()
            .find(|t| t.valid && t.icao == target.icao)
        {
            *existing = target;
            return;
        }
        if let Some(slot) = self.targets.iter_mut().find(|t| !t.valid) {
            *slot = target;
            return;
        }
        if let Some((index, _)) = self
            .targets
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.age_s.total_cmp(&b.age_s))
        {
            self.targets[index] = target;
        }
    }

    pub fn advance_time(&mut self, dt_s: f32) {
        let dt = clamp_f32(dt_s, 0.0, 2.0);
        for target in &mut self.targets {
            if target.valid {
                target.age_s += dt;
                if target.age_s > self.max_age_s {
                    target.valid = false;
                }
            }
        }
    }

    pub fn nearest_threat(
        &self,
        own_lat_e7: i32,
        own_lon_e7: i32,
        own_altitude_m: f32,
    ) -> AdsbThreat {
        let mut best = AdsbThreat::default();
        for target in &self.targets {
            if !target.valid {
                continue;
            }
            let north = (target.lat_e7 - own_lat_e7) as f32 * 0.0111;
            let east = (target.lon_e7 - own_lon_e7) as f32 * 0.0091;
            let distance = sqrtf(north * north + east * east);
            let relative_altitude = target.altitude_m - own_altitude_m;
            let level = if distance < self.critical_distance_m
                && relative_altitude.abs() < self.warn_altitude_m
            {
                2
            } else if distance < self.warn_distance_m
                && relative_altitude.abs() < self.warn_altitude_m
            {
                1
            } else {
                0
            };
            if level > best.threat_level
                || (level == best.threat_level && distance < best.distance_m)
            {
                best = AdsbThreat {
                    icao: target.icao,
                    distance_m: distance,
                    relative_altitude_m: relative_altitude,
                    closing_speed_mps: target.horizontal_speed_mps,
                    threat_level: level,
                    valid: true,
                };
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adsb_tracker_promotes_close_same_altitude_traffic() {
        let mut tracker = AdsbTracker::default();
        tracker.update(TrafficTarget {
            icao: 0x123456,
            lat_e7: 100,
            lon_e7: 100,
            altitude_m: 50.0,
            horizontal_speed_mps: 12.0,
            valid: true,
            ..TrafficTarget::default()
        });
        let threat = tracker.nearest_threat(0, 0, 50.0);
        assert!(threat.valid);
        assert_eq!(threat.threat_level, 2);
        for _ in 0..6 {
            tracker.advance_time(2.0);
        }
        assert!(!tracker.nearest_threat(0, 0, 50.0).valid);
    }
}
