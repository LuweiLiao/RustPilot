//! 2D 障碍物避让服务，采用固定扇区和候选航向搜索。

use libm::{cosf, fabsf, fmodf, sqrtf};
use rp_math::clamp_f32;

pub const AVOIDANCE_SECTORS: usize = 72;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AvoidanceDecision {
    pub heading_rad: f32,
    pub speed_mps: f32,
    pub blocked: bool,
    pub emergency_stop: bool,
    pub minimum_clearance_m: f32,
}

impl Default for AvoidanceDecision {
    fn default() -> Self {
        Self {
            heading_rad: 0.0,
            speed_mps: 0.0,
            blocked: false,
            emergency_stop: false,
            minimum_clearance_m: 1.0e9,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ObstacleAvoidance {
    distances_m: [f32; AVOIDANCE_SECTORS],
    valid: [bool; AVOIDANCE_SECTORS],
    pub safety_margin_m: f32,
    pub emergency_distance_m: f32,
    pub max_range_m: f32,
}

impl Default for ObstacleAvoidance {
    fn default() -> Self {
        Self {
            distances_m: [0.0; AVOIDANCE_SECTORS],
            valid: [false; AVOIDANCE_SECTORS],
            safety_margin_m: 2.0,
            emergency_distance_m: 0.8,
            max_range_m: 50.0,
        }
    }
}

impl ObstacleAvoidance {
    pub fn clear(&mut self) {
        self.valid.fill(false);
    }

    pub fn update_sector(&mut self, sector: usize, distance_m: f32) -> bool {
        if sector >= AVOIDANCE_SECTORS || !distance_m.is_finite() || distance_m <= 0.0 {
            return false;
        }
        self.distances_m[sector] = distance_m.min(self.max_range_m);
        self.valid[sector] = true;
        true
    }

    pub fn update_angle(&mut self, angle_rad: f32, distance_m: f32) -> bool {
        let wrapped = wrap_angle(angle_rad);
        let sector = ((wrapped / (2.0 * core::f32::consts::PI)) * AVOIDANCE_SECTORS as f32)
            as usize
            % AVOIDANCE_SECTORS;
        self.update_sector(sector, distance_m)
    }

    pub fn choose(&self, desired_heading_rad: f32, desired_speed_mps: f32) -> AvoidanceDecision {
        let mut min_clearance = self.max_range_m;
        let mut emergency = true;
        for i in 0..AVOIDANCE_SECTORS {
            if self.valid[i] {
                min_clearance = min_clearance.min(self.distances_m[i]);
                if self.distances_m[i] > self.emergency_distance_m {
                    emergency = false;
                }
            } else {
                emergency = false;
            }
        }
        if emergency {
            return AvoidanceDecision {
                heading_rad: desired_heading_rad,
                speed_mps: 0.0,
                blocked: true,
                emergency_stop: true,
                minimum_clearance_m: min_clearance,
            };
        }

        let mut best_score = -1.0e9;
        let mut best_heading = desired_heading_rad;
        let mut best_distance = min_clearance;
        for candidate in 0..36 {
            let delta = (candidate as f32 - 18.0) * (core::f32::consts::PI / 18.0);
            let heading = desired_heading_rad + delta;
            let mut clearance = self.max_range_m;
            let mut angle = wrap_angle(heading);
            let mut samples = 0;
            while samples < 5 {
                let sector = ((angle / (2.0 * core::f32::consts::PI)) * AVOIDANCE_SECTORS as f32)
                    as usize
                    % AVOIDANCE_SECTORS;
                if self.valid[sector] {
                    clearance = clearance.min(self.distances_m[sector]);
                }
                angle += 0.08;
                samples += 1;
            }
            let alignment = cosf(delta);
            let score = alignment * 5.0 + clearance * 0.2 - fabsf(delta) * 0.4;
            if clearance >= self.safety_margin_m && score > best_score {
                best_score = score;
                best_heading = heading;
                best_distance = clearance;
            }
        }
        let blocked = best_score < -1.0e8;
        AvoidanceDecision {
            heading_rad: if blocked {
                desired_heading_rad
            } else {
                best_heading
            },
            speed_mps: if blocked {
                0.0
            } else {
                clamp_f32(desired_speed_mps, 0.0, sqrtf(best_distance.max(0.0)))
            },
            blocked,
            emergency_stop: false,
            minimum_clearance_m: best_distance,
        }
    }
}

#[inline]
fn wrap_angle(angle: f32) -> f32 {
    let period = 2.0 * core::f32::consts::PI;
    let mut wrapped = fmodf(angle, period);
    if wrapped < 0.0 {
        wrapped += period;
    }
    wrapped
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn avoidance_turns_around_blocked_sector_and_stops_when_surrounded() {
        let mut avoid = ObstacleAvoidance::default();
        avoid.update_angle(0.0, 0.5);
        let d = avoid.choose(0.0, 5.0);
        assert!(!d.emergency_stop);
        assert!(d.heading_rad.abs() > 0.01 || d.blocked);
        for i in 0..AVOIDANCE_SECTORS {
            avoid.update_sector(i, 0.5);
        }
        assert!(avoid.choose(0.0, 5.0).emergency_stop);
    }
}
