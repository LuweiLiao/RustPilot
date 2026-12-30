//! 相机触发和云台姿态目标服务。

use rp_math::{BodyFrd, Quat, WorldNed};

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CameraTriggerScheduler {
    pub enabled: bool,
    pub interval_s: f32,
    pub distance_m: f32,
    pub sequence: u32,
    timer_s: f32,
    distance_accum_m: f32,
}

impl Default for CameraTriggerScheduler {
    fn default() -> Self {
        Self {
            enabled: false,
            interval_s: 1.0,
            distance_m: 0.0,
            sequence: 0,
            timer_s: 0.0,
            distance_accum_m: 0.0,
        }
    }
}

impl CameraTriggerScheduler {
    pub fn reset(&mut self) {
        self.timer_s = 0.0;
        self.distance_accum_m = 0.0;
        self.sequence = 0;
    }

    pub fn update(&mut self, dt_s: f32, distance_delta_m: f32) -> Option<u32> {
        if !self.enabled {
            return None;
        }
        self.timer_s += dt_s.max(0.0);
        self.distance_accum_m += distance_delta_m.max(0.0);
        if self.timer_s >= self.interval_s.max(0.01)
            || (self.distance_m > 0.0 && self.distance_accum_m >= self.distance_m)
        {
            self.timer_s = 0.0;
            self.distance_accum_m = 0.0;
            self.sequence = self.sequence.wrapping_add(1);
            Some(self.sequence)
        } else {
            None
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct GimbalTarget {
    pub attitude_b2n: Quat<BodyFrd, WorldNed>,
    pub stabilize_roll: bool,
    pub stabilize_pitch: bool,
    pub stabilize_yaw: bool,
}

impl Default for GimbalTarget {
    fn default() -> Self {
        Self {
            attitude_b2n: Quat::identity(),
            stabilize_roll: true,
            stabilize_pitch: true,
            stabilize_yaw: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_scheduler_supports_time_and_distance_triggers() {
        let mut scheduler = CameraTriggerScheduler {
            enabled: true,
            interval_s: 2.0,
            ..CameraTriggerScheduler::default()
        };
        assert_eq!(scheduler.update(1.0, 0.0), None);
        assert_eq!(scheduler.update(1.1, 0.0), Some(1));
        scheduler.distance_m = 5.0;
        assert_eq!(scheduler.update(0.01, 6.0), Some(2));
    }
}
