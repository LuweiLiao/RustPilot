//! 测距仪观测筛选和高度融合辅助。

use rp_math::clamp_f32;

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct RangefinderMeasurement {
    pub timestamp_us: u64,
    pub distance_m: f32,
    pub quality: u8,
    pub valid: bool,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct RangefinderOutput {
    pub distance_m: f32,
    pub vertical_speed_mps: f32,
    pub healthy: bool,
    pub innovation_m: f32,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct RangefinderFilter {
    pub min_distance_m: f32,
    pub max_distance_m: f32,
    pub max_innovation_m: f32,
    pub min_quality: u8,
    pub filter_alpha: f32,
    last_distance_m: f32,
    last_timestamp_us: u64,
    initialized: bool,
}

impl Default for RangefinderFilter {
    fn default() -> Self {
        Self {
            min_distance_m: 0.15,
            max_distance_m: 40.0,
            max_innovation_m: 4.0,
            min_quality: 20,
            filter_alpha: 0.25,
            last_distance_m: 0.0,
            last_timestamp_us: 0,
            initialized: false,
        }
    }
}

impl RangefinderFilter {
    pub fn reset(&mut self) {
        self.last_distance_m = 0.0;
        self.last_timestamp_us = 0;
        self.initialized = false;
    }

    pub fn update(&mut self, measurement: RangefinderMeasurement) -> RangefinderOutput {
        if !measurement.valid
            || measurement.quality < self.min_quality
            || !measurement.distance_m.is_finite()
            || measurement.distance_m < self.min_distance_m
            || measurement.distance_m > self.max_distance_m
        {
            return RangefinderOutput {
                distance_m: self.last_distance_m,
                healthy: false,
                ..RangefinderOutput::default()
            };
        }
        if !self.initialized {
            self.last_distance_m = measurement.distance_m;
            self.last_timestamp_us = measurement.timestamp_us;
            self.initialized = true;
            return RangefinderOutput {
                distance_m: self.last_distance_m,
                healthy: true,
                ..RangefinderOutput::default()
            };
        }
        let innovation = measurement.distance_m - self.last_distance_m;
        if innovation.abs() > self.max_innovation_m {
            return RangefinderOutput {
                distance_m: self.last_distance_m,
                innovation_m: innovation,
                healthy: false,
                ..RangefinderOutput::default()
            };
        }
        let dt = ((measurement
            .timestamp_us
            .saturating_sub(self.last_timestamp_us)) as f32
            * 1e-6)
            .max(1e-4);
        let filtered = self.last_distance_m + clamp_f32(self.filter_alpha, 0.01, 1.0) * innovation;
        let vertical_speed_mps = (filtered - self.last_distance_m) / dt;
        self.last_distance_m = filtered;
        self.last_timestamp_us = measurement.timestamp_us;
        RangefinderOutput {
            distance_m: filtered,
            vertical_speed_mps,
            healthy: true,
            innovation_m: innovation,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rangefinder_rejects_jump_and_filters_valid_motion() {
        let mut filter = RangefinderFilter::default();
        assert!(
            filter
                .update(RangefinderMeasurement {
                    timestamp_us: 0,
                    distance_m: 5.0,
                    quality: 100,
                    valid: true,
                })
                .healthy
        );
        assert!(
            !filter
                .update(RangefinderMeasurement {
                    timestamp_us: 10_000,
                    distance_m: 20.0,
                    quality: 100,
                    valid: true,
                })
                .healthy
        );
        let out = filter.update(RangefinderMeasurement {
            timestamp_us: 20_000,
            distance_m: 5.5,
            quality: 100,
            valid: true,
        });
        assert!(out.healthy);
        assert!(out.distance_m > 5.0 && out.distance_m < 5.5);
    }
}
