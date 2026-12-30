//! 轮速编码器解码与打滑检测，供 Rover/Boat 速度估计使用。

use rp_math::clamp_f32;

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct WheelEncoderMeasurement {
    pub timestamp_us: u64,
    pub left_count: i64,
    pub right_count: i64,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct WheelEncoderOutput {
    pub left_distance_m: f32,
    pub right_distance_m: f32,
    pub left_speed_mps: f32,
    pub right_speed_mps: f32,
    pub ground_speed_mps: f32,
    pub slipping: bool,
    pub healthy: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct WheelEncoderFilter {
    pub ticks_per_revolution: f32,
    pub wheel_radius_m: f32,
    pub track_width_m: f32,
    pub slip_threshold_mps: f32,
    last: WheelEncoderMeasurement,
    left_distance_m: f32,
    right_distance_m: f32,
    initialized: bool,
}

impl Default for WheelEncoderFilter {
    fn default() -> Self {
        Self {
            ticks_per_revolution: 2048.0,
            wheel_radius_m: 0.1,
            track_width_m: 0.5,
            slip_threshold_mps: 2.0,
            last: WheelEncoderMeasurement::default(),
            left_distance_m: 0.0,
            right_distance_m: 0.0,
            initialized: false,
        }
    }
}

impl WheelEncoderFilter {
    pub fn update(
        &mut self,
        measurement: WheelEncoderMeasurement,
        gnss_ground_speed_mps: Option<f32>,
    ) -> WheelEncoderOutput {
        if !self.initialized {
            self.last = measurement;
            self.initialized = true;
            return WheelEncoderOutput {
                healthy: true,
                ..WheelEncoderOutput::default()
            };
        }
        let dt = ((measurement
            .timestamp_us
            .saturating_sub(self.last.timestamp_us)) as f32
            * 1e-6)
            .max(1e-4);
        let meters_per_tick =
            2.0 * core::f32::consts::PI * self.wheel_radius_m / self.ticks_per_revolution.max(1.0);
        let left_delta = (measurement.left_count - self.last.left_count) as f32 * meters_per_tick;
        let right_delta =
            (measurement.right_count - self.last.right_count) as f32 * meters_per_tick;
        self.left_distance_m += left_delta;
        self.right_distance_m += right_delta;
        self.last = measurement;
        let left_speed = left_delta / dt;
        let right_speed = right_delta / dt;
        let wheel_speed = 0.5 * (left_speed + right_speed);
        let slipping = gnss_ground_speed_mps
            .map(|speed| (speed - wheel_speed).abs() > self.slip_threshold_mps)
            .unwrap_or(false);
        WheelEncoderOutput {
            left_distance_m: self.left_distance_m,
            right_distance_m: self.right_distance_m,
            left_speed_mps: clamp_f32(left_speed, -50.0, 50.0),
            right_speed_mps: clamp_f32(right_speed, -50.0, 50.0),
            ground_speed_mps: wheel_speed,
            slipping,
            healthy: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheel_encoder_converts_ticks_and_detects_slip() {
        let mut filter = WheelEncoderFilter {
            ticks_per_revolution: 100.0,
            wheel_radius_m: 0.1,
            slip_threshold_mps: 0.5,
            ..WheelEncoderFilter::default()
        };
        filter.update(
            WheelEncoderMeasurement {
                timestamp_us: 0,
                ..WheelEncoderMeasurement::default()
            },
            None,
        );
        let out = filter.update(
            WheelEncoderMeasurement {
                timestamp_us: 1_000_000,
                left_count: 100,
                right_count: 100,
            },
            Some(10.0),
        );
        assert!(out.healthy);
        assert!(out.slipping);
        assert!((out.left_distance_m - 2.0 * core::f32::consts::PI * 0.1).abs() < 1e-4);
    }
}
