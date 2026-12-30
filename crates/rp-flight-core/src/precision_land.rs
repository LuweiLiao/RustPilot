//! 精确降落目标滤波与下降速度控制。

use rp_math::clamp_f32;

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LandingTargetObservation {
    pub timestamp_us: u64,
    pub x_body_m: f32,
    pub y_body_m: f32,
    pub distance_m: f32,
    pub size_rad: f32,
    pub valid: bool,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LandingCommand {
    pub lateral_velocity_body_mps: [f32; 2],
    pub descent_rate_mps: f32,
    pub target_visible: bool,
    pub flare: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct PrecisionLandingController {
    pub enabled: bool,
    pub max_lateral_speed_mps: f32,
    pub max_descent_rate_mps: f32,
    pub flare_altitude_m: f32,
    pub max_target_age_s: f32,
    target: LandingTargetObservation,
    filtered_xy: [f32; 2],
    lost_time_s: f32,
}

impl Default for PrecisionLandingController {
    fn default() -> Self {
        Self {
            enabled: false,
            max_lateral_speed_mps: 1.5,
            max_descent_rate_mps: 0.7,
            flare_altitude_m: 1.5,
            max_target_age_s: 0.4,
            target: LandingTargetObservation::default(),
            filtered_xy: [0.0; 2],
            lost_time_s: 0.0,
        }
    }
}

impl PrecisionLandingController {
    pub fn update_observation(&mut self, observation: LandingTargetObservation) {
        if observation.valid && observation.x_body_m.is_finite() && observation.y_body_m.is_finite()
        {
            self.target = observation;
            self.filtered_xy[0] = 0.7 * self.filtered_xy[0] + 0.3 * observation.x_body_m;
            self.filtered_xy[1] = 0.7 * self.filtered_xy[1] + 0.3 * observation.y_body_m;
            self.lost_time_s = 0.0;
        }
    }

    pub fn update(&mut self, dt_s: f32, altitude_m: f32) -> LandingCommand {
        let dt = clamp_f32(dt_s, 0.0, 0.2);
        if !self.target.valid {
            self.lost_time_s += dt;
        }
        let visible = self.enabled && self.lost_time_s <= self.max_target_age_s;
        if !visible {
            return LandingCommand {
                descent_rate_mps: self.max_descent_rate_mps * 0.5,
                target_visible: false,
                ..LandingCommand::default()
            };
        }
        let vx = clamp_f32(
            -self.filtered_xy[0] * 0.8,
            -self.max_lateral_speed_mps,
            self.max_lateral_speed_mps,
        );
        let vy = clamp_f32(
            -self.filtered_xy[1] * 0.8,
            -self.max_lateral_speed_mps,
            self.max_lateral_speed_mps,
        );
        LandingCommand {
            lateral_velocity_body_mps: [vx, vy],
            descent_rate_mps: if altitude_m < self.flare_altitude_m {
                self.max_descent_rate_mps * 0.25
            } else {
                self.max_descent_rate_mps
            },
            target_visible: true,
            flare: altitude_m < self.flare_altitude_m,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn landing_controller_slows_lateral_error_and_flares() {
        let mut ctl = PrecisionLandingController {
            enabled: true,
            ..PrecisionLandingController::default()
        };
        ctl.update_observation(LandingTargetObservation {
            valid: true,
            x_body_m: 0.5,
            y_body_m: -0.25,
            ..LandingTargetObservation::default()
        });
        let cmd = ctl.update(0.02, 1.0);
        assert!(cmd.target_visible);
        assert!(cmd.lateral_velocity_body_mps[0] < 0.0);
        assert!(cmd.flare);
    }
}
