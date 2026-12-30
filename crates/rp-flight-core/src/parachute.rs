//! 降落伞部署安全状态机。

use rp_math::clamp_f32;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ParachuteState {
    Ready,
    Arming,
    Deployed,
    Disabled,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ParachuteConfig {
    pub enabled: bool,
    pub min_altitude_m: f32,
    pub min_speed_mps: f32,
    pub deploy_delay_s: f32,
    pub servo_pwm_us: u16,
}

impl Default for ParachuteConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            min_altitude_m: 15.0,
            min_speed_mps: 8.0,
            deploy_delay_s: 0.2,
            servo_pwm_us: 1900,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ParachuteInputs {
    pub armed: bool,
    pub altitude_m: f32,
    pub vertical_speed_mps: f32,
    pub attitude_healthy: bool,
    pub crash_detected: bool,
    pub manual_release: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ParachuteController {
    pub config: ParachuteConfig,
    pub state: ParachuteState,
    timer_s: f32,
}

impl Default for ParachuteController {
    fn default() -> Self {
        Self {
            config: ParachuteConfig::default(),
            state: ParachuteState::Ready,
            timer_s: 0.0,
        }
    }
}

impl ParachuteController {
    pub fn reset(&mut self) {
        self.state = if self.config.enabled {
            ParachuteState::Ready
        } else {
            ParachuteState::Disabled
        };
        self.timer_s = 0.0;
    }

    pub fn update(&mut self, dt_s: f32, input: ParachuteInputs) -> u16 {
        if self.state == ParachuteState::Deployed {
            return self.config.servo_pwm_us;
        }
        if !self.config.enabled {
            self.state = ParachuteState::Disabled;
            return 1000;
        }
        let speed = input.vertical_speed_mps.abs();
        let trigger = input.manual_release
            || input.crash_detected
            || (input.armed
                && input.altitude_m >= self.config.min_altitude_m
                && speed >= self.config.min_speed_mps
                && !input.attitude_healthy);
        if trigger && self.state == ParachuteState::Ready {
            self.state = ParachuteState::Arming;
            self.timer_s = 0.0;
        }
        if self.state == ParachuteState::Arming {
            self.timer_s += clamp_f32(dt_s, 0.0, 0.5);
            if self.timer_s >= self.config.deploy_delay_s {
                self.state = ParachuteState::Deployed;
                return self.config.servo_pwm_us;
            }
        }
        1000
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parachute_requires_confirmed_failure_and_deploys_once() {
        let mut ctl = ParachuteController {
            config: ParachuteConfig {
                enabled: true,
                deploy_delay_s: 0.1,
                ..ParachuteConfig::default()
            },
            state: ParachuteState::Ready,
            ..ParachuteController::default()
        };
        let input = ParachuteInputs {
            armed: true,
            altitude_m: 30.0,
            vertical_speed_mps: 12.0,
            attitude_healthy: false,
            crash_detected: false,
            manual_release: false,
        };
        assert_eq!(ctl.update(0.05, input), 1000);
        assert_eq!(ctl.update(0.06, input), 1900);
        assert_eq!(ctl.state, ParachuteState::Deployed);
        assert_eq!(ctl.update(1.0, input), 1900);
    }
}
