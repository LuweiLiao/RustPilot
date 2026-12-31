//! 固定翼着陆状态机：进近 -> 拉平 -> 滑跑 -> 完成。

use rp_math::clamp_f32;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FixedWingLandingPhase {
    Approach,
    Flare,
    Rollout,
    Complete,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingConfig {
    pub approach_airspeed_mps: f32,
    pub flare_airspeed_mps: f32,
    pub flare_altitude_m: f32,
    pub flare_time_s: f32,
    pub rollout_time_s: f32,
    pub flare_pitch_rad: f32,
    pub min_airspeed_mps: f32,
    pub max_sink_mps: f32,
}

impl Default for FixedWingLandingConfig {
    fn default() -> Self {
        Self {
            approach_airspeed_mps: 14.0,
            flare_airspeed_mps: 11.0,
            flare_altitude_m: 5.0,
            flare_time_s: 3.0,
            rollout_time_s: 8.0,
            flare_pitch_rad: 0.08,
            min_airspeed_mps: 9.0,
            max_sink_mps: 3.0,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingOutput {
    pub phase: FixedWingLandingPhase,
    pub target_airspeed_mps: f32,
    pub target_altitude_m: f32,
    pub pitch_rad: f32,
    pub throttle: f32,
    pub flare_progress: f32,
    pub complete: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingController {
    pub config: FixedWingLandingConfig,
    pub phase: FixedWingLandingPhase,
    pub elapsed_s: f32,
}

impl Default for FixedWingLandingController {
    fn default() -> Self {
        Self {
            config: FixedWingLandingConfig::default(),
            phase: FixedWingLandingPhase::Approach,
            elapsed_s: 0.0,
        }
    }
}

impl FixedWingLandingController {
    pub fn reset(&mut self) {
        self.phase = FixedWingLandingPhase::Approach;
        self.elapsed_s = 0.0;
    }

    pub fn update(
        &mut self,
        dt_s: f32,
        altitude_m: f32,
        airspeed_mps: f32,
        distance_to_runway_m: f32,
    ) -> FixedWingLandingOutput {
        self.elapsed_s += clamp_f32(dt_s, 0.0, 0.5);
        let cfg = self.config;
        match self.phase {
            FixedWingLandingPhase::Approach => {
                if altitude_m <= cfg.flare_altitude_m || distance_to_runway_m < 30.0 {
                    self.phase = FixedWingLandingPhase::Flare;
                    self.elapsed_s = 0.0;
                }
            }
            FixedWingLandingPhase::Flare => {
                if self.elapsed_s >= cfg.flare_time_s {
                    self.phase = FixedWingLandingPhase::Rollout;
                    self.elapsed_s = 0.0;
                }
            }
            FixedWingLandingPhase::Rollout => {
                if self.elapsed_s >= cfg.rollout_time_s || airspeed_mps < cfg.min_airspeed_mps {
                    self.phase = FixedWingLandingPhase::Complete;
                    self.elapsed_s = 0.0;
                }
            }
            FixedWingLandingPhase::Complete => {}
        }
        let flare_progress = if cfg.flare_time_s > 0.0 {
            clamp_f32(self.elapsed_s / cfg.flare_time_s, 0.0, 1.0)
        } else {
            1.0
        };
        match self.phase {
            FixedWingLandingPhase::Approach => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: cfg.approach_airspeed_mps.max(cfg.min_airspeed_mps),
                target_altitude_m: 0.0,
                pitch_rad: 0.0,
                throttle: 0.45,
                flare_progress: 0.0,
                complete: false,
            },
            FixedWingLandingPhase::Flare => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: cfg.flare_airspeed_mps.max(cfg.min_airspeed_mps),
                target_altitude_m: 0.0,
                pitch_rad: cfg.flare_pitch_rad * flare_progress,
                throttle: 0.45 * (1.0 - flare_progress),
                flare_progress,
                complete: false,
            },
            FixedWingLandingPhase::Rollout => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: cfg.min_airspeed_mps,
                target_altitude_m: 0.0,
                pitch_rad: 0.0,
                throttle: 0.0,
                flare_progress: 1.0,
                complete: false,
            },
            FixedWingLandingPhase::Complete => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: 0.0,
                target_altitude_m: 0.0,
                pitch_rad: 0.0,
                throttle: 0.0,
                flare_progress: 1.0,
                complete: true,
            },
        }
    }
}
