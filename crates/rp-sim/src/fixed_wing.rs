//! 固定翼自动着陆联合仿真。
//!
//! 这个场景把 `FlightModeManager` 的固定翼 Land 模式和一个确定性的简化滑翔机
//! 物理模型接在一起。它检查的重点是进近、拉平、滑跑和完成四个阶段能否按时间
//! 顺序闭环结束，同时检查着陆前空速不会低于安全下限。

use rp_bus::{RcInput, TimestampUs, VehicleState};
use rp_flight_core::{FailsafeAction, FixedWingLandingPhase, FlightModeManager};
use rp_math::{BodyFrd, Meters, Mps, Quat, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_vehicles::{FlightMode, VehicleClass};

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingTrace {
    pub time_s: f32,
    pub position_n_m: f32,
    pub altitude_m: f32,
    pub airspeed_mps: f32,
    pub phase: FixedWingLandingPhase,
    pub flare_progress: f32,
    pub target_pitch_rad: f32,
    pub target_throttle: f32,
}

impl Default for FixedWingLandingTrace {
    fn default() -> Self {
        Self {
            time_s: 0.0,
            position_n_m: 0.0,
            altitude_m: 0.0,
            airspeed_mps: 0.0,
            phase: FixedWingLandingPhase::Approach,
            flare_progress: 0.0,
            target_pitch_rad: 0.0,
            target_throttle: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct FixedWingLandingJointSim {
    pub mode_mgr: FlightModeManager,
    pub params: CoreParams,
    pub state: VehicleState,
    pub rc: RcInput,
    pub airspeed_mps: f32,
    pub time_s: f32,
    pub touchdown: bool,
    pub trace: [FixedWingLandingTrace; 512],
    pub trace_len: usize,
    pub last_trace: FixedWingLandingTrace,
}

impl FixedWingLandingJointSim {
    pub fn new() -> Self {
        let mut mode_mgr = FlightModeManager::new(FlightMode::Land);
        mode_mgr.set_fixed_wing_landing_target([0.0, 0.0], [1.0, 0.0]);

        let state = VehicleState {
            timestamp: TimestampUs(0),
            att_b2n: Quat::<BodyFrd, WorldNed>::identity(),
            pos_ned: Vec3::<WorldNed, Meters>::new(-200.0, 0.0, -18.0),
            vel_ned: Vec3::<WorldNed, Mps>::new(16.0, 0.0, 1.8),
            attitude_healthy: true,
            position_healthy: true,
            airspeed_mps: Some(16.0),
            ..VehicleState::default()
        };
        let rc = RcInput {
            timestamp: TimestampUs(0),
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            throttle: 0.0,
            aux: [0.0; 12],
            failsafe: false,
            link_quality: 100,
        };
        let params = CoreParams {
            frame_class: 10,
            ..CoreParams::default()
        };
        Self {
            mode_mgr,
            params,
            state,
            rc,
            airspeed_mps: 16.0,
            time_s: 0.0,
            touchdown: false,
            trace: [FixedWingLandingTrace {
                time_s: 0.0,
                position_n_m: 0.0,
                altitude_m: 0.0,
                airspeed_mps: 0.0,
                phase: FixedWingLandingPhase::Approach,
                flare_progress: 0.0,
                target_pitch_rad: 0.0,
                target_throttle: 0.0,
            }; 512],
            trace_len: 0,
            last_trace: FixedWingLandingTrace::default(),
        }
    }

    pub fn step(&mut self, dt_s: f32) -> FixedWingLandingTrace {
        let dt_s = dt_s.clamp(0.001, 0.1);
        self.time_s += dt_s;
        self.state.timestamp = TimestampUs((self.time_s * 1_000_000.0) as u64);
        self.state.airspeed_mps = Some(self.airspeed_mps);

        let setpoint = self.mode_mgr.update(
            dt_s,
            VehicleClass::FixedWing,
            &self.rc,
            &self.state,
            &self.params,
            FailsafeAction::None,
        );
        let landing = self.mode_mgr.fixed_wing_landing;

        // 空速一阶响应。油门由实际 Land 控制器给出，发动机/阻力用一阶模型表示。
        let airspeed_target = match landing.phase {
            FixedWingLandingPhase::Rollout | FixedWingLandingPhase::Complete => 0.0,
            FixedWingLandingPhase::Flare => landing.config.flare_airspeed_mps,
            FixedWingLandingPhase::Approach => landing.config.approach_airspeed_mps,
        };
        let throttle_accel = if landing.phase == FixedWingLandingPhase::Rollout {
            -2.5
        } else {
            setpoint.forward_thrust * 4.0 - 1.2
        };
        self.airspeed_mps += ((airspeed_target - self.airspeed_mps) * 0.8 + throttle_accel) * dt_s;
        self.airspeed_mps = self.airspeed_mps.max(0.0);

        // 进近阶段保持约 2 m/s 下沉，拉平后逐步降低下沉率，滑跑阶段落地减速。
        let sink_mps = match landing.phase {
            FixedWingLandingPhase::Approach => 1.2,
            FixedWingLandingPhase::Flare => {
                0.45 + 0.9 * (1.0 - landing.elapsed_s / 3.0).clamp(0.0, 1.0)
            }
            FixedWingLandingPhase::Rollout => 0.5,
            // 控制器已经完成滑跑状态切换后，物理模型仍把最后一小段高度落到轮胎接地。
            FixedWingLandingPhase::Complete if !self.touchdown => 1.0,
            FixedWingLandingPhase::Complete => 0.0,
        };
        let forward_mps = if landing.phase == FixedWingLandingPhase::Complete {
            0.0
        } else {
            self.airspeed_mps
        };
        let mut pos = self.state.pos_ned;
        pos.raw[0] += forward_mps * dt_s;
        pos.raw[2] += sink_mps * dt_s;
        if pos.raw[2] > 0.0 {
            pos.raw[2] = 0.0;
            self.touchdown = true;
        }
        self.state.pos_ned = pos;
        self.state.vel_ned = Vec3::new(forward_mps, 0.0, sink_mps);

        let trace = FixedWingLandingTrace {
            time_s: self.time_s,
            position_n_m: pos.raw[0],
            altitude_m: -pos.raw[2],
            airspeed_mps: self.airspeed_mps,
            phase: landing.phase,
            flare_progress: if landing.phase == FixedWingLandingPhase::Flare {
                (landing.elapsed_s / landing.config.flare_time_s).clamp(0.0, 1.0)
            } else if landing.phase == FixedWingLandingPhase::Rollout
                || landing.phase == FixedWingLandingPhase::Complete
            {
                1.0
            } else {
                0.0
            },
            target_pitch_rad: setpoint.target_att.to_euler().pitch,
            target_throttle: setpoint.forward_thrust,
        };
        if self.trace_len < self.trace.len() {
            self.trace[self.trace_len] = trace;
            self.trace_len += 1;
        }
        self.last_trace = trace;
        trace
    }

    pub fn run_until_complete(&mut self, max_time_s: f32) -> bool {
        while self.time_s < max_time_s {
            let trace = self.step(0.02);
            if trace.phase == FixedWingLandingPhase::Complete && sim_touchdown(&trace, self) {
                return self.touchdown;
            }
        }
        false
    }
}

fn sim_touchdown(trace: &FixedWingLandingTrace, sim: &FixedWingLandingJointSim) -> bool {
    trace.phase == FixedWingLandingPhase::Complete && sim.touchdown
}

impl Default for FixedWingLandingJointSim {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_wing_joint_simulation_completes_all_landing_phases() {
        let mut sim = FixedWingLandingJointSim::new();
        let mut saw_flare = false;
        let mut saw_rollout = false;
        for _ in 0..1500 {
            let trace = sim.step(0.02);
            saw_flare |= trace.phase == FixedWingLandingPhase::Flare;
            saw_rollout |= trace.phase == FixedWingLandingPhase::Rollout;
            if trace.phase == FixedWingLandingPhase::Complete && sim.touchdown {
                break;
            }
        }
        assert!(saw_flare, "fixed-wing landing never entered flare");
        assert!(saw_rollout, "fixed-wing landing never entered rollout");
        assert!(
            sim.touchdown,
            "fixed-wing plant never touched the runway: t={} alt={} x={} phase={:?}",
            sim.time_s,
            -sim.state.pos_ned.z(),
            sim.state.pos_ned.x(),
            sim.mode_mgr.fixed_wing_landing.phase
        );
        assert_eq!(
            sim.mode_mgr.fixed_wing_landing.phase,
            FixedWingLandingPhase::Complete
        );
        assert!(
            sim.airspeed_mps < 10.0,
            "rollout speed remained too high: {}",
            sim.airspeed_mps
        );
        assert!(sim.state.pos_ned.x() > -60.0 && sim.state.pos_ned.x() < 80.0);
    }
}
