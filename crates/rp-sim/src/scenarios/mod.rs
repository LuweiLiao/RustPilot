//! Deterministic, simulated-time regressions. Run with cargo test -p rp-sim scenarios -- --nocapture.
use rp_vehicles::FlightMode;

/// Maxima over the scenario's measurement window. Unmeasured axes stay at zero.
#[derive(Debug, Default)]
pub struct ScenarioMetrics {
    pub max_attitude_error_deg: f32,
    pub max_altitude_error_m: f32,
    pub max_horizontal_pos_error_m: f32,
    pub failover_latency_ms: Option<u32>,
    pub final_mode: Option<FlightMode>,
    pub passed: bool,
}

#[cfg(test)]
mod authority_failsafe;
#[cfg(test)]
mod fixed_wing_vtol;
#[cfg(test)]
mod gnss_delay_glitch;
#[cfg(test)]
mod hover_wind_gust;
#[cfg(test)]
mod imu_fault_failover;
#[cfg(test)]
mod motor_loss_reconfig;

#[cfg(test)]
mod plant {
    use crate::RigidBodyPlant;
    use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
    use rp_control::{
        ActuatorFeedback, AllocationStatus, AttitudeRateSetpoint, CascadedPidController,
        ControlAllocator, InnerLoopController, MatrixAllocator,
    };
    use rp_math::{Mps2, Vec3, WorldNed};
    use rp_params::CoreParams;

    pub const G: f32 = 9.80665;
    pub const DT: f32 = 0.01;
    pub fn coordinated_turn(bank: f32, speed: f32) -> f32 {
        G * bank.tan() / speed.max(1.0)
    }

    pub struct Rotorcraft<const N: usize> {
        pub body: RigidBodyPlant,
        pub allocator: MatrixAllocator<N>,
        pub feedback: ActuatorFeedback,
        pub motors: [f32; 16],
        pub thrust: [f32; 16],
        controller: CascadedPidController,
        params: CoreParams,
        sat: AllocationStatus,
    }

    impl<const N: usize> Rotorcraft<N> {
        pub fn new(allocator: MatrixAllocator<N>) -> Self {
            let mut controller = CascadedPidController::new();
            controller.set_on_ground(false);
            let body = RigidBodyPlant::on_ground_level();
            // Begin at lift-off thrust so there is no free fall through the ground.
            let mut thrust = [0.; 16];
            thrust[..N].fill(G * body.mass_kg / body.max_total_thrust_n);
            Self {
                body,
                allocator,
                controller,
                feedback: ActuatorFeedback::default(),
                motors: [0.; 16],
                thrust,
                params: CoreParams::default(),
                sat: AllocationStatus::default(),
            }
        }

        pub fn collective(&self, state: &VehicleState) -> f32 {
            let up = (2.5 * (10. + state.pos_ned.z()) + 3.0 * state.vel_ned.z()).clamp(-5., 6.);
            (G + up) * self.body.mass_kg / self.body.max_total_thrust_n
        }

        pub fn control(
            &mut self,
            target: AttitudeRateSetpoint,
            state: &VehicleState,
            imu: &ImuFiltered,
        ) {
            let wrench = self
                .controller
                .update(DT, &target, state, imu, &self.params, self.sat);
            assert!(wrench
                .torque_body
                .iter()
                .chain(&wrench.force_body)
                .all(|v| v.is_finite()));
            self.sat = self
                .allocator
                .allocate(&wrench, &self.feedback, &mut self.motors);
            assert!(self.motors.iter().all(|v| (0.0..=1.0).contains(v)));
        }

        // First-order rotor response (30 ms time constant), instantaneous loss on failure.
        pub fn step(&mut self, tick: u32, wind_e: f32) -> ImuFiltered {
            for i in 0..N {
                self.thrust[i] = if self.feedback.healthy_mask & (1 << i) == 0 {
                    0.
                } else {
                    self.thrust[i] + (self.motors[i] - self.thrust[i]) * DT / 0.03
                };
            }
            let w = self.allocator.achieved_wrench(&self.thrust);
            let b = &mut self.body;
            let old = b.att_b2n;
            let omega = b.omega_body.raw;
            let j = b.inertia_diag;
            for i in 0..3 {
                let (a, c) = ((i + 1) % 3, (i + 2) % 3);
                let coupling = (j[a] - j[c]) * omega[a] * omega[c];
                b.omega_body.raw[i] +=
                    DT * (w[i] * b.max_torque_nm[i] + coupling - 0.12 * omega[i]) / j[i];
            }
            b.att_b2n = old.integrate_body_rate(b.omega_body, DT);
            let mut force: Vec3<WorldNed, Mps2> =
                old.transform(Vec3::new(0., 0., -w[3] * b.max_total_thrust_n / b.mass_kg));
            for (i, wind) in [0., wind_e, 0.].into_iter().enumerate() {
                force.raw[i] += 0.45 * (wind - b.vel_ned.raw[i]) / b.mass_kg;
                let acc = force.raw[i] + if i == 2 { G } else { 0. };
                b.pos_ned.raw[i] += DT * (b.vel_ned.raw[i] + 0.5 * DT * acc);
                b.vel_ned.raw[i] += DT * acc;
            }
            assert!(
                b.pos_ned.is_finite()
                    && b.vel_ned.is_finite()
                    && b.att_b2n.is_finite()
                    && b.omega_body.is_finite()
            );
            ImuFiltered {
                sample_time: TimestampUs(u64::from(tick) * 10_000),
                gyro: b.omega_body,
                accel: old.inverse().transform(force),
                healthy: true,
                ..Default::default()
            }
        }

        pub fn tilt_deg(&self) -> f32 {
            let e = self.body.att_b2n.to_euler();
            e.roll.abs().max(e.pitch.abs()).to_degrees()
        }
    }
}
