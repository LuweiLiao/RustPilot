use super::{
    plant::{coordinated_turn, G},
    ScenarioMetrics,
};
use rp_bus::VehicleState;
use rp_control::{ControlAllocator, ControlWrench, VtolQuadPlaneAllocator};
use rp_flight_core::{FlightModeManager, VtolPhase};
use rp_math::{EulerRpy, Quat, Vec3};
use rp_vehicles::FlightMode;

const DT: f32 = 0.02;

// Point mass with coordinated turns, quadratic drag and first-order bank and climb response.
#[derive(Default)]
struct Plane {
    north: f32,
    east: f32,
    heading: f32,
    bank: f32,
    height: f32,
    climb: f32,
    speed: f32,
}
impl Plane {
    fn state(&self) -> VehicleState {
        let [vn, ve] = self.velocity();
        VehicleState {
            att_b2n: Quat::from_euler(EulerRpy {
                roll: self.bank,
                pitch: 0.,
                yaw: self.heading,
            }),
            pos_ned: Vec3::new(self.north, self.east, -self.height),
            vel_ned: Vec3::new(vn, ve, -self.climb),
            airspeed_mps: Some(self.speed),
            attitude_healthy: true,
            position_healthy: true,
            ..Default::default()
        }
    }

    fn velocity(&self) -> [f32; 2] {
        [
            self.speed * self.heading.cos(),
            self.speed * self.heading.sin(),
        ]
    }
    fn step(&mut self, u: &[f32; 16], wing: f32) {
        let lift = u[..4].iter().sum::<f32>() * 0.25;
        self.bank += DT * (u[4] - self.bank) / 0.35;
        self.heading += DT * coordinated_turn(self.bank, self.speed);
        // The trimmed wing carries the fraction of weight released by the rotors.
        // Elevator commands flight path angle, with a 0.6 s response time.
        let vertical = G * (2. * lift + wing - 1.) + (self.speed * u[5].sin() - self.climb) / 0.6;
        self.climb += DT * vertical;
        self.height += DT * self.climb;
        let drag = 0.55 * (self.speed / 16.).powi(2);
        let accel = 6. * (u[6] - drag)
            - wing * G * self.climb / self.speed.max(1.)
            - 0.6 * (1. - wing) * self.speed;
        self.speed = (self.speed + DT * accel).max(0.);
        let [vn, ve] = self.velocity();
        self.north += DT * vn;
        self.east += DT * ve;
    }
}

#[test]
fn quadplane_round_trip() {
    let mut plane = Plane {
        east: 30.,
        ..Default::default()
    };
    // Use the manager's VtolTransitionManager, L1Controller and TecsController.
    let mut modes = FlightModeManager::new(FlightMode::QHover);
    modes.set_armed(true);
    let mut allocator = VtolQuadPlaneAllocator::default();
    let mut m = ScenarioMetrics::default();
    let mut prev = 0.;
    let mut cruise_ticks = 0;
    let mut min_speed = f32::INFINITY;
    let mut max_speed = 0.0_f32;
    let mut approach = 0.;
    let mut forward = 0.;
    let mut back = 0.;
    let mut peak_motor = 0.0_f32;
    let mut peak_surface = 0.0_f32;
    for k in 0..3000 {
        if k == 600 {
            assert!((plane.height - 12.).abs() < 0.2 && prev == 0.);
            assert!(modes.set_mode(FlightMode::Cruise, &plane.state()));
        }
        if k == 2100 {
            assert_eq!(modes.vtol.phase(), VtolPhase::FixedWing);
            assert!((plane.height - 14.).abs() < 0.5 && (plane.speed - 16.).abs() < 0.5);
            approach = plane.east.abs();
            assert!(approach < 0.5);
            assert!(modes.set_mode(FlightMode::QHover, &plane.state()));
        }
        let transition = &mut modes.vtol;
        let blend = transition.update(DT, Some(plane.speed));
        let w = blend.fw_weight;
        assert!((0.0..=1.).contains(&w));
        assert!(if k < 2100 { w >= prev } else { w <= prev });
        assert!((w - prev).abs() <= transition.config.max_blend_rate_per_s * DT + 0.02);
        if w == 1. && prev < 1. {
            forward = plane.speed;
            assert!(forward >= transition.config.transition_airspeed_mps);
        }
        if blend.phase == VtolPhase::Multicopter && k >= 2100 && back == 0. {
            back = plane.speed;
            assert!(back <= transition.config.back_transition_airspeed_mps);
        }
        prev = w;
        let (bank, pitch, pusher) = match blend.phase {
            VtolPhase::FixedWing => {
                let bank = modes.l1.update_waypoint(
                    [0., 0.],
                    [600., 0.],
                    [plane.north, plane.east],
                    plane.velocity(),
                );
                let te = modes
                    .tecs
                    .update(DT, 14., 16., plane.height, plane.climb, plane.speed);
                let error = modes.l1.cross_track_error_m().abs();
                assert!((error - plane.east.abs()).abs() < 0.001);
                cruise_ticks += 1;
                if cruise_ticks > 500 {
                    assert!(error < 3.);
                }
                m.max_horizontal_pos_error_m = m.max_horizontal_pos_error_m.max(error);
                m.max_altitude_error_m = m.max_altitude_error_m.max((plane.height - 14.).abs());
                min_speed = min_speed.min(plane.speed);
                max_speed = max_speed.max(plane.speed);
                (bank, te.pitch_rad, te.throttle)
            }
            VtolPhase::TransitionToFw => (0., 0., 0.95),
            _ => (0., 0., 0.),
        };
        let target = if k < 2100 { 12. } else { 14. };
        let collective = (0.5 + 0.14 * (target - plane.height) - 0.05 * plane.climb).clamp(0., 1.);
        let cmd = ControlWrench {
            force_body: [pusher, 0., collective],
            torque_body: [bank, pitch, 0.],
            aux: [w, 0., 0., 0.],
        };
        let mut u = [0.; 16];
        allocator.allocate(&cmd, &Default::default(), &mut u);
        for (i, &v) in u.iter().enumerate() {
            if matches!(i, 4 | 5 | 7) {
                assert!((-1.0..=1.).contains(&v));
                peak_surface = peak_surface.max(v.abs());
            } else {
                assert!((0.0..=1.).contains(&v));
                peak_motor = peak_motor.max(v);
            }
        }
        if w == 1. {
            assert_eq!(&u[..4], &[0.; 4]);
        }
        plane.step(&u, w);
        assert!((0.0..18.).contains(&plane.height));
    }
    assert_eq!(modes.vtol.phase(), VtolPhase::Multicopter);
    assert_eq!(modes.mode(), FlightMode::QHover);
    m.final_mode = Some(modes.mode());
    m.passed = prev == 0.
        && cruise_ticks > 1100
        && min_speed > 12.
        && max_speed < 20.
        && m.max_altitude_error_m < 3.
        && m.max_horizontal_pos_error_m <= 30.01
        && plane.speed < 0.1
        && (plane.height - 14.).abs() < 0.1
        && peak_surface > 0.05;
    println!("VTOL {m:?} forward={forward} back={back} speed={min_speed}..{max_speed} cross_track_end={approach} cruise_ticks={cruise_ticks} peak_motor={peak_motor} peak_surface={peak_surface} final_height={} final_speed={}",plane.height,plane.speed);
    assert!(m.passed);
}
