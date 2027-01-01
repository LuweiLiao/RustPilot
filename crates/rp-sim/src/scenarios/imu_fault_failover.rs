use super::{
    plant::{Rotorcraft, DT},
    ScenarioMetrics,
};
use rp_bus::ImuFiltered;
use rp_control::{AttitudeRateSetpoint, MatrixAllocator};
use rp_estimator::{EskfConfig, MultiLaneEskf3};
use rp_math::{EulerRpy, Quat};

#[derive(Debug, Copy, Clone)]
enum Fault {
    Bias,
    Freeze,
}

fn exercise(fault: Fault) {
    let mut quad = Rotorcraft::new(MatrixAllocator::<4>::quad_x());
    quad.body.pos_ned.raw[2] = -10.;
    // Gravity alone is not a vertical reference while the vehicle accelerates laterally.
    let mut filter = MultiLaneEskf3::<3>::new(EskfConfig {
        enable_gravity_aiding: false,
        ..Default::default()
    });
    filter.set_initial_pos_vel(quad.body.pos_ned, quad.body.vel_ned);
    let mut m = ScenarioMetrics::default();
    let mut selected = ImuFiltered::default();
    let mut last_good = selected;
    let mut peak_rate = 0.0_f32;
    for k in 1..=800 {
        let s = filter.vehicle_state();
        let roll = 0.28 * (2.4 * (k as f32 * DT - 5.) + 0.6).sin();
        let target = Quat::from_euler(EulerRpy {
            roll,
            pitch: 0.,
            yaw: 0.,
        });
        quad.control(
            AttitudeRateSetpoint::from_quat(target, quad.collective(&s)),
            &s,
            &selected,
        );
        let imu = quad.step(k, 0.);
        let mut lanes = std::array::from_fn(|i| {
            let mut sample = imu;
            let phase = (k as f32) * (0.31 + i as f32 * 0.27);
            sample.gyro.raw[0] += 0.0005 * phase.sin();
            sample.accel.raw[2] += 0.003 * phase.cos();
            Some(sample)
        });
        if k < 500 {
            last_good = lanes[0].unwrap();
        } else {
            match fault {
                Fault::Bias => lanes[0].as_mut().unwrap().gyro.raw[0] += 0.40,
                Fault::Freeze => lanes[0] = Some(last_good),
            }
            if k == 500 {
                assert!(imu.gyro.x().abs() > 0.25);
            }
            peak_rate = peak_rate.max(imu.gyro.x().abs());
        }
        let estimate = filter.update_imu_lanes(&lanes, DT);
        let active = filter.active_lane() as usize;
        selected = lanes[active].unwrap();
        if k < 500 {
            assert_eq!(filter.switch_count(), 0);
        }
        if active != 0 {
            m.failover_latency_ms.get_or_insert((k - 500) * 10);
        }
        if m.failover_latency_ms.is_some() {
            assert_ne!(active, 0);
            let err = estimate.att_b2n.angle_to(quad.body.att_b2n).to_degrees();
            assert!(err.is_finite());
            m.max_attitude_error_deg = m.max_attitude_error_deg.max(err);
        }
    }
    if matches!(fault, Fault::Freeze) {
        assert!(filter.lane_scores()[0].stuck_count >= 300);
    }
    m.passed = filter.switch_count() == 1
        && filter.active_lane() != 0
        && m.failover_latency_ms.is_some_and(|v| v < 500)
        && m.max_attitude_error_deg < 2.;
    println!(
        "{fault:?} {m:?} lane={} switches={} peak_rad_s={peak_rate}",
        filter.active_lane(),
        filter.switch_count()
    );
    assert!(m.passed);
}

#[test]
fn gyro_step() {
    exercise(Fault::Bias);
}
#[test]
fn frozen_during_bank() {
    exercise(Fault::Freeze);
}
