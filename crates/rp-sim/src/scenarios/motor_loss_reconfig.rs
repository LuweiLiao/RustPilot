use super::{plant::Rotorcraft, ScenarioMetrics};
use rp_bus::{ImuFiltered, VehicleState};
use rp_control::{AttitudeRateSetpoint, MatrixAllocator};
use rp_math::Quat;

#[test]
fn lose_motor_three() {
    let mut hexa = Rotorcraft::new(MatrixAllocator::<6>::hexa_x());
    hexa.body.pos_ned.raw[2] = -10.;
    let mut m = ScenarioMetrics::default();
    let mut imu = ImuFiltered::default();
    let mut rebuilds = 0;
    for k in 0..1000 {
        if k == 400 {
            assert!(hexa.thrust[2] > 0.45 && hexa.tilt_deg() < 0.1);
            rebuilds = hexa.allocator.pinv_rebuild_count();
            hexa.feedback.healthy_mask &= !(1 << 2);
        }
        let b = &hexa.body;
        let s = VehicleState {
            att_b2n: b.att_b2n,
            pos_ned: b.pos_ned,
            vel_ned: b.vel_ned,
            gyro_body: b.omega_body,
            attitude_healthy: true,
            ..Default::default()
        };
        let target = AttitudeRateSetpoint::from_quat(Quat::identity(), hexa.collective(&s));
        hexa.control(target, &s, &imu);
        imu = hexa.step(k + 1, 0.);
        if k >= 400 {
            assert_eq!(hexa.motors[2], 0.);
            assert_eq!(hexa.thrust[2], 0.);
            assert_eq!(hexa.allocator.active_mask(), 0x3b);
            m.max_attitude_error_deg = m.max_attitude_error_deg.max(hexa.tilt_deg());
            let p = hexa.body.pos_ned;
            m.max_altitude_error_m = m.max_altitude_error_m.max((p.z() + 10.).abs());
            m.max_horizontal_pos_error_m = m.max_horizontal_pos_error_m.max(p.x().hypot(p.y()));
        }
    }
    assert_eq!(hexa.allocator.pinv_rebuild_count(), rebuilds + 1);
    m.passed = (0.01..8.).contains(&m.max_attitude_error_deg)
        && m.max_altitude_error_m < 1.5
        && hexa.tilt_deg() < 1.
        && hexa.body.vel_ned.z().abs() < 0.1;
    println!("hexa {m:?} final_deg={}", hexa.tilt_deg());
    assert!(m.passed);
}
