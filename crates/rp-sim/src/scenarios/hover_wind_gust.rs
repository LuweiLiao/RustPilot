use super::{
    plant::{Rotorcraft, DT},
    ScenarioMetrics,
};
use rp_control::{AttitudeRateSetpoint, MatrixAllocator};
use rp_estimator::{Eskf3Core, EskfConfig, FusionStatus};
use rp_math::{EulerRpy, Quat};

#[test]
fn gust_at_ten_metres() {
    let mut quad = Rotorcraft::new(MatrixAllocator::<4>::quad_x());
    let mut filter = Eskf3Core::new(EskfConfig::default());
    let mut imu = Default::default();
    let mut m = ScenarioMetrics::default();
    let mut settled = 0.0_f32;
    let mut recovery = 0.0_f32;
    for k in 0..2200 {
        let s = filter.vehicle_state();
        assert!(s.att_b2n.is_finite() && s.vel_ned.is_finite() && s.pos_ned.is_finite());
        let correction =
            |i: usize| (0.12 * s.pos_ned.raw[i] + 0.20 * s.vel_ned.raw[i]).clamp(-0.35, 0.35);
        let target = Quat::from_euler(EulerRpy {
            roll: -correction(1),
            pitch: correction(0),
            yaw: 0.,
        });
        quad.control(
            AttitudeRateSetpoint::from_quat(target, quad.collective(&s)),
            &s,
            &imu,
        );
        let wind = if (800..1400).contains(&k) { 5. } else { 0. };
        imu = quad.step(k + 1, wind);
        filter.predict_imu(&imu, DT);
        let b = &quad.body;
        assert!(b.pos_ned.z() <= 0.);
        if k % 10 == 9 {
            assert!(matches!(
                filter.fuse_gnss_pos_vel(b.pos_ned, b.vel_ned, 0.04, 0.01),
                FusionStatus::Accepted { .. }
            ));
        }
        let h = (b.pos_ned.z() + 10.).abs();
        let tilt = quad.tilt_deg();
        m.max_attitude_error_deg = m.max_attitude_error_deg.max(tilt);
        let xy = b.pos_ned.x().hypot(b.pos_ned.y());
        m.max_horizontal_pos_error_m = m.max_horizontal_pos_error_m.max(xy);
        // Exclude the initial 10 m takeoff step from hover error.
        if k >= 700 {
            m.max_altitude_error_m = m.max_altitude_error_m.max(h);
            if k < 800 {
                assert!(h < 0.1 && b.vel_ned.norm() < 0.1);
            }
        }
        if k >= 2000 {
            recovery = recovery.max(h);
            settled = settled.max(tilt);
            assert!(xy < 0.25);
        }
    }
    m.passed = m.max_attitude_error_deg < 25.
        && m.max_attitude_error_deg > 4.
        && m.max_altitude_error_m < 1.
        && recovery < 1.
        && settled < 2.
        && (0.4..3.).contains(&m.max_horizontal_pos_error_m);
    println!("gust {m:?} settled_deg={settled} recovery_m={recovery}");
    assert!(m.passed);
}
