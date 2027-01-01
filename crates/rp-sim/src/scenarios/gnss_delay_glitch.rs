use super::{
    plant::{DT, G},
    ScenarioMetrics,
};
use rp_bus::TimestampUs;
use rp_estimator::{Eskf3Core, EskfConfig, FusionStatus};
use rp_math::{Meters, Mps, Vec3, WorldNed};

// Constant northward acceleration with a smaller oscillatory east component.
fn truth(t: f32) -> (Vec3<WorldNed, Meters>, Vec3<WorldNed, Mps>) {
    (
        Vec3::new(0.6 * t * t, 1. - t.cos(), 0.),
        Vec3::new(1.2 * t, t.sin(), 0.),
    )
}

#[test]
fn delayed_multipath() {
    let mut filter = Eskf3Core::new(EskfConfig {
        enable_gravity_aiding: false,
        ..Default::default()
    });
    let mut m = ScenarioMetrics::default();
    let mut squares = 0.;
    let mut count = 0;
    let mut spike = 0.0_f32;
    let mut recovery = 0.0_f32;
    let mut min_nis = f32::INFINITY;
    let mut accepted_after = 0;
    for k in 1_u64..=1200 {
        let t = k as f32 * DT;
        let now = TimestampUs(k * 10_000);
        // A small constant accelerometer bias makes uncorrected dead reckoning drift.
        filter.predict_imu_at(
            now,
            DT,
            Vec3::zero(),
            Vec3::new(1.23, (t - 0.5 * DT).cos(), -G),
        );
        let glitch = (600..750).contains(&k);
        if k % 50 == 0 {
            let obs = TimestampUs(now.0 - 150_000);
            let (mut p, v) = truth(obs.0 as f32 * 1e-6);
            p.raw[1] += 0.04 * (3. * t).sin();
            if glitch {
                p.raw[0] += 50.;
            }
            match filter.fuse_gnss_pos_vel_at(obs, p, v, 0.04, 0.01) {
                FusionStatus::RejectedInnovation { nis } if glitch => min_nis = min_nis.min(nis),
                FusionStatus::Accepted { .. } if !glitch => accepted_after += u32::from(k >= 750),
                other => panic!("GNSS at {t}: {other:?}"),
            }
        }
        let dp = filter.vehicle_state().pos_ned - truth(t).0;
        assert!(dp.is_finite());
        let e = dp.norm();
        m.max_horizontal_pos_error_m = m.max_horizontal_pos_error_m.max(dp.x().hypot(dp.y()));
        m.max_altitude_error_m = m.max_altitude_error_m.max(dp.z().abs());
        if glitch {
            spike = spike.max(e);
        } else {
            squares += e * e;
            count += 1;
            if k >= 750 {
                recovery = recovery.max(e);
            }
        }
    }
    let rms = (squares / count as f32).sqrt();
    let stats = filter.stats();
    m.passed = rms < 0.5
        && spike < 1.5
        && stats.gnss_rejected == 3
        && accepted_after == 10
        && recovery < 0.5
        && min_nis > 25.;
    println!("GNSS {m:?} rms={rms} spike={spike} recovery={recovery} rejected={} min_nis={min_nis} accepted_after={accepted_after}",stats.gnss_rejected);
    assert!(m.passed);
}
