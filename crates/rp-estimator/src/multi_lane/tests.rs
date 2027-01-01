//! 三 IMU / 三通道 24 态 EKF3 中途硬故障自动切换测试。

use rp_bus::ImuFiltered;
use rp_math::{wrap_pi, EulerRpy, Vec3};

use super::*;
use crate::test_sim::{Lcg, Truth, DEG2RAD};
use crate::EskfConfig;

const DT: f32 = 0.0025;
const FAULT_T: f32 = 20.0;
const END_T: f32 = 40.0;
const MAG_EARTH: [f32; 3] = [27.0, 2.0, 40.0];

#[derive(Copy, Clone, Debug)]
enum Fault {
    GyroBias,
    Freeze,
}

struct FailoverResult {
    active: u8,
    switch_count: u32,
    switch_time: f32,
    max_att_err_deg: f32,
    post_fault_att_err_deg: f32,
    event: LaneResetEvent,
    event_check: (f32, f32, f32),
    faulty_score: f32,
    switch_before_fault: u32,
}

fn run(fault: Fault) -> FailoverResult {
    let mut ml = MultiLaneEskf3::<3>::new(EskfConfig::default());
    let yaw0 = 30.0 * DEG2RAD;
    let rpy = EulerRpy {
        roll: 0.0,
        pitch: 0.0,
        yaw: yaw0,
    };
    let mut truth = Truth::new(rpy, [0.0, 0.0, -20.0], [0.0; 3]);
    ml.set_initial_euler(rpy);
    ml.set_initial_pos_vel(truth.pos_vec(), truth.vel_vec());
    let mut rngs = [Lcg::new(1), Lcg::new(2), Lcg::new(3)];
    let mut meas_rng = Lcg::new(99);
    let biases = [
        [0.002f32, -0.001, 0.001],
        [-0.001, 0.002, 0.0],
        [0.0, -0.002, -0.001],
    ];
    let mut frozen: Option<ImuFiltered> = None;
    let mut res = FailoverResult {
        active: 0,
        switch_count: 0,
        switch_time: -1.0,
        max_att_err_deg: 0.0,
        post_fault_att_err_deg: 0.0,
        event: LaneResetEvent::default(),
        event_check: (0.0, 0.0, 0.0),
        faulty_score: 0.0,
        switch_before_fault: 0,
    };
    let steps = (END_T / DT) as u32;
    for step in 0..steps {
        let t = step as f32 * DT;
        let omega = [
            0.25 * libm::sinf(0.7 * t),
            0.2 * libm::sinf(0.5 * t),
            0.1 * libm::cosf(0.3 * t),
        ];
        let acc = [
            1.5 * libm::sinf(0.4 * t),
            1.0 * libm::cosf(0.3 * t),
            0.2 * libm::sinf(t),
        ];
        truth.step(DT, omega, acc);
        let mut imus: [Option<ImuFiltered>; 3] =
            core::array::from_fn(|k| Some(truth.imu(DT, biases[k], &mut rngs[k], (0.003, 0.05))));
        if t >= FAULT_T {
            match fault {
                Fault::GyroBias => {
                    if let Some(imu) = imus[0].as_mut() {
                        imu.gyro = imu.gyro + Vec3::new(0.35, 0.0, 0.0);
                    }
                }
                Fault::Freeze => {
                    let f = *frozen.get_or_insert(imus[0].unwrap());
                    imus[0] = Some(ImuFiltered {
                        sample_time: truth.timestamp(),
                        ..f
                    });
                }
            }
        }
        let out = ml.update_imu_lanes(&imus, DT);
        if step % 40 == 0 {
            let g = meas_rng.vec3(0.2);
            let p = truth.pos_vec() + Vec3::new(g[0], g[1], g[2]);
            let v = truth.vel_vec() + Vec3::new(g[0] * 0.2, g[1] * 0.2, g[2] * 0.2);
            let _ = ml.fuse_gnss_pos_vel_at(truth.timestamp(), p, v, 0.04, 0.0016);
        }
        if step % 8 == 3 {
            let _ = ml.fuse_baro_at(truth.timestamp(), -truth.pos[2] + meas_rng.gauss(0.1), 0.01);
        }
        if step % 20 == 7 {
            let _ = ml.fuse_mag_at(
                truth.timestamp(),
                truth.mag_body(MAG_EARTH, [0.0; 3]),
                libm::atan2f(MAG_EARTH[1], MAG_EARTH[0]),
                0.01,
            );
        }
        if let Some(ev) = ml.take_reset_event() {
            if t < FAULT_T {
                res.switch_before_fault += 1;
            }
            if res.switch_time < 0.0 {
                res.switch_time = t - FAULT_T;
                res.event = ev;
                // 用切换时刻两条通道的状态独立复核重置量
                let a = ml.lane(ev.from_lane as usize).unwrap().vehicle_state();
                let b = ml.lane(ev.to_lane as usize).unwrap().vehicle_state();
                let dp = (b.pos_ned - a.pos_ned).raw;
                let dv = (b.vel_ned - a.vel_ned).raw;
                let dyaw = wrap_pi(b.att_b2n.to_euler().yaw - a.att_b2n.to_euler().yaw);
                res.event_check = (
                    crate::test_sim::norm3(dp, ev.pos_delta_ned),
                    crate::test_sim::norm3(dv, ev.vel_delta_ned),
                    libm::fabsf(wrap_pi(dyaw - ev.yaw_delta_rad)),
                );
            }
        }
        let att_err = truth.att_err_deg(out.att_b2n);
        if t > 2.0 {
            res.max_att_err_deg = res.max_att_err_deg.max(att_err);
        }
        if t >= FAULT_T {
            res.post_fault_att_err_deg = res.post_fault_att_err_deg.max(att_err);
        }
    }
    res.active = ml.active_lane();
    res.switch_count = ml.switch_count();
    res.faulty_score = ml.lane_scores()[0].score;
    res
}

fn check(name: &str, fault: Fault) {
    let r = run(fault);
    std::println!(
        "[failover-{name}] active={} switch_count={} switch_after_fault={:.3} s max_att_err={:.3} deg post_fault_max_att_err={:.3} deg lane0_score={:.2} event={:?} event_residual=(dp {:.2e} m, dv {:.2e} m/s, dyaw {:.2e} rad)",
        r.active,
        r.switch_count,
        r.switch_time,
        r.max_att_err_deg,
        r.post_fault_att_err_deg,
        r.faulty_score,
        r.event,
        r.event_check.0,
        r.event_check.1,
        r.event_check.2
    );
    assert_eq!(r.switch_before_fault, 0, "spurious switch before fault");
    assert!(
        r.active == 1 || r.active == 2,
        "did not fail over: active={}",
        r.active
    );
    assert!(r.switch_count >= 1);
    assert_eq!(r.event.from_lane, 0);
    assert_eq!(r.event.to_lane, r.active);
    assert!(
        r.switch_time >= 0.0 && r.switch_time < 0.5,
        "slow failover {}",
        r.switch_time
    );
    assert!(
        r.max_att_err_deg < 3.0,
        "attitude excursion {} deg",
        r.max_att_err_deg
    );
    assert!(
        r.post_fault_att_err_deg < 3.0,
        "post-fault excursion {}",
        r.post_fault_att_err_deg
    );
    assert!(r.event_check.0 < 1e-4 && r.event_check.1 < 1e-4 && r.event_check.2 < 1e-4);
    assert!(r.faulty_score > 1.0, "faulty lane still scored healthy");
}

#[test]
fn imu0_gyro_bias_fault_fails_over_with_bounded_attitude() {
    check("gyro-bias", Fault::GyroBias);
}

#[test]
fn imu0_freeze_fault_fails_over_with_bounded_attitude() {
    check("freeze", Fault::Freeze);
}

#[test]
fn selector_hysteresis_prevents_chatter_between_equal_lanes() {
    let mut sel = LaneSelector::<3>::new(LaneSwitchConfig::default());
    let mut rng = Lcg::new(4);
    for _ in 0..20_000u32 {
        let samples: [LaneSample; 3] = core::array::from_fn(|_| LaneSample {
            present: true,
            gyro_rad_s: rng.vec3(0.003),
            accel_mps2: rng.vec3(0.05),
            imu_healthy: true,
            innovation_ratio: 1.0 + rng.gauss(0.5).abs(),
            state_finite: true,
        });
        let _ = sel.step(&samples, 0.0025);
    }
    std::println!(
        "[selector-hysteresis] switches over 50 s of equal noisy lanes = {}",
        sel.switch_count()
    );
    assert!(sel.switch_count() <= 2, "chatter: {}", sel.switch_count());
}

#[test]
fn legacy_update_imu_broadcast_never_switches() {
    let mut ml = MultiLaneEskf3::<3>::default();
    let mut truth = Truth::new(EulerRpy::default(), [0.0; 3], [0.0; 3]);
    let mut rng = Lcg::new(8);
    for _ in 0..4000 {
        truth.step(DT, [0.0; 3], [0.0; 3]);
        let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.002, 0.03));
        let s = ml.update_imu(&imu, DT);
        assert!(s.attitude_healthy);
    }
    assert_eq!(ml.switch_count(), 0);
    let mut ml15 = MultiLaneEskf::<3>::default();
    let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.0, 0.0));
    let imus = [Some(imu), None, Some(imu)];
    let s = ml15.update_imu_lanes(&imus, DT);
    assert_eq!(s.active_ekf_lane, 0);
}
