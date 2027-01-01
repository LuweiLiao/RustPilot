//! Slow loop integration tests: per IMU EKF3 lane failover and control authority.

use super::*;
use crate::flight_kernel::ModeRequestError;
use rp_bus::{ImuFiltered, TimestampUs};
use rp_flight_core::{AuthoritySource, DenyReason};
use rp_math::Vec3;
use rp_params::CoreParams;
use rp_vehicles::FlightMode;

const DT: f32 = 0.002;
const DT_US: u64 = 2_000;

/// A healthy, armed, level vehicle with RC linked and sticks centred.
fn armed_input() -> SlowLoopInput {
    let mut i = SlowLoopInput::default();
    i.pkt.armed = true;
    i.pkt.imu_healthy = true;
    i.pkt.healthy_mask = 0b111;
    i.pkt.safety_engaged = false;
    i.pkt.dt_s = DT;
    i.pkt.avg_accel = [0.0, 0.0, -9.80665];
    i.ctrl.rc.failsafe = false;
    i.ctrl.battery.healthy = true;
    i.ctrl.battery.voltage_v = 24.0;
    i.ctrl.battery.remaining_pct = 90;
    i.ctrl.rc_channels_us[4] = 1100; // FLTMODE slot 0 (Stabilize)
    i.position_healthy = true;
    i
}

fn lane(t_us: u64, gyro: [f32; 3], noise: f32) -> ImuFiltered {
    let g = Vec3::new(gyro[0] + noise, gyro[1] - noise, gyro[2] + 0.5 * noise);
    let a = Vec3::new(noise, -noise, -9.80665 + noise);
    ImuFiltered {
        sample_time: TimestampUs(t_us),
        gyro: g,
        accel: a,
        delta_angle_rad: g.raw.map(|v| v * DT),
        delta_vel_mps: a.raw.map(|v| v * DT),
        delta_dt_s: DT,
        healthy: true,
    }
}

/// Three IMUs at rest with small, independent, ever changing noise (a frozen IMU is a
/// fault the lane selector detects). `imu0_gyro` is added to IMU0 only.
fn lanes_at(t_us: u64, imu0_gyro: [f32; 3]) -> [Option<ImuFiltered>; 3] {
    let n = (t_us / DT_US) as u32;
    core::array::from_fn(|k| {
        let noise = 1e-4 * ((n.wrapping_mul(k as u32 + 3) + k as u32) % 7) as f32 - 3e-4;
        let g = if k == 0 { imu0_gyro } else { [0.0; 3] };
        Some(lane(t_us, g, noise))
    })
}

/// Steps the kernel `n` ticks at 500 Hz starting at `*t`, with three healthy IMUs.
fn run(k: &mut SlowLoopKernel, i: &mut SlowLoopInput, t: &mut u64, n: u32) -> SlowLoopOutput {
    let mut o = SlowLoopOutput::default();
    for _ in 0..n {
        *t += DT_US;
        if i.gnss.fix.valid_fix && (*t / DT_US) % 50 == 0 {
            i.gnss.fix.timestamp = TimestampUs(*t); // fresh 10 Hz GNSS
        }
        i.timestamp_us = *t;
        i.pkt.timestamp_us = *t;
        i.pkt.imu_lanes = lanes_at(*t, [0.0; 3]);
        o = k.step(i);
    }
    o
}

/// Kernel in Guided with a healthy position estimate. The pilot's mode switch sits in
/// a slot mapped to Guided: with a manual slot selected the arbiter holds the pilot's
/// mode and refuses automation (`PilotModeHeld`).
fn guided_kernel() -> (SlowLoopKernel, SlowLoopInput, u64) {
    let mut p = CoreParams::default();
    p.fltmode[5] = 4; // ArduCopter custom mode 4 = Guided
    let mut k = SlowLoopKernel::new(&p, DT);
    let mut i = armed_input();
    i.ctrl.rc_channels_us[4] = 1900; // FLTMODE slot 5
    let mut t = 1_000_000;
    i.gnss.fix.valid_fix = true;
    i.gnss.fix.h_acc_m = 0.5;
    i.gnss.fix.s_acc_mps = 0.2;
    i.gnss.local_ned = Some([0.0, 0.0, -10.0]);
    for n in 0..50u64 {
        i.gnss.fix.timestamp = TimestampUs(t + 1);
        run(&mut k, &mut i, &mut t, 10);
        if n > 5 && k.eskf().vehicle_state().position_healthy {
            break;
        }
    }
    assert!(
        k.eskf().vehicle_state().position_healthy,
        "GNSS aided lanes"
    );
    k.submit_mode_request_from(AuthoritySource::GcsCommand, FlightMode::Guided, t)
        .expect("GCS may select Guided");
    // Moving the RC switch is a pilot takeover: leases are refused for 3 s afterwards.
    let lockout_ticks = (rp_flight_core::PILOT_OVERRIDE_LOCKOUT_US / DT_US) as u32;
    run(&mut k, &mut i, &mut t, lockout_ticks + 10);
    assert_eq!(k.mode_mgr.mode(), FlightMode::Guided);
    (k, i, t)
}

#[test]
fn imu0_gyro_fault_switches_ekf3_to_a_healthy_lane() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, DT);
    let mut i = armed_input();
    let mut t = 1_000_000;
    run(&mut k, &mut i, &mut t, 500);
    assert_eq!(k.active_lane(), 0);
    assert_eq!(k.lane_switch_count(), 0);
    let mut switched = None;
    for _ in 0..500 {
        t += DT_US;
        i.timestamp_us = t;
        i.pkt.timestamp_us = t;
        i.pkt.imu_lanes = lanes_at(t, [0.6, 0.0, 0.0]); // IMU0 gyro fault: 0.6 rad/s
        let o = k.step(&i);
        if let Some(ev) = o.lane_reset {
            switched = Some((ev, o));
            break;
        }
    }
    let (ev, o) = switched.expect("lane switch within 1 s of the fault");
    assert_eq!(ev.from_lane, 0);
    assert!(ev.to_lane == 1 || ev.to_lane == 2);
    assert_eq!(k.active_lane(), ev.to_lane);
    assert_eq!(k.lane_switch_count(), 1);
    assert_eq!(k.last_lane_reset(), Some(ev));
    assert_eq!(o.active_ekf_lane, ev.to_lane);
    assert_eq!(o.snapshot.active_ekf_lane, ev.to_lane);
    assert_eq!(
        o.anchor.active_ekf_lane, ev.to_lane,
        "P1 anchor follows the lane"
    );
    assert_eq!(o.ekf_lane_switches, 1);
    assert!(o
        .status_events
        .iter()
        .flatten()
        .any(|e| e.1.starts_with("EKF3 lane switch")));
    // The published attitude follows the healthy IMUs, not the faulty one.
    let roll = o.anchor.att_b2n.to_euler().roll;
    assert!(roll.abs() < 0.2, "roll {roll}");
    // The reset event is reported once.
    let o2 = run(&mut k, &mut i, &mut t, 1);
    assert!(o2.lane_reset.is_none());
}

#[test]
fn delayed_gnss_uses_the_lag_compensated_measurement_time() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, DT);
    assert_eq!(k.delays.gnss_lag_us, 120_000);
    let mut i = armed_input();
    let mut t = 1_000_000;
    run(&mut k, &mut i, &mut t, 200);
    i.gnss.fix.valid_fix = true;
    i.gnss.fix.h_acc_m = 0.5;
    i.gnss.fix.s_acc_mps = 0.2;
    i.gnss.local_ned = Some([3.0, -2.0, -5.0]);
    i.gnss.fix.timestamp = TimestampUs(t);
    run(&mut k, &mut i, &mut t, 20);
    let s = k.eskf().vehicle_state();
    assert!(s.position_healthy);
    assert!((s.pos_ned.raw[0] - 3.0).abs() < 0.5, "{:?}", s.pos_ned.raw);
}

#[test]
fn aux_observations_are_fused_once() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, DT);
    let mut i = armed_input();
    let mut t = 1_000_000;
    run(&mut k, &mut i, &mut t, 50);
    let before = k.eskf().active().aux_stats();
    k.feed_aux_sensors(AuxObservations {
        rangefinder: Some(RangefinderObservation {
            range_m: 2.0,
            variance: 0.01,
        }),
        ..AuxObservations::default()
    });
    run(&mut k, &mut i, &mut t, 3);
    let after = k.eskf().active().aux_stats();
    let fused = |s: rp_estimator::Ekf3AuxStats| s.range_accepted + s.range_rejected;
    assert_eq!(fused(after), fused(before) + 1);
    run(&mut k, &mut i, &mut t, 3);
    assert_eq!(fused(k.eskf().active().aux_stats()), fused(after));
}

#[test]
fn offboard_setpoint_expires_after_its_lease() {
    let (mut k, mut i, mut t) = guided_kernel();
    let target = OffboardTarget::PositionNed([40.0, 0.0, -10.0]);
    let src = AuthoritySource::CompanionOffboard;
    k.submit_offboard_target_from(src, target, 0, t)
        .expect("companion lease in Guided");
    let o = run(&mut k, &mut i, &mut t, 100); // 200 ms: lease (500 ms) still live
    assert_eq!(o.setpoint_owner, Some(src));
    assert_eq!(o.authority_source, Some(src));
    assert_eq!(k.mode_mgr.guided_pose_se3().translation().raw[0], 40.0);
    let mut dropped = None;
    for _ in 0..200 {
        let o = run(&mut k, &mut i, &mut t, 1);
        if o.setpoint_discarded {
            dropped = Some(t);
            break;
        }
    }
    let at = dropped.expect("stale setpoint discarded");
    assert!(at > 0);
    assert_eq!(k.setpoint_owner(), None);
    assert_eq!(k.setpoints_discarded(), 1);
    // Guided now holds the current position instead of flying to the stale target.
    let hold = k.mode_mgr.guided_pose_se3().translation().raw;
    assert!(hold[0].abs() < 5.0, "{hold:?}");
    assert_eq!(k.mode_mgr.mode(), FlightMode::Guided);
}

#[test]
fn pilot_stick_takeover_revokes_script_setpoint_immediately() {
    let (mut k, mut i, mut t) = guided_kernel();
    let src = AuthoritySource::WasmScript;
    let target = OffboardTarget::PositionNed([0.0, 60.0, -30.0]);
    k.submit_offboard_target_from(src, target, 0, t)
        .expect("script lease");
    let o = run(&mut k, &mut i, &mut t, 10);
    assert_eq!(o.setpoint_owner, Some(src));
    i.ctrl.rc.roll = 0.6; // pilot deflects the stick
    let o = run(&mut k, &mut i, &mut t, 1);
    assert!(o.setpoint_discarded, "revoked on the same tick");
    assert_eq!(o.authority_source, Some(AuthoritySource::PilotRc));
    assert_eq!(k.setpoint_owner(), None);
    assert!(k.mode_mgr.guided_pose_se3().translation().raw[1].abs() < 5.0);
    // While the pilot is flying, leased sources are refused.
    let again = k.submit_offboard_target_from(src, target, 0, t);
    assert_eq!(again, Err(DenyReason::PilotSticksActive));
}

#[test]
fn failsafe_and_gcs_setpoint_interaction() {
    let (mut k, mut i, mut t) = guided_kernel();
    k.set_guided_target_ned([12.0, 0.0, -10.0]);
    let o = run(&mut k, &mut i, &mut t, 5);
    assert_eq!(o.setpoint_owner, Some(AuthoritySource::GcsCommand));
    assert_eq!(k.mode_mgr.guided_pose_se3().translation().raw[0], 12.0);
    // RC loss triggers a failsafe: the GCS target is dropped and the mode is recorded as
    // a Failsafe decision.
    i.ctrl.rc.failsafe = true;
    let mut fs = None;
    for _ in 0..3000 {
        let o = run(&mut k, &mut i, &mut t, 1);
        if o.authority_source == Some(AuthoritySource::Failsafe) {
            fs = Some(o);
            break;
        }
    }
    let o = fs.expect("failsafe takes authority");
    assert_eq!(k.setpoint_owner(), None);
    assert_ne!(o.anchor.mode, FlightMode::Guided);
    // A script cannot grab control while the failsafe is active.
    let t2 = OffboardTarget::PositionNed([0.0; 3]);
    let r = k.submit_offboard_target_from(AuthoritySource::WasmScript, t2, 0, t);
    assert!(r.is_err());
}

#[test]
fn entering_guided_never_resumes_an_old_target() {
    let (mut k, mut i, mut t) = guided_kernel();
    k.set_guided_target_ned([25.0, 0.0, -10.0]);
    run(&mut k, &mut i, &mut t, 2);
    k.request_mode_switch(FlightMode::Loiter);
    run(&mut k, &mut i, &mut t, 1000); // two seconds in Loiter
    k.request_mode_switch(FlightMode::Guided);
    let o = run(&mut k, &mut i, &mut t, 1);
    assert_eq!(o.anchor.mode, FlightMode::Guided);
    assert!(k.mode_mgr.guided_pose_se3().translation().raw[0].abs() < 5.0);
}

fn level_attitude() -> OffboardTarget {
    OffboardTarget::Attitude(crate::state::GuidedAttitudeCommand {
        target_att: rp_math::Quat::identity(),
        collective_thrust: 0.9,
        attitude_mode: rp_control::AttitudeControlMode::GeometricSo3,
    })
}

#[test]
fn companion_attitude_cannot_hijack_a_pilot_held_manual_mode() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, DT);
    let mut i = armed_input(); // RC switch in slot 0 = Stabilize
    let mut t = 1_000_000;
    run(&mut k, &mut i, &mut t, 20);
    assert_eq!(k.mode_mgr.mode(), FlightMode::Stabilize);
    let src = AuthoritySource::CompanionOffboard;
    let r = k.request_guided_from(src, level_attitude(), t);
    assert_eq!(
        r,
        Err(ModeRequestError::Denied(DenyReason::PilotModeHeld)),
        "SET_ATTITUDE_TARGET must not force GuidedNoGps"
    );
    let o = run(&mut k, &mut i, &mut t, 10);
    assert_eq!(o.anchor.mode, FlightMode::Stabilize);
    assert_eq!(k.setpoint_owner(), None);
    // A script asking for a manual mode is refused too.
    let r = k.submit_mode_request_from(AuthoritySource::WasmScript, FlightMode::Acro, t);
    assert!(r.is_err());
    assert_eq!(k.mode_mgr.mode(), FlightMode::Stabilize);
}

#[test]
fn gcs_position_target_is_arbitrated_with_its_guided_entry() {
    let (mut k, mut i, mut t) = guided_kernel();
    k.submit_mode_request_from(AuthoritySource::GcsCommand, FlightMode::Loiter, t)
        .expect("GCS selects Loiter");
    run(&mut k, &mut i, &mut t, 5);
    // A GCS target re-enters Guided and is flown.
    let target = OffboardTarget::PositionNed([8.0, 0.0, -10.0]);
    k.request_guided_from(AuthoritySource::GcsCommand, target, t)
        .expect("GCS target");
    let o = run(&mut k, &mut i, &mut t, 2);
    assert_eq!(o.anchor.mode, FlightMode::Guided);
    assert_eq!(o.setpoint_owner, Some(AuthoritySource::GcsCommand));
    // While the pilot holds the sticks, a new target (and its mode change) is refused.
    i.ctrl.rc.pitch = 0.5;
    run(&mut k, &mut i, &mut t, 1);
    let far = OffboardTarget::PositionNed([200.0, 0.0, -10.0]);
    let r = k.request_guided_from(AuthoritySource::GcsCommand, far, t);
    assert_eq!(
        r,
        Err(ModeRequestError::Denied(DenyReason::PilotSticksActive))
    );
    assert!(k.mode_mgr.guided_pose_se3().translation().raw[0] < 100.0);
}

#[test]
fn guided_entry_needs_a_healthy_position_estimate() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, DT);
    let mut i = armed_input();
    i.position_healthy = false; // board gate: no GNSS fix
    let mut t = 1_000_000;
    run(&mut k, &mut i, &mut t, 20);
    let target = OffboardTarget::PositionNed([1.0, 0.0, -5.0]);
    let r = k.request_guided_from(AuthoritySource::GcsCommand, target, t);
    assert_eq!(r, Err(ModeRequestError::PrerequisitesNotMet));
    assert_eq!(k.mode_mgr.mode(), FlightMode::Stabilize);
}
