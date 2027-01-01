use super::ScenarioMetrics;
use rp_bus::{RcInput, TimestampUs as T, VehicleState};
use rp_flight_core::{
    AdvancedFailsafeArbiter,
    ArbitrationDecision::{Denied, Granted},
    AuthoritySource::*,
    ControlAuthorityArbiter, DenyReason, FailsafeInputs, FailsafeSource, FlightModeManager,
    LeaseState, RtlPhase, PILOT_OVERRIDE_LOCKOUT_US, POSITION_LEASE_US,
};
use rp_math::{Quat, Vec3};
use rp_params::CoreParams;
use rp_vehicles::{FlightMode::*, VehicleClass::QuadCopter};

#[test]
fn script_to_pilot_to_rtl() {
    let mut a = ControlAuthorityArbiter::default();
    let mut fs = AdvancedFailsafeArbiter::default();
    let mut modes = FlightModeManager::new(Stabilize);
    let params = CoreParams::default();
    let mut s = VehicleState {
        att_b2n: Quat::identity(),
        attitude_healthy: true,
        position_healthy: true,
        pos_ned: Vec3::new(20., 0., -15.),
        ..Default::default()
    };
    modes.set_home_from_state(&VehicleState::default(), 0, 0, 0.);
    modes.set_armed(true);
    assert_eq!(a.submit_mode_request(GcsCommand, Guided, T(0)), Granted);
    assert!(modes.set_mode(Guided, &s));
    assert_eq!(a.submit_offboard_command(WasmScript, 0, T(0)), Granted);
    let end = POSITION_LEASE_US;
    assert_eq!(a.lease_holder(T(end)), Some(WasmScript));
    let expired = a.poll_tick(T(end + 1), false, false, false, false);
    assert_eq!(expired.lease.unwrap().state, LeaseState::Expired);
    assert_eq!(expired.active_source, Some(GcsCommand));
    assert_eq!(
        a.submit_offboard_command(CompanionOffboard, 0, T(end + 2)),
        Granted
    );
    let mut rc = RcInput {
        roll: 0.35,
        ..Default::default()
    };
    let takeover = a.poll_tick(T(end + 3), a.pilot_sticks_active(&rc), false, false, false);
    assert_eq!(takeover.active_source, Some(PilotRc));
    assert_eq!(takeover.lease.unwrap().state, LeaseState::Revoked);
    rc.roll = 0.;
    let resume = end + 4;
    a.poll_tick(T(resume), false, false, false, false);
    assert_eq!(a.submit_mode_request(PilotRc, Guided, T(resume)), Granted);
    let free = resume + PILOT_OVERRIDE_LOCKOUT_US;
    assert_eq!(
        a.submit_offboard_command(CompanionOffboard, 0, T(free - 1)),
        Denied(DenyReason::PilotLockout)
    );
    assert_eq!(
        a.submit_offboard_command(CompanionOffboard, 0, T(free)),
        Granted
    );

    let mut entries = 0;
    let mut cruise_ticks = 0;
    let mut latency = 0;
    let mut cleared = 0;
    let mut disarmed_ms = 0;
    // Replay a return along the north axis, followed by descent at 1 m/s.
    // RC recovers in flight. The arbiter latches RTL until disarmed.
    let mut armed = true;
    for k in 1..=15000_u32 {
        let now = T(free + u64::from(k) * 2000);
        rc.timestamp = now;
        rc.failsafe = k <= 1500;
        s.timestamp = now;
        let time = k as f32 * 0.002;
        s.pos_ned = Vec3::new(
            (20. - 4. * (time - 1.).max(0.)).max(0.),
            0.,
            -(15. - (time - 6.).max(0.)).max(0.),
        );
        s.vel_ned = Vec3::new(
            if (1.0..6.).contains(&time) { -4. } else { 0. },
            0.,
            if (6.0..21.).contains(&time) { 1. } else { 0. },
        );
        let d = fs.evaluate(
            0.002,
            FailsafeInputs {
                armed,
                rc_lost: rc.failsafe,
                position_healthy: true,
                landed: !armed,
                ..Default::default()
            },
        );
        let snap = a.poll_tick(now, false, d.active, false, false);
        if entries > 0 && armed {
            assert!(d.active);
        }
        if d.active {
            assert_eq!(d.source, FailsafeSource::RcLink);
            assert_eq!(snap.active_source, Some(Failsafe));
            if modes.mode() != Rtl {
                assert_eq!(a.submit_mode_request(Failsafe, Rtl, now), Granted);
                entries += 1;
                latency = k * 2;
            }
        }
        if k == 1600 {
            assert_eq!(
                a.submit_mode_request(PilotRc, Loiter, now),
                Denied(DenyReason::FailsafeActive)
            );
        }
        let prev = modes.rtl_phase();
        modes.apply_failsafe_action(d.action, &s, QuadCopter);
        if prev != RtlPhase::Climb {
            assert_eq!(modes.rtl_phase(), prev);
        }
        let sp = modes.update(0.002, QuadCopter, &rc, &s, &params, d.action);
        assert!(sp.target_att.is_finite() && sp.collective_thrust.is_finite());
        if d.active {
            assert_eq!(modes.mode(), Rtl);
            if modes.rtl_phase() == RtlPhase::Cruise {
                cruise_ticks += 1;
            }
            if prev == RtlPhase::DescendLand {
                assert!(matches!(
                    modes.rtl_phase(),
                    RtlPhase::DescendLand | RtlPhase::Complete
                ));
            }
        }
        if modes.take_auto_disarm_request() {
            assert_eq!(modes.rtl_phase(), RtlPhase::Complete);
            assert_eq!(s.pos_ned.z(), 0.);
            modes.set_armed(false);
            armed = false;
            disarmed_ms = k * 2;
        }
        if !armed && !d.active {
            assert_eq!(a.submit_mode_request(PilotRc, Stabilize, now), Granted);
            assert!(modes.set_mode(Stabilize, &s));
            assert_eq!(
                a.poll_tick(now, false, false, false, false).active_source,
                Some(PilotRc)
            );
            assert_eq!(a.lease_holder(now), None);
            cleared = k * 2;
            break;
        }
    }
    let m = ScenarioMetrics {
        failover_latency_ms: Some(latency),
        final_mode: Some(modes.mode()),
        passed: entries == 1
            && (500..=502).contains(&latency)
            && cruise_ticks > 2000
            // Recovery time accrues from link restoration, even while armed.
            && disarmed_ms >= 3000 + 2000
            && cleared == disarmed_ms + 2
            && modes.mode() == Stabilize,
        ..Default::default()
    };
    println!(
        "authority {m:?} entries={entries} cruise_ticks={cruise_ticks} disarmed_ms={disarmed_ms} recovered_ms={cleared}"
    );
    assert!(m.passed);
}
