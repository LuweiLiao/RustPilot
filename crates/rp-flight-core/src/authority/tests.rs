use super::ArbitrationDecision::{Denied, Granted};
use super::AuthoritySource::{
    CompanionOffboard as Offboard, EmergencyStop, Failsafe, GcsCommand as Gcs, HardwareSafety,
    PilotRc as Pilot, WasmScript as Script,
};
use super::*;
use rp_bus::{RcInput, TimestampUs};
use rp_vehicles::FlightMode::{Auto, Guided, Loiter, Rtl, Stabilize};

const fn t(us: u64) -> TimestampUs {
    TimestampUs(us)
}

fn guided() -> ControlAuthorityArbiter {
    let mut a = ControlAuthorityArbiter::default();
    assert_eq!(a.submit_mode_request(Gcs, Guided, t(0)), Granted);
    a
}

fn tick(a: &mut ControlAuthorityArbiter, now: u64) -> AuthoritySnapshot {
    a.poll_tick(t(now), false, false, false, false)
}

#[test]
fn priority_order_is_strict() {
    let order = [
        EmergencyStop,
        HardwareSafety,
        Failsafe,
        Pilot,
        Gcs,
        Offboard,
        Script,
    ];
    for (i, hi) in order.iter().enumerate() {
        assert!(!hi.outranks(*hi));
        for lo in &order[i + 1..] {
            assert!(hi.outranks(*lo) && !lo.outranks(*hi));
        }
    }
}

#[test]
fn script_cannot_preempt_pilot_or_failsafe() {
    let mut a = ControlAuthorityArbiter::default();
    assert_eq!(a.submit_mode_request(Pilot, Stabilize, t(0)), Granted);
    let held = Denied(DenyReason::PilotModeHeld);
    assert_eq!(a.submit_offboard_command(Script, 0, t(10_000_000)), held);
    assert_eq!(a.submit_mode_request(Script, Guided, t(10_000_000)), held);
    assert_eq!(a.submit_mode_request(Gcs, Auto, t(10_000_000)), held);

    let mut a = guided();
    a.poll_tick(t(1), false, true, false, false);
    let fs = Denied(DenyReason::FailsafeActive);
    assert_eq!(a.submit_offboard_command(Script, 0, t(2)), fs);
    assert_eq!(a.submit_mode_request(Script, Auto, t(2)), fs);
    assert_eq!(a.submit_mode_request(Pilot, Loiter, t(2)), fs);
    assert_eq!(a.submit_mode_request(Failsafe, Rtl, t(2)), Granted);
}

#[test]
fn leases_expire_one_microsecond_after_deadline() {
    for (source, ttl) in [
        (Offboard, ATTITUDE_RATE_LEASE_US),
        (Script, POSITION_LEASE_US),
    ] {
        let mut a = guided();
        assert_eq!(a.submit_offboard_command(source, 0, t(1_000)), Granted);
        let end = 1_000 + ttl;
        let snap = tick(&mut a, end);
        assert_eq!(snap.active_source, Some(source));
        assert_eq!(snap.lease.map(|l| l.state), Some(LeaseState::Active));
        assert_eq!(a.lease_holder(t(end + 1)), None);

        let snap = tick(&mut a, end + 1);
        assert_eq!(snap.active_source, Some(Gcs));
        assert_eq!(snap.lease.map(|l| l.state), Some(LeaseState::Expired));
        assert_eq!(
            a.audit().iter().next_back(),
            Some(&AuthorityEvent::LeaseExpired {
                source,
                at: t(end + 1)
            })
        );
    }
}

#[test]
fn renewal_extends_lease_and_ttl_is_capped() {
    let mut a = guided();
    assert_eq!(a.submit_offboard_command(Offboard, 100, t(0)), Granted);
    let recorded = a.audit().total_recorded();
    assert_eq!(a.submit_offboard_command(Offboard, 100, t(90)), Granted);
    assert_eq!(a.audit().total_recorded(), recorded);
    assert_eq!(a.lease_holder(t(190)), Some(Offboard));
    assert_eq!(a.lease_holder(t(191)), None);

    assert_eq!(
        a.submit_offboard_command(Offboard, u64::MAX, t(200)),
        Granted
    );
    assert_eq!(a.lease_holder(t(200 + MAX_LEASE_US + 1)), None);
    assert_eq!(
        a.submit_offboard_command(Gcs, 0, t(201)),
        Denied(DenyReason::NotLeasable)
    );
}

#[test]
fn stick_takeover_revokes_lease_until_cooldown_and_reentry() {
    for source in [Offboard, Script] {
        let mut a = ControlAuthorityArbiter::default();
        a.submit_mode_request(Pilot, Guided, t(0));
        let start = PILOT_OVERRIDE_LOCKOUT_US;
        assert_eq!(a.submit_offboard_command(source, 0, t(start)), Granted);
        let snap = a.poll_tick(t(start + 1), true, false, false, false);
        assert_eq!(snap.active_source, Some(Pilot));
        assert_eq!(snap.lease.map(|l| l.state), Some(LeaseState::Revoked));
        assert_eq!(
            a.submit_offboard_command(source, 0, t(start + 2)),
            Denied(DenyReason::PilotSticksActive)
        );

        // 冷却期结束但飞手没有重新切入：仍然拒绝
        let late = start + 2 * PILOT_OVERRIDE_LOCKOUT_US;
        assert!(tick(&mut a, late).automation_locked_out);
        let locked = Denied(DenyReason::PilotLockout);
        assert_eq!(a.submit_offboard_command(source, 0, t(late)), locked);
        // 重复提交同一开关位置不算重新切入
        a.submit_mode_request(Pilot, Guided, t(late));
        assert_eq!(a.submit_offboard_command(source, 0, t(late)), locked);

        // 拨出再拨回：重新切入后仍需走完冷却期
        a.submit_mode_request(Pilot, Loiter, t(late + 1));
        a.submit_mode_request(Pilot, Guided, t(late + 2));
        let free = late + 2 + PILOT_OVERRIDE_LOCKOUT_US;
        assert_eq!(a.submit_offboard_command(source, 0, t(free - 1)), locked);
        assert_eq!(a.submit_offboard_command(source, 0, t(free)), Granted);
    }
}

#[test]
fn pilot_switch_flip_revokes_lease_immediately() {
    let mut a = guided();
    assert_eq!(a.submit_offboard_command(Script, 0, t(1)), Granted);
    assert_eq!(a.submit_mode_request(Pilot, Auto, t(2)), Granted);
    assert_eq!(a.lease_holder(t(2)), None);
    assert_eq!(
        a.submit_offboard_command(Script, 0, t(3)),
        Denied(DenyReason::PilotLockout)
    );
}

#[test]
fn deadband_applies_to_roll_pitch_yaw_only() {
    let a = ControlAuthorityArbiter::default();
    let mut rc = RcInput {
        roll: 0.15,
        throttle: 1.0,
        ..Default::default()
    };
    assert!(!a.pilot_sticks_active(&rc));
    rc.yaw = -0.16;
    assert!(a.pilot_sticks_active(&rc));
    rc.failsafe = true;
    assert!(!a.pilot_sticks_active(&rc));
}

#[test]
fn estop_and_safety_switch_override_everything() {
    for (safety, estop, source, reason) in [
        (false, true, EmergencyStop, DenyReason::EmergencyStopActive),
        (true, false, HardwareSafety, DenyReason::SafetySwitchEngaged),
        (true, true, EmergencyStop, DenyReason::EmergencyStopActive),
    ] {
        let mut a = guided();
        a.submit_offboard_command(Offboard, 0, t(1));
        let snap = a.poll_tick(t(2), true, true, safety, estop);
        assert_eq!(snap.active_source, Some(source));
        assert_eq!(a.lease_holder(t(2)), None);
        for low in [Failsafe, Pilot, Gcs, Offboard, Script] {
            assert_eq!(a.submit_mode_request(low, Rtl, t(3)), Denied(reason));
        }
        assert_eq!(a.submit_offboard_command(Script, 0, t(3)), Denied(reason));
    }
}

#[test]
fn offboard_outranks_script_and_gcs_mode_change_revokes() {
    let mut a = guided();
    assert_eq!(a.submit_offboard_command(Script, 0, t(1)), Granted);
    assert_eq!(a.submit_offboard_command(Offboard, 0, t(2)), Granted);
    let higher = Denied(DenyReason::HigherPriorityLease);
    assert_eq!(a.submit_offboard_command(Script, 0, t(3)), higher);
    assert_eq!(a.submit_mode_request(Script, Auto, t(3)), higher);

    assert_eq!(a.submit_mode_request(Gcs, Loiter, t(4)), Granted);
    assert_eq!(a.lease_holder(t(4)), None);
    assert_eq!(
        a.submit_mode_request(Script, Guided, t(4)),
        Denied(DenyReason::ModeHeld)
    );
    assert_eq!(
        a.submit_offboard_command(Offboard, 0, t(5)),
        Denied(DenyReason::ModeRejectsSetpoints)
    );
    assert_eq!(
        guided().submit_mode_request(Script, Stabilize, t(1)),
        Denied(DenyReason::ManualModeRequiresHuman)
    );
}

#[test]
fn audit_records_grant_preempt_expire_in_order() {
    let mut a = guided();
    a.submit_offboard_command(Script, 100, t(1));
    a.submit_offboard_command(Offboard, 100, t(2));
    tick(&mut a, 103);
    let mut events = a.audit().iter().copied();
    let mode = AuthorityEvent::ModeGranted {
        source: Gcs,
        mode: Guided,
        at: t(0),
    };
    assert_eq!(events.next(), Some(mode));
    for expected in [
        AuthorityEvent::LeaseGranted {
            source: Script,
            at: t(1),
            expires_at: t(101),
        },
        AuthorityEvent::Preempted {
            source: Script,
            by: Offboard,
            at: t(2),
        },
        AuthorityEvent::LeaseGranted {
            source: Offboard,
            at: t(2),
            expires_at: t(102),
        },
        AuthorityEvent::LeaseExpired {
            source: Offboard,
            at: t(103),
        },
    ] {
        assert_eq!(events.next(), Some(expected));
    }
    assert_eq!(events.next(), None);
}

#[test]
fn audit_coalesces_repeated_denials() {
    let mut a = guided();
    a.poll_tick(t(1), false, true, false, false);
    for i in 0..100 {
        a.submit_offboard_command(Offboard, 0, t(2 + i));
        a.submit_offboard_command(Script, 0, t(2 + i));
    }
    assert_eq!(a.audit().len(), 3);
    assert!(matches!(
        a.audit().iter().next_back(),
        Some(AuthorityEvent::Denied {
            source: Script,
            repeats: 99,
            ..
        })
    ));
}

#[test]
fn automation_cannot_undo_failsafe_mode_after_it_clears() {
    let mut a = guided();
    a.poll_tick(t(1), false, true, false, false);
    assert_eq!(a.submit_mode_request(Failsafe, Rtl, t(2)), Granted);
    tick(&mut a, 3);
    for source in [Offboard, Script] {
        assert_eq!(
            a.submit_mode_request(source, Guided, t(4)),
            Denied(DenyReason::ModeHeld)
        );
    }
    assert_eq!(a.submit_mode_request(Gcs, Guided, t(5)), Granted);
    assert_eq!(a.submit_offboard_command(Script, 0, t(6)), Granted);
}

#[test]
fn no_lease_without_mode_and_no_authority_without_lease() {
    let mut a = ControlAuthorityArbiter::default();
    assert_eq!(
        a.submit_offboard_command(Script, 0, t(0)),
        Denied(DenyReason::ModeRejectsSetpoints)
    );
    assert_eq!(a.submit_mode_request(Script, Guided, t(1)), Granted);
    assert_eq!(tick(&mut a, 2).active_source, None);
    assert_eq!(a.submit_offboard_command(Script, 100, t(3)), Granted);
    assert_eq!(tick(&mut a, 103).active_source, Some(Script));
    assert_eq!(tick(&mut a, 104).active_source, None);
}
