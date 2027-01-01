//! Slow loop control authority: routes every mode request and Guided setpoint through
//! [`ControlAuthorityArbiter`] and drops setpoints whose owner lost authority.
//!
//! Sources: the RC mode switch (`PilotRc`, read from the flight mode channel), GCS and
//! board requests (`GcsCommand`), failsafe forced modes (`Failsafe`), companion streams
//! (`CompanionOffboard`, 500 ms lease) and sandboxed scripts (`WasmScript`, 2 s lease).
//!
//! A Guided setpoint is only flown while its owner still holds authority: a leased
//! source needs a live lease, a GCS target must not be preempted by sticks, failsafe,
//! safety switch or e-stop. Otherwise the setpoint is replaced at once by a hold
//! (current position in Guided, level hover attitude in GuidedNoGps). Entering a Guided
//! mode without a fresh setpoint also holds, so an old target is never resumed.

use super::{SlowLoopInput, SlowLoopKernel};
use crate::state::{GuidedAttitudeCommand, ImuDecimPacket};
use rp_bus::{TimestampUs, VehicleState};
use rp_control::AttitudeControlMode;
use rp_flight_core::{
    accepts_external_setpoints, ArbitrationDecision, AuthoritySource, DenyReason, FailsafeAction,
};
use rp_math::{EulerRpy, Quat};
use rp_vehicles::{from_ardupilot_custom_mode, FlightMode};

/// A pending setpoint older than this when its Guided mode is entered is not resumed.
pub const SETPOINT_ENTRY_FRESH_US: u64 = 1_000_000;
/// Consecutive slow loop ticks a new RC mode switch position must hold.
const PILOT_SWITCH_DEBOUNCE: u8 = 3;

/// A Guided setpoint submitted by a non pilot source.
#[derive(Copy, Clone, Debug)]
pub enum OffboardTarget {
    /// Local NED position `[north, east, down]` in metres.
    PositionNed([f32; 3]),
    /// Full attitude and collective thrust.
    Attitude(GuidedAttitudeCommand),
}

/// Why a mode request made through the kernel was not applied.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ModeRequestError {
    Denied(DenyReason),
    /// Attitude or position estimate not healthy enough for the mode.
    PrerequisitesNotMet,
}

#[derive(Copy, Clone, Debug, Default)]
pub(super) struct SetpointRouting {
    /// Source owning the setpoint currently loaded in the mode manager.
    pub owner: Option<AuthoritySource>,
    pub stamp_us: u64,
    pub pending_pos: Option<[f32; 3]>,
    pub pending_att: Option<GuidedAttitudeCommand>,
    pub last_seen_mode: Option<FlightMode>,
    pub was_guided: bool,
    pub pilot_slot: Option<u8>,
    pub pilot_candidate: Option<u8>,
    pub pilot_stable: u8,
    pub pilot_mode: Option<FlightMode>,
    pub sticks: bool,
    pub failsafe: bool,
    pub safety: bool,
    pub estop: bool,
    pub position_gate: bool,
    pub discarded: u32,
}

impl SetpointRouting {
    pub fn new(initial: FlightMode) -> Self {
        Self {
            last_seen_mode: Some(initial),
            ..Self::default()
        }
    }

    fn blocked(&self) -> bool {
        self.sticks || self.failsafe || self.safety || self.estop
    }

    /// First active safety or pilot condition that outranks `source`.
    fn block_for(&self, source: AuthoritySource) -> Option<DenyReason> {
        let over = |by: AuthoritySource| by.outranks(source);
        if self.estop && over(AuthoritySource::EmergencyStop) {
            Some(DenyReason::EmergencyStopActive)
        } else if self.safety && over(AuthoritySource::HardwareSafety) {
            Some(DenyReason::SafetySwitchEngaged)
        } else if self.failsafe && over(AuthoritySource::Failsafe) {
            Some(DenyReason::FailsafeActive)
        } else if self.sticks && over(AuthoritySource::PilotRc) {
            Some(DenyReason::PilotSticksActive)
        } else {
            None
        }
    }
}

const fn is_guided(mode: FlightMode) -> bool {
    matches!(mode, FlightMode::Guided | FlightMode::GuidedNoGps)
}

impl SlowLoopKernel {
    /// Mode request from `source`, arbitrated before it reaches the mode manager.
    pub fn submit_mode_request_from(
        &mut self,
        source: AuthoritySource,
        mode: FlightMode,
        now_us: u64,
    ) -> Result<(), ModeRequestError> {
        let mut state = self.eskf.vehicle_state();
        state.position_healthy &= self.routing.position_gate;
        let ready = (!mode.requires_attitude() || state.attitude_healthy)
            && (!mode.requires_position() || state.position_healthy);
        if !ready {
            return Err(ModeRequestError::PrerequisitesNotMet);
        }
        let now = TimestampUs(now_us);
        if let ArbitrationDecision::Denied(r) =
            self.authority.submit_mode_request(source, mode, now)
        {
            return Err(ModeRequestError::Denied(r));
        }
        if source == AuthoritySource::PilotRc {
            self.routing.pilot_mode = Some(mode);
        }
        if !self.mode_mgr.set_mode(mode, &state) {
            return Err(ModeRequestError::PrerequisitesNotMet);
        }
        self.routing.last_seen_mode = Some(mode);
        Ok(())
    }

    /// Guided setpoint from `source`. Leased sources (companion, script) get a lease of
    /// `ttl_us` (0 = source default) that must be renewed; others need no lease but are
    /// refused while a higher priority condition is active.
    pub fn submit_offboard_target_from(
        &mut self,
        source: AuthoritySource,
        target: OffboardTarget,
        ttl_us: u64,
        now_us: u64,
    ) -> Result<(), DenyReason> {
        let now = TimestampUs(now_us);
        if source.requires_lease() {
            if let ArbitrationDecision::Denied(r) =
                self.authority.submit_offboard_command(source, ttl_us, now)
            {
                return Err(r);
            }
        } else if let Some(r) = self.routing.block_for(source) {
            return Err(r);
        }
        match target {
            OffboardTarget::PositionNed(t) => self.mode_mgr.set_guided_target_ned(t),
            OffboardTarget::Attitude(c) => self.mode_mgr.set_guided_attitude(
                c.target_att,
                c.collective_thrust,
                c.attitude_mode,
            ),
        }
        self.routing.owner = Some(source);
        self.routing.stamp_us = now_us;
        Ok(())
    }

    /// Guided setpoint from `source` together with the mode it needs, both arbitrated.
    ///
    /// A position target needs `Guided`, an attitude target any Guided mode (it enters
    /// `GuidedNoGps` from elsewhere). The mode is requested as `source`, so a companion or
    /// script can never leave a mode a pilot or GCS selected unless that mode already hands
    /// control down (Guided / Auto), and nobody overrides sticks, failsafe, safety or e-stop.
    /// Nothing is loaded into the mode manager when either step is refused.
    pub fn request_guided_from(
        &mut self,
        source: AuthoritySource,
        target: OffboardTarget,
        now_us: u64,
    ) -> Result<(), ModeRequestError> {
        let mode = self.mode_mgr.mode();
        let (ok, want) = match target {
            OffboardTarget::PositionNed(_) => (mode == FlightMode::Guided, FlightMode::Guided),
            OffboardTarget::Attitude(_) => (is_guided(mode), FlightMode::GuidedNoGps),
        };
        if !ok {
            self.submit_mode_request_from(source, want, now_us)?;
        }
        self.submit_offboard_target_from(source, target, 0, now_us)
            .map_err(ModeRequestError::Denied)
    }

    /// Untagged board or GCS mode request, arbitrated as `GcsCommand` and applied now.
    /// A request the arbiter or the mode prerequisites refuse is dropped.
    pub fn request_mode_switch(&mut self, m: FlightMode) {
        let _ = self.submit_mode_request_from(AuthoritySource::GcsCommand, m, self.now_us);
    }

    /// Board path for GCS and script position targets, applied at the next tick as a
    /// `GcsCommand` setpoint: no lease, flown until sticks, failsafe, safety or e-stop.
    pub fn set_guided_target_ned(&mut self, t: [f32; 3]) {
        self.routing.pending_pos = Some(t);
    }

    /// Board path for streamed attitude targets, applied at the next tick with a
    /// `CompanionOffboard` lease (500 ms) that each new command renews.
    pub fn set_guided_attitude(&mut self, c: GuidedAttitudeCommand) {
        self.routing.pending_att = Some(c);
    }

    /// Reads the RC flight mode channel and records switch changes as `PilotRc`, using
    /// the same slot decoding as the board RC task, which applies the mode itself. Moving
    /// the switch into Guided / Auto is what re-enables leases after a stick takeover.
    pub(super) fn route_pilot_switch(&mut self, i: &SlowLoopInput, now: TimestampUs) {
        if i.ctrl.rc.failsafe {
            return;
        }
        let idx = (self.params.fltmode_ch.clamp(5, 16) - 1) as usize;
        let mut pwm = i.ctrl.rc_channels_us[idx];
        if !(800..=2200).contains(&pwm) {
            return;
        }
        if self.params.rc_rev.get(idx).is_some_and(|&r| r != 0) {
            pwm = 3000 - pwm;
        }
        let slot = crate::rc::fltmode_slot(pwm);
        let r = &mut self.routing;
        if r.pilot_slot == Some(slot) {
            r.pilot_candidate = None;
            return;
        }
        if r.pilot_candidate == Some(slot) {
            r.pilot_stable = r.pilot_stable.saturating_add(1);
        } else {
            r.pilot_candidate = Some(slot);
            r.pilot_stable = 1;
        }
        if r.pilot_stable < PILOT_SWITCH_DEBOUNCE {
            return;
        }
        r.pilot_slot = Some(slot);
        r.pilot_candidate = None;
        let custom = self.params.fltmode[slot as usize] as u32;
        if let Some(mode) = from_ardupilot_custom_mode(self.vehicle_class, custom) {
            self.routing.pilot_mode = Some(mode);
            let _ = self
                .authority
                .submit_mode_request(AuthoritySource::PilotRc, mode, now);
        }
    }

    /// Records mode changes the board made directly on `mode_mgr`. They are kept (the
    /// board already acted) and attributed to the RC switch when it selected that mode,
    /// otherwise to `GcsCommand`.
    pub(super) fn sync_external_mode(&mut self, now: TimestampUs) {
        let mode = self.mode_mgr.mode();
        if self.routing.last_seen_mode == Some(mode) {
            return;
        }
        self.routing.last_seen_mode = Some(mode);
        if self.routing.pilot_mode != Some(mode) {
            let _ = self
                .authority
                .submit_mode_request(AuthoritySource::GcsCommand, mode, now);
        }
    }

    /// Applies the setpoints queued by the board since the last tick.
    pub(super) fn apply_pending_setpoints(&mut self, now: TimestampUs) {
        if let Some(t) = self.routing.pending_pos.take() {
            let target = OffboardTarget::PositionNed(t);
            let _ = self.submit_offboard_target_from(AuthoritySource::GcsCommand, target, 0, now.0);
        }
        if let Some(c) = self.routing.pending_att.take() {
            let src = AuthoritySource::CompanionOffboard;
            let _ = self.submit_offboard_target_from(src, OffboardTarget::Attitude(c), 0, now.0);
        }
    }

    /// Records a mode forced by the failsafe arbiter.
    pub(super) fn record_failsafe_mode(&mut self, mode: FlightMode, now: TimestampUs) {
        let _ = self
            .authority
            .submit_mode_request(AuthoritySource::Failsafe, mode, now);
        self.routing.last_seen_mode = Some(mode);
    }

    /// Per tick arbitration. Returns `true` when an owned setpoint was discarded.
    pub(super) fn poll_authority(
        &mut self,
        i: &SlowLoopInput,
        pkt: &ImuDecimPacket,
        action: FailsafeAction,
        state: &VehicleState,
        now: TimestampUs,
    ) -> bool {
        let was_blocked = self.routing.blocked();
        let sticks = self.authority.pilot_sticks_active(&i.ctrl.rc);
        let failsafe = matches!(
            action,
            FailsafeAction::ReturnToLaunch
                | FailsafeAction::LandImmediately
                | FailsafeAction::DisarmKill
        );
        let (safety, estop) = (pkt.safety_engaged, i.ctrl.emergency_stop);
        let snap = self
            .authority
            .poll_tick(now, sticks, failsafe, safety, estop);
        let r = &mut self.routing;
        (r.sticks, r.failsafe, r.safety, r.estop) = (sticks, failsafe, safety, estop);
        r.position_gate = i.position_healthy;
        self.authority_source = snap.active_source;
        let mode = self.mode_mgr.mode();
        if was_blocked && !self.routing.blocked() && snap.mode != Some(mode) {
            // A mode recorded while blocked was refused; record it again now.
            let _ = self
                .authority
                .submit_mode_request(AuthoritySource::GcsCommand, mode, now);
        }
        let guided = is_guided(mode);
        let entering = guided && !self.routing.was_guided;
        self.routing.was_guided = guided;
        let owner_ok = match self.routing.owner {
            None => !entering,
            Some(src) => {
                let authorised = if src.requires_lease() {
                    self.authority.lease_holder(now) == Some(src)
                } else {
                    self.routing.block_for(src).is_none()
                };
                let fresh = !entering
                    || now.0.saturating_sub(self.routing.stamp_us) <= SETPOINT_ENTRY_FRESH_US;
                authorised && fresh && accepts_external_setpoints(mode)
            }
        };
        if owner_ok {
            return false;
        }
        let had_owner = self.routing.owner.take().is_some();
        if guided {
            self.hold_guided(mode, state);
        }
        if had_owner {
            self.routing.discarded = self.routing.discarded.saturating_add(1);
        }
        had_owner && guided
    }

    /// Replaces any Guided setpoint with a hold at the current state.
    fn hold_guided(&mut self, mode: FlightMode, state: &VehicleState) {
        if mode == FlightMode::GuidedNoGps {
            let yaw = state.att_b2n.to_euler().yaw;
            let level = Quat::from_euler(EulerRpy {
                roll: 0.0,
                pitch: 0.0,
                yaw,
            });
            let thrust = self.params.mot_thst_hover.clamp(0.0, 1.0);
            self.mode_mgr.set_guided_attitude(
                level,
                thrust,
                AttitudeControlMode::TiltPrioritizedSo3,
            );
        } else {
            self.mode_mgr.set_guided_target_ned(state.pos_ned.raw);
        }
    }
}
