//! Slow loop kernel: tick input/output records, state and the per tick pipeline.

use super::ekf_lanes::EkfLanes;
use super::slow_authority::SetpointRouting;
use super::slow_sensors::{AuxObservations, SensorDelays};
use crate::state::*;
use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_control::FftPeakTracker;
use rp_drivers::ms5611::Ms5611Prom;
use rp_estimator::{EskfConfig, LaneResetEvent};
use rp_flight_core::{
    AdvancedFailsafeArbiter, AuthorityConfig, AuthoritySource, ControlAuthorityArbiter,
    FailsafeAction, FailsafeInputs, FlightModeManager,
};
use rp_math::Vec3;
use rp_params::{CoreParams, ParamGenerations};
use rp_vehicles::FlightMode;

#[derive(Copy, Clone, Debug)]
pub struct SlowLoopInput {
    pub timestamp_us: u64,
    pub pkt: ImuDecimPacket,
    pub baro_prom: Ms5611Prom,
    pub baro_ok: bool,
    pub ext_mag: ExtMagSample,
    pub gnss: GnssSnapshot,
    pub ctrl: RtControlInput,
    pub power: PowerReadings,
    pub p2_exec_us: u32,
    pub gcs_lost: bool,
    pub crash_detected: bool,
    pub position_healthy: bool,
    pub baro2_pressure_pa: Option<f32>,
    pub baro2_temp_c: f32,
}
impl Default for SlowLoopInput {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            pkt: ImuDecimPacket::default(),
            baro_prom: Ms5611Prom { raw: [0; 8] },
            baro_ok: false,
            ext_mag: ExtMagSample::default(),
            gnss: GnssSnapshot::default(),
            ctrl: RtControlInput::default(),
            power: PowerReadings::zeroed(),
            p2_exec_us: 0,
            gcs_lost: false,
            crash_detected: false,
            position_healthy: false,
            baro2_pressure_pa: None,
            baro2_temp_c: 25.0,
        }
    }
}
#[derive(Copy, Clone, Debug)]
pub struct SlowLoopOutput {
    pub raw_mag_for_cal: Option<([f32; 3], u64)>,
    pub anchor: EskfToP1Anchor,
    pub snapshot: RtSnapshot,
    pub auto_disarm_requested: bool,
    pub status_events: [Option<(u8, &'static str)>; 4],
    pub blackbox_sample: Option<BlackboxSample>,
    /// EKF3 lane whose state is published this tick (same as `snapshot.active_ekf_lane`).
    pub active_ekf_lane: u8,
    /// Total EKF3 primary lane switches since boot.
    pub ekf_lane_switches: u32,
    /// Lane switch reset deltas, reported once on the tick the switch happened.
    pub lane_reset: Option<LaneResetEvent>,
    /// Source holding control authority after this tick's arbitration.
    pub authority_source: Option<AuthoritySource>,
    /// Source whose Guided setpoint is being flown; `None` once it was discarded.
    pub setpoint_owner: Option<AuthoritySource>,
    /// A setpoint was discarded this tick because its owner lost authority.
    pub setpoint_discarded: bool,
}
impl Default for SlowLoopOutput {
    fn default() -> Self {
        Self {
            raw_mag_for_cal: None,
            anchor: EskfToP1Anchor::initial(),
            snapshot: RtSnapshot::default(),
            auto_disarm_requested: false,
            status_events: [None; 4],
            blackbox_sample: None,
            active_ekf_lane: 0,
            ekf_lane_switches: 0,
            lane_reset: None,
            authority_source: None,
            setpoint_owner: None,
            setpoint_discarded: false,
        }
    }
}
pub struct SlowLoopKernel {
    /// One delayed-fusion 24 state EKF3 lane per physical IMU.
    pub eskf: EkfLanes,
    pub fft_tracker: FftPeakTracker,
    pub mode_mgr: FlightModeManager,
    pub failsafe: AdvancedFailsafeArbiter,
    /// Single owner of mode and setpoint authority (e-stop > safety > failsafe > pilot > GCS
    /// > companion > script).
    pub authority: ControlAuthorityArbiter,
    pub delays: SensorDelays,
    pub params: CoreParams,
    /// Parameter group generations applied by the last `apply_params_with_generations`.
    pub param_gens: ParamGenerations,
    pub p2_dt_s: f32,
    pub p2_count: u32,
    pub cal_data: rp_estimator::SensorCalibrationData,
    pub vehicle_class: rp_vehicles::VehicleClass,
    pub baro_alt_ref_m: Option<f32>,
    pub baro_pressure_pa: f32,
    pub baro_temp_c: f32,
    pub mag_mgauss: [i16; 3],
    pub mag_any_ok: bool,
    pub last_ext_mag_ts: u64,
    pub last_gnss_ts: u64,
    pub last_fft_peak_hz: f32,
    pub notch_target_hz: f32,
    pub prev_armed: bool,
    /// Time of the latest tick; used for requests submitted between ticks.
    pub now_us: u64,
    pub(super) aux: AuxObservations,
    pub(super) routing: SetpointRouting,
    pub(super) authority_source: Option<AuthoritySource>,
}
impl core::fmt::Debug for SlowLoopKernel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlowLoopKernel")
            .field("p2_count", &self.p2_count)
            .field("active_lane", &self.eskf.active_lane())
            .finish()
    }
}
impl SlowLoopKernel {
    pub fn new(p: &CoreParams, dt: f32) -> Self {
        let mut eskf = EkfLanes::new(EskfConfig::default());
        eskf.set_extended_enabled(p.ek3_enable);
        let initial = FlightMode::Stabilize;
        let mut authority = ControlAuthorityArbiter::new(AuthorityConfig::default());
        // The boot mode is a system choice; seed it so leases can be granted once a
        // human selects a Guided style mode.
        let _ = authority.submit_mode_request(AuthoritySource::GcsCommand, initial, TimestampUs(0));
        Self {
            eskf,
            fft_tracker: FftPeakTracker::new(500.0, 20.0, 240.0),
            mode_mgr: FlightModeManager::new(initial),
            failsafe: AdvancedFailsafeArbiter::default(),
            authority,
            delays: SensorDelays::default(),
            params: *p,
            param_gens: ParamGenerations::new(),
            p2_dt_s: dt,
            p2_count: 0,
            cal_data: cal_data_from_params(p),
            vehicle_class: rp_vehicles::VehicleClass::QuadCopter,
            baro_alt_ref_m: None,
            baro_pressure_pa: 101325.0,
            baro_temp_c: 25.0,
            mag_mgauss: [0; 3],
            mag_any_ok: false,
            last_ext_mag_ts: 0,
            last_gnss_ts: 0,
            last_fft_peak_hz: 0.0,
            notch_target_hz: p.ins_hntch_freq_hz,
            prev_armed: false,
            now_us: 0,
            aux: AuxObservations::default(),
            routing: SetpointRouting::new(initial),
            authority_source: Some(AuthoritySource::GcsCommand),
        }
    }
    pub fn eskf(&self) -> &EkfLanes {
        &self.eskf
    }
    pub fn active_lane(&self) -> u8 {
        self.eskf.active_lane()
    }
    pub fn lane_switch_count(&self) -> u32 {
        self.eskf.switch_count()
    }
    pub fn last_lane_reset(&self) -> Option<LaneResetEvent> {
        self.eskf.last_reset_event()
    }
    pub fn authority_source(&self) -> Option<AuthoritySource> {
        self.authority_source
    }
    /// Source whose Guided setpoint is currently flown.
    pub fn setpoint_owner(&self) -> Option<AuthoritySource> {
        self.routing.owner
    }
    /// Guided setpoints dropped because their owner lost authority.
    pub fn setpoints_discarded(&self) -> u32 {
        self.routing.discarded
    }

    pub fn step(&mut self, i: &SlowLoopInput) -> SlowLoopOutput {
        self.p2_count += 1;
        let pkt = i.pkt;
        let now = TimestampUs(pkt.timestamp_us.max(i.timestamp_us));
        self.now_us = now.0;
        self.routing.position_gate = i.position_healthy;
        let mut o = SlowLoopOutput::default();
        if self.p2_count == 1 {
            o.status_events[0] = Some((
                6,
                if self.params.ek3_enable {
                    "EKF3 24-state P2 active"
                } else {
                    "EKF3 extension disabled by EK3_ENABLE"
                },
            ));
        }
        let mut state = self.propagate_imu(i, &pkt);
        if let Some(ev) = self.eskf.take_reset_event() {
            o.lane_reset = Some(ev);
            o.status_events[1] = Some((4, lane_switch_banner(ev.to_lane)));
        }
        self.fuse_baro(i, &pkt, &mut state);
        let raw_mag_for_cal = self.fuse_mag(i, &pkt, &mut state);
        self.fuse_gnss(i, &mut state);
        self.fuse_aux(i, &mut state);
        if let Some(p) = self.fft_tracker.push_sample(pkt.fft_sample_x) {
            self.last_fft_peak_hz = p;
            self.notch_target_hz = p;
        }
        self.route_pilot_switch(i, now);
        self.sync_external_mode(now);
        self.apply_pending_setpoints(now);
        let (action, auto) = self.evaluate_failsafe(i, &pkt, &state, now);
        if self.poll_authority(i, &pkt, action, &state, now) {
            o.setpoint_discarded = true;
            o.status_events[2] = Some((4, "Guided setpoint authority lost: holding"));
        }
        let sp = self.mode_mgr.update(
            self.p2_dt_s,
            self.vehicle_class,
            &i.ctrl.rc,
            &state,
            &self.params,
            action,
        );
        let mask = self.prearm_mask(i, &pkt, &state);
        o.anchor = EskfToP1Anchor {
            seq: self.p2_count,
            att_b2n: state.att_b2n,
            gyro_bias: self.eskf.gyro_bias(),
            pos_ned: state.pos_ned,
            vel_ned: state.vel_ned,
            attitude_healthy: state.attitude_healthy,
            position_healthy: state.position_healthy,
            setpoint: sp,
            failsafe_action: action,
            notch_target_hz: self.notch_target_hz,
            baro_ok: self.eskf.baro_initialized(),
            mag_ok: self.eskf.mag_initialized(),
            mode: self.mode_mgr.mode(),
            active_ekf_lane: state.active_ekf_lane,
        };
        o.snapshot = self.build_snapshot(i, &pkt, &state, &sp, mask);
        if self.p2_count % 10 == 1 {
            o.blackbox_sample = Some(self.build_blackbox(&pkt, &state));
        }
        o.raw_mag_for_cal = raw_mag_for_cal;
        o.auto_disarm_requested = auto;
        o.active_ekf_lane = self.eskf.active_lane();
        o.ekf_lane_switches = self.eskf.switch_count();
        o.authority_source = self.authority_source;
        o.setpoint_owner = self.routing.owner;
        o
    }

    /// Per IMU lanes when the fast loop supplied them, else the legacy voted sample
    /// broadcast to every lane.
    fn propagate_imu(&mut self, i: &SlowLoopInput, pkt: &ImuDecimPacket) -> VehicleState {
        let dt = if pkt.dt_s.is_finite() && pkt.dt_s > 0.0 {
            pkt.dt_s
        } else {
            self.p2_dt_s
        };
        let mut state = if pkt.imu_lanes.iter().any(Option::is_some) {
            self.eskf.update_imu_lanes(&pkt.imu_lanes, dt)
        } else {
            let filt = ImuFiltered {
                sample_time: TimestampUs(pkt.timestamp_us.max(i.timestamp_us)),
                gyro: Vec3::new(pkt.avg_gyro[0], pkt.avg_gyro[1], pkt.avg_gyro[2]),
                accel: Vec3::new(pkt.avg_accel[0], pkt.avg_accel[1], pkt.avg_accel[2]),
                delta_angle_rad: pkt.avg_gyro.map(|v| v * pkt.dt_s),
                delta_vel_mps: pkt.avg_accel.map(|v| v * pkt.dt_s),
                delta_dt_s: pkt.dt_s,
                healthy: pkt.imu_healthy,
            };
            self.eskf.update_imu(&filt, pkt.dt_s)
        };
        state.position_healthy = state.position_healthy && i.position_healthy;
        state
    }

    /// Runs the failsafe arbiter and applies its action to the mode manager; a mode it
    /// forces is recorded with the authority arbiter as `Failsafe`.
    /// Returns the action and whether an automatic disarm was requested.
    fn evaluate_failsafe(
        &mut self,
        i: &SlowLoopInput,
        pkt: &ImuDecimPacket,
        state: &VehicleState,
        now: TimestampUs,
    ) -> (FailsafeAction, bool) {
        let fs = self.failsafe.evaluate(
            self.p2_dt_s,
            FailsafeInputs {
                emergency_stop: i.ctrl.emergency_stop,
                crash_detected: i.crash_detected,
                rc_lost: i.ctrl.rc.failsafe,
                gcs_lost: i.gcs_lost,
                // Only a mode that flies on the position estimate loses anything without it;
                // Stabilize / AltHold / Acro without GNSS is normal manual flight.
                gps_unhealthy: !state.position_healthy && self.mode_mgr.mode().requires_position(),
                ekf_unhealthy: !state.attitude_healthy,
                terrain_unhealthy: false,
                geofence_breached: self.mode_mgr.last_fence_breach().any(),
                battery_voltage_v: i.ctrl.battery.voltage_v,
                battery_remaining_pct: i.ctrl.battery.remaining_pct as f32,
                battery_healthy: i.ctrl.battery.healthy,
                landed: !pkt.armed,
                armed: pkt.armed,
                position_healthy: state.position_healthy,
            },
        );
        let action = if pkt.armed {
            fs.action
        } else {
            FailsafeAction::None
        };
        self.mode_mgr.set_armed(pkt.armed);
        if pkt.armed && !self.prev_armed {
            self.mode_mgr.reset_for_arm(state);
        }
        if pkt.armed {
            let before = self.mode_mgr.mode();
            self.mode_mgr
                .apply_failsafe_action(action, state, self.vehicle_class);
            let after = self.mode_mgr.mode();
            if after != before {
                self.record_failsafe_mode(after, now);
            }
        }
        let auto = pkt.armed && self.mode_mgr.take_auto_disarm_request();
        self.prev_armed = pkt.armed;
        (action, auto)
    }

    fn prearm_mask(&self, i: &SlowLoopInput, pkt: &ImuDecimPacket, state: &VehicleState) -> u8 {
        let mut mask = 0;
        if !state.attitude_healthy {
            mask |= PREARM_BIT_ATTITUDE;
        }
        if i.ctrl.battery.healthy && i.ctrl.battery.voltage_v < self.params.batt_low_volt {
            mask |= PREARM_BIT_BATTERY;
        }
        if i.ctrl.rc.failsafe {
            mask |= PREARM_BIT_RC_FAILSAFE;
        }
        if i.ctrl.rc.throttle > 0.08 {
            mask |= PREARM_BIT_THROTTLE;
        }
        if pkt.safety_engaged {
            mask |= PREARM_BIT_SAFETY;
        }
        if i.ctrl.emergency_stop {
            mask |= PREARM_BIT_ESTOP;
        }
        mask
    }
}

const fn lane_switch_banner(lane: u8) -> &'static str {
    match lane {
        0 => "EKF3 lane switch: IMU0 primary",
        1 => "EKF3 lane switch: IMU1 primary",
        _ => "EKF3 lane switch: IMU2 primary",
    }
}
