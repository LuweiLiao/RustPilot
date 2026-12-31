//! Slow loop kernel: tick input/output records, state, navigation commands and the per tick pipeline.

use crate::state::*;
use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_control::FftPeakTracker;
use rp_drivers::ms5611::Ms5611Prom;
use rp_estimator::{Eskf3Core, EskfConfig, StateEstimator};
use rp_flight_core::{AdvancedFailsafeArbiter, FailsafeAction, FailsafeInputs, FlightModeManager};
use rp_math::Vec3;
use rp_params::CoreParams;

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
        }
    }
}
pub struct SlowLoopKernel {
    pub eskf: Eskf3Core,
    pub fft_tracker: FftPeakTracker,
    pub mode_mgr: FlightModeManager,
    pub failsafe: AdvancedFailsafeArbiter,
    pub params: CoreParams,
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
}
impl core::fmt::Debug for SlowLoopKernel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlowLoopKernel")
            .field("p2_count", &self.p2_count)
            .finish()
    }
}
impl SlowLoopKernel {
    pub fn new(p: &CoreParams, dt: f32) -> Self {
        Self {
            eskf: Eskf3Core::new(EskfConfig::default()),
            fft_tracker: FftPeakTracker::new(500.0, 20.0, 240.0),
            mode_mgr: FlightModeManager::new(rp_vehicles::FlightMode::Stabilize),
            failsafe: AdvancedFailsafeArbiter::default(),
            params: *p,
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
        }
    }
    pub fn apply_params(&mut self, p: &CoreParams) {
        if p.frame_class != self.params.frame_class {
            self.vehicle_class = rp_vehicles::VehicleClass::from_frame_class(p.frame_class);
        }
        self.params = *p;
        self.cal_data = cal_data_from_params(p);
        self.failsafe.apply_params(p);
        self.mode_mgr.apply_params(p);
        self.eskf.set_extended_enabled(p.ek3_enable);
    }
    pub fn zero_baro(&mut self) {
        self.baro_alt_ref_m = None;
    }
    pub fn clear_mission(&mut self) {
        self.mode_mgr.mission.clear();
    }
    pub fn set_mission_item(&mut self, item: rp_flight_core::MissionItem) {
        let _ = self.mode_mgr.mission.set_item(item);
    }
    pub fn set_home(&mut self, lat: i32, lon: i32, alt: f32) {
        let s = self.eskf.vehicle_state();
        self.mode_mgr.set_home_from_state(&s, lat, lon, alt);
    }
    pub fn set_guided_target_ned(&mut self, t: [f32; 3]) {
        self.mode_mgr.set_guided_target_ned(t);
    }
    pub fn set_guided_attitude(&mut self, c: GuidedAttitudeCommand) {
        self.mode_mgr
            .set_guided_attitude(c.target_att, c.collective_thrust, c.attitude_mode);
    }
    pub fn update_obstacle_sector(&mut self, n: usize, d: f32) {
        let _ = self.mode_mgr.update_obstacle_sector(n, d);
    }
    pub fn update_landing_target(&mut self, x: rp_flight_core::LandingTargetObservation) {
        self.mode_mgr.update_landing_target(x);
    }
    pub fn update_adsb_target(&mut self, x: rp_flight_core::TrafficTarget) {
        self.mode_mgr.update_adsb_target(x);
    }
    pub fn request_mode_switch(&mut self, m: rp_vehicles::FlightMode) {
        let s = self.eskf.vehicle_state();
        let _ = self.mode_mgr.set_mode(m, &s);
    }
    pub fn step(&mut self, i: &SlowLoopInput) -> SlowLoopOutput {
        self.p2_count += 1;
        let pkt = i.pkt;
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
        self.fuse_baro(i, &pkt, &mut state);
        let raw_mag_for_cal = self.fuse_mag(i, &pkt, &mut state);
        self.fuse_gnss(i, &mut state);
        if let Some(p) = self.fft_tracker.push_sample(pkt.fft_sample_x) {
            self.last_fft_peak_hz = p;
            self.notch_target_hz = p;
        }
        let (action, auto) = self.evaluate_failsafe(i, &pkt, &state);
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
        };
        o.snapshot = self.build_snapshot(i, &pkt, &state, &sp, mask);
        if self.p2_count % 10 == 1 {
            o.blackbox_sample = Some(self.build_blackbox(&pkt, &state));
        }
        o.raw_mag_for_cal = raw_mag_for_cal;
        o.auto_disarm_requested = auto;
        o
    }

    fn propagate_imu(&mut self, i: &SlowLoopInput, pkt: &ImuDecimPacket) -> VehicleState {
        let ts = TimestampUs(pkt.timestamp_us.max(i.timestamp_us));
        let filt = ImuFiltered {
            sample_time: ts,
            gyro: Vec3::new(pkt.avg_gyro[0], pkt.avg_gyro[1], pkt.avg_gyro[2]),
            accel: Vec3::new(pkt.avg_accel[0], pkt.avg_accel[1], pkt.avg_accel[2]),
            delta_angle_rad: pkt.avg_gyro.map(|v| v * pkt.dt_s),
            delta_vel_mps: pkt.avg_accel.map(|v| v * pkt.dt_s),
            delta_dt_s: pkt.dt_s,
            healthy: pkt.imu_healthy,
        };
        let mut state = self.eskf.update_imu(&filt, pkt.dt_s);
        state.position_healthy = state.position_healthy && i.position_healthy;
        state
    }

    /// Runs the failsafe arbiter and applies its action to the mode manager.
    /// Returns the action and whether an automatic disarm was requested.
    fn evaluate_failsafe(
        &mut self,
        i: &SlowLoopInput,
        pkt: &ImuDecimPacket,
        state: &VehicleState,
    ) -> (FailsafeAction, bool) {
        let fs = self.failsafe.evaluate(
            self.p2_dt_s,
            FailsafeInputs {
                emergency_stop: i.ctrl.emergency_stop,
                crash_detected: i.crash_detected,
                rc_lost: i.ctrl.rc.failsafe,
                gcs_lost: i.gcs_lost,
                gps_unhealthy: !state.position_healthy,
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
            self.mode_mgr
                .apply_failsafe_action(action, state, self.vehicle_class);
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
