//! Slow loop measurement fusion: barometer, magnetometer, GNSS and auxiliary sensors.
//!
//! Every observation is fused on the delayed horizon at the time it was measured
//! (`fuse_*_at`), so the EKF3 lanes compare it with their own historical state.

use super::{SlowLoopInput, SlowLoopKernel};
use crate::state::ImuDecimPacket;
use rp_bus::{TimestampUs, VehicleState};
use rp_math::Vec3;

/// Measurement latency of each sensor relative to the timestamp it arrives with.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SensorDelays {
    /// GNSS fixes are stamped when the UBX frame is parsed; the solution itself is older.
    pub gnss_lag_us: u64,
    /// Barometer conversion latency (MS5611 D1/D2 are stamped at the P1 tick).
    pub baro_lag_us: u64,
    /// Magnetometer latency on top of its sample timestamp.
    pub mag_lag_us: u64,
}
impl Default for SensorDelays {
    fn default() -> Self {
        Self {
            gnss_lag_us: 120_000,
            baro_lag_us: 0,
            mag_lag_us: 0,
        }
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AirspeedObservation {
    pub tas_mps: f32,
    pub variance: f32,
}
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct RangefinderObservation {
    pub range_m: f32,
    pub variance: f32,
}
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct OpticalFlowObservation {
    /// Raw line of sight rates about body X/Y (rad/s), body rotation included.
    pub flow_rad_s: [f32; 2],
    /// Gyro over the same integration window (rad/s).
    pub gyro_rad_s: [f32; 3],
    /// Height above ground; non positive lets the filter use its own estimate.
    pub height_agl_m: f32,
    pub variance: f32,
}

/// Optional observations a board may hand to the slow loop between ticks
/// with [`SlowLoopKernel::feed_aux_sensors`]. Each one is fused once.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AuxObservations {
    pub airspeed: Option<AirspeedObservation>,
    pub rangefinder: Option<RangefinderObservation>,
    pub optical_flow: Option<OpticalFlowObservation>,
}

/// Measurement time of a sample stamped `stamp_us`, `lag_us` late, never in the future.
fn obs_time(stamp_us: u64, lag_us: u64, now_us: u64) -> TimestampUs {
    let stamp = if stamp_us == 0 { now_us } else { stamp_us };
    TimestampUs(stamp.min(now_us).saturating_sub(lag_us))
}

impl SlowLoopKernel {
    /// Queues auxiliary observations for the next tick; fields left `None` keep any
    /// observation already queued.
    pub fn feed_aux_sensors(&mut self, aux: AuxObservations) {
        if aux.airspeed.is_some() {
            self.aux.airspeed = aux.airspeed;
        }
        if aux.rangefinder.is_some() {
            self.aux.rangefinder = aux.rangefinder;
        }
        if aux.optical_flow.is_some() {
            self.aux.optical_flow = aux.optical_flow;
        }
    }

    pub(super) fn fuse_baro(
        &mut self,
        i: &SlowLoopInput,
        pkt: &ImuDecimPacket,
        state: &mut VehicleState,
    ) {
        if i.baro_ok {
            if let Some((d1, d2)) = pkt.baro_raw {
                let r = i.baro_prom.compensate(d1, d2);
                if r.pressure_pa > 20000.0 && r.pressure_pa < 130000.0 {
                    self.baro_pressure_pa = r.pressure_pa;
                    self.baro_temp_c = r.temp_c;
                    let alt = rp_drivers::ms5611::pressure_to_altitude_m(r.pressure_pa, 101325.0);
                    let base = *self.baro_alt_ref_m.get_or_insert(alt);
                    let t = obs_time(pkt.timestamp_us, self.delays.baro_lag_us, self.now_us);
                    let _ = self.eskf.fuse_baro_at(t, alt - base, 0.25);
                    *state = self.fused_state(i);
                }
            }
        }
    }

    /// Returns the raw milligauss sample used this tick, for the calibration collector.
    pub(super) fn fuse_mag(
        &mut self,
        i: &SlowLoopInput,
        pkt: &ImuDecimPacket,
        state: &mut VehicleState,
    ) -> Option<([f32; 3], u64)> {
        if !(self.params.compass_enable && self.params.compass_use) {
            return None;
        }
        let decl = self.params.compass_dec_rad;
        if let Some((ut, mg)) = pkt.spi1_mag_raw {
            let cal = self.cal_data.apply_mag_ut(ut);
            let cm = self.cal_data.apply_mag_mgauss(mg);
            self.mag_mgauss = [cm[0] as i16, cm[1] as i16, cm[2] as i16];
            self.mag_any_ok = true;
            self.last_ext_mag_ts = pkt.timestamp_us;
            let t = obs_time(pkt.timestamp_us, self.delays.mag_lag_us, self.now_us);
            let _ = self.eskf.fuse_mag_at(t, cal, decl, 0.04);
            *state = self.fused_state(i);
            return Some((mg, pkt.timestamp_us));
        }
        let ext = i.ext_mag;
        if self.p2_count % 10 == 2
            && ext.timestamp_us != 0
            && ext.timestamp_us != self.last_ext_mag_ts
        {
            let raw = ext.mag_mgauss.map(f32::from);
            let cal = self.cal_data.apply_mag_ut(ext.mag_ut);
            let cm = self.cal_data.apply_mag_mgauss(raw);
            self.mag_mgauss = [cm[0] as i16, cm[1] as i16, cm[2] as i16];
            self.mag_any_ok = true;
            self.last_ext_mag_ts = ext.timestamp_us;
            let t = obs_time(ext.timestamp_us, self.delays.mag_lag_us, self.now_us);
            let _ = self.eskf.fuse_mag_at(t, cal, decl, 0.06);
            *state = self.fused_state(i);
            return Some((raw, ext.timestamp_us));
        }
        None
    }

    pub(super) fn fuse_gnss(&mut self, i: &SlowLoopInput, state: &mut VehicleState) {
        let fix = &i.gnss.fix;
        if self.p2_count % 10 != 7 || !fix.valid_fix || fix.timestamp.as_u64() == self.last_gnss_ts
        {
            return;
        }
        let Some(pos) = i.gnss.local_ned else {
            return;
        };
        self.last_gnss_ts = fix.timestamp.as_u64();
        let t = obs_time(fix.timestamp.as_u64(), self.delays.gnss_lag_us, self.now_us);
        let h = fix.h_acc_m.max(0.8);
        let s = fix.s_acc_mps.max(0.3);
        let _ = self.eskf.fuse_gnss_pos_vel_at(
            t,
            Vec3::new(pos[0], pos[1], pos[2]),
            Vec3::new(fix.vel_ned_mps[0], fix.vel_ned_mps[1], fix.vel_ned_mps[2]),
            h * h,
            s * s,
        );
        *state = self.fused_state(i);
        if !self.mode_mgr.home.valid {
            self.mode_mgr.set_home_from_state(
                state,
                fix.lat_deg_1e7,
                fix.lon_deg_1e7,
                fix.alt_msl_mm as f32 * 0.001,
            );
        }
    }

    /// Fuses and clears the auxiliary observations queued by `feed_aux_sensors`.
    pub(super) fn fuse_aux(&mut self, i: &SlowLoopInput, state: &mut VehicleState) {
        let aux = core::mem::take(&mut self.aux);
        let mut fused = false;
        if let Some(a) = aux.airspeed {
            let heading = state.att_b2n.heading_ne();
            let _ = self.eskf.fuse_airspeed(a.tas_mps, heading, a.variance);
            fused = true;
        }
        if let Some(r) = aux.rangefinder {
            let _ = self.eskf.fuse_rangefinder(r.range_m, r.variance);
            fused = true;
        }
        if let Some(f) = aux.optical_flow {
            let _ =
                self.eskf
                    .fuse_optical_flow(f.flow_rad_s, f.gyro_rad_s, f.height_agl_m, f.variance);
            fused = true;
        }
        if fused {
            *state = self.fused_state(i);
        }
    }

    /// Active lane state with the board position gate applied.
    fn fused_state(&self, i: &SlowLoopInput) -> VehicleState {
        let mut s = self.eskf.vehicle_state();
        s.position_healthy = s.position_healthy && i.position_healthy;
        s
    }
}
