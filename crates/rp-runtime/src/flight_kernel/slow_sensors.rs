//! Slow loop measurement fusion: barometer, magnetometer and GNSS.

use super::{SlowLoopInput, SlowLoopKernel};
use crate::state::ImuDecimPacket;
use rp_bus::VehicleState;
use rp_math::Vec3;

impl SlowLoopKernel {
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
                    let _ = self.eskf.fuse_baro(alt - base, 0.25);
                    *state = self.eskf.vehicle_state();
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
        let mut raw_mag_for_cal = None;
        if self.params.compass_enable && self.params.compass_use {
            if let Some((ut, mg)) = pkt.spi1_mag_raw {
                let cal = self.cal_data.apply_mag_ut(ut);
                let cm = self.cal_data.apply_mag_mgauss(mg);
                self.mag_mgauss = [cm[0] as i16, cm[1] as i16, cm[2] as i16];
                self.mag_any_ok = true;
                self.last_ext_mag_ts = pkt.timestamp_us;
                raw_mag_for_cal = Some((mg, pkt.timestamp_us));
                let _ = self.eskf.fuse_mag(cal, self.params.compass_dec_rad, 0.04);
                *state = self.eskf.vehicle_state();
            } else if self.p2_count % 10 == 2
                && i.ext_mag.timestamp_us != 0
                && i.ext_mag.timestamp_us != self.last_ext_mag_ts
            {
                let cal = self.cal_data.apply_mag_ut(i.ext_mag.mag_ut);
                let cm = self.cal_data.apply_mag_mgauss([
                    i.ext_mag.mag_mgauss[0] as f32,
                    i.ext_mag.mag_mgauss[1] as f32,
                    i.ext_mag.mag_mgauss[2] as f32,
                ]);
                self.mag_mgauss = [cm[0] as i16, cm[1] as i16, cm[2] as i16];
                self.mag_any_ok = true;
                self.last_ext_mag_ts = i.ext_mag.timestamp_us;
                raw_mag_for_cal = Some((
                    [
                        i.ext_mag.mag_mgauss[0] as f32,
                        i.ext_mag.mag_mgauss[1] as f32,
                        i.ext_mag.mag_mgauss[2] as f32,
                    ],
                    i.ext_mag.timestamp_us,
                ));
                let _ = self.eskf.fuse_mag(cal, self.params.compass_dec_rad, 0.06);
                *state = self.eskf.vehicle_state();
            }
        }
        raw_mag_for_cal
    }

    pub(super) fn fuse_gnss(&mut self, i: &SlowLoopInput, state: &mut VehicleState) {
        if self.p2_count % 10 == 7
            && i.gnss.fix.valid_fix
            && i.gnss.fix.timestamp.as_u64() != self.last_gnss_ts
        {
            if let Some(pos) = i.gnss.local_ned {
                self.last_gnss_ts = i.gnss.fix.timestamp.as_u64();
                let _ = self.eskf.fuse_gnss_pos_vel(
                    Vec3::new(pos[0], pos[1], pos[2]),
                    Vec3::new(
                        i.gnss.fix.vel_ned_mps[0],
                        i.gnss.fix.vel_ned_mps[1],
                        i.gnss.fix.vel_ned_mps[2],
                    ),
                    {
                        let v = i.gnss.fix.h_acc_m.max(0.8);
                        v * v
                    },
                    {
                        let v = i.gnss.fix.s_acc_mps.max(0.3);
                        v * v
                    },
                );
                *state = self.eskf.vehicle_state();
                if !self.mode_mgr.home.valid {
                    self.mode_mgr.set_home_from_state(
                        state,
                        i.gnss.fix.lat_deg_1e7,
                        i.gnss.fix.lon_deg_1e7,
                        i.gnss.fix.alt_msl_mm as f32 * 0.001,
                    );
                }
            }
        }
    }
}
