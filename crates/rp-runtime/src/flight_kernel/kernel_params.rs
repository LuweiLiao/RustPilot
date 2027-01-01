//! Selective parameter hot reload for both loop kernels.
//!
//! `apply_params` compares the new set with the one in use field by field and rebuilds a
//! stateful component only when one of its own parameters changed, so a PID gain edit
//! never resets the IMU calibration (including boot gyro biases), notch filter state,
//! IMU front end filters or the motor loss allocator.
//!
//! `apply_params_with_generations` additionally skips every component whose parameter
//! group generation (see [`ParamGenerations`]) did not move since the last call. The
//! fields of a skipped group keep their previous values until its generation moves, so a
//! later bump still sees (and applies) the difference.

use super::{FastLoopKernel, SlowLoopKernel};
use crate::state::cal_data_from_params;
use rp_control::{DynamicAllocator, HarmonicNotchBank};
use rp_estimator::{ImuFrontend, SensorCalibrationData};
use rp_params::{CoreParams, ParamGenerations, ParamGroupId};

fn differs(a: f32, b: f32) -> bool {
    (a - b).abs() > 1e-6 || a.is_nan() != b.is_nan()
}

fn any_differs(a: &[f32], b: &[f32]) -> bool {
    a.iter().zip(b).any(|(x, y)| differs(*x, *y))
}

fn gyro_cal_changed(a: &SensorCalibrationData, b: &SensorCalibrationData) -> bool {
    any_differs(&a.gyro_offset_rad_s, &b.gyro_offset_rad_s)
}

fn accel_cal_changed(a: &SensorCalibrationData, b: &SensorCalibrationData) -> bool {
    any_differs(&a.accel_offset_mps2, &b.accel_offset_mps2)
        || any_differs(&a.accel_scale, &b.accel_scale)
}

fn mag_cal_changed(a: &SensorCalibrationData, b: &SensorCalibrationData) -> bool {
    any_differs(&a.mag_offset_mgauss, &b.mag_offset_mgauss) || any_differs(&a.mag_diag, &b.mag_diag)
}

/// Restores the fields of groups that may not change in this reload.
fn hold_skipped(p: &CoreParams, old: &CoreParams, g: Groups<'_>) -> CoreParams {
    let mut m = *p;
    if !g.changed(&[ParamGroupId::Frame]) {
        m.frame_class = old.frame_class;
        m.frame_type = old.frame_type;
    }
    if !g.changed(&[ParamGroupId::Ins]) {
        m.gyro_lpf_hz = old.gyro_lpf_hz;
        m.harmonic_notch_enable = old.harmonic_notch_enable;
        m.ins_hntch_freq_hz = old.ins_hntch_freq_hz;
        m.ins_hntch_bw_hz = old.ins_hntch_bw_hz;
        m.ins_hntch_att_db = old.ins_hntch_att_db;
        m.ins_hntch_hmncs = old.ins_hntch_hmncs;
        (m.ins_gyroffs_x, m.ins_gyroffs_y, m.ins_gyroffs_z) =
            (old.ins_gyroffs_x, old.ins_gyroffs_y, old.ins_gyroffs_z);
        (m.ins_accoffs_x, m.ins_accoffs_y, m.ins_accoffs_z) =
            (old.ins_accoffs_x, old.ins_accoffs_y, old.ins_accoffs_z);
        (m.ins_accscal_x, m.ins_accscal_y, m.ins_accscal_z) =
            (old.ins_accscal_x, old.ins_accscal_y, old.ins_accscal_z);
    }
    if !g.changed(&[ParamGroupId::Compass]) {
        (m.compass_ofs_x, m.compass_ofs_y, m.compass_ofs_z) =
            (old.compass_ofs_x, old.compass_ofs_y, old.compass_ofs_z);
        (m.compass_dia_x, m.compass_dia_y, m.compass_dia_z) =
            (old.compass_dia_x, old.compass_dia_y, old.compass_dia_z);
    }
    if !g.changed(&[ParamGroupId::Atc]) {
        m.atc_rat_rll_fltd = old.atc_rat_rll_fltd;
        m.atc_rat_pit_fltd = old.atc_rat_pit_fltd;
        m.atc_rat_yaw_flte = old.atc_rat_yaw_flte;
        m.atc_rat_rll_imax = old.atc_rat_rll_imax;
        m.atc_rat_pit_imax = old.atc_rat_pit_imax;
        m.atc_rat_yaw_imax = old.atc_rat_yaw_imax;
    }
    if !g.changed(&[ParamGroupId::Ek3]) {
        m.ek3_enable = old.ek3_enable;
    }
    m
}

/// Which parameter groups a reload may touch.
#[derive(Copy, Clone)]
struct Groups<'a> {
    gens: Option<(&'a ParamGenerations, &'a ParamGenerations)>,
}

impl Groups<'_> {
    const ALL: Groups<'static> = Groups { gens: None };

    fn changed(&self, groups: &[ParamGroupId]) -> bool {
        match self.gens {
            None => true,
            Some((new, old)) => groups.iter().any(|&g| new.get(g) != old.get(g)),
        }
    }
}

impl FastLoopKernel {
    /// Applies `p`, rebuilding only the components whose parameters changed.
    pub fn apply_params(&mut self, p: &CoreParams) {
        self.apply_selected(p, Groups::ALL);
    }

    /// Like [`Self::apply_params`], but only groups whose generation moved are examined.
    pub fn apply_params_with_generations(&mut self, p: &CoreParams, gens: &ParamGenerations) {
        let last = self.param_gens;
        self.apply_selected(
            p,
            Groups {
                gens: Some((gens, &last)),
            },
        );
        self.param_gens = *gens;
    }

    fn apply_selected(&mut self, p: &CoreParams, g: Groups<'_>) {
        let old = self.params;
        let p = &hold_skipped(p, &old, g);
        let frame = (p.frame_class, p.frame_type);
        if g.changed(&[ParamGroupId::Frame]) && frame != (old.frame_class, old.frame_type) {
            // FRAME_TYPE selects the geometry too (Quad X vs Quad Plus), not only FRAME_CLASS.
            self.allocator = DynamicAllocator::from_frame_class_and_type(frame.0, frame.1);
            self.stall_ticks = [0; 16];
        }
        if g.changed(&[ParamGroupId::Ins]) {
            if differs(p.gyro_lpf_hz, old.gyro_lpf_hz) {
                self.imu_front = ImuFrontend::new(self.p1_freq_hz, p.gyro_lpf_hz, 20.0);
            }
            self.reload_notch(p, &old);
            self.reload_imu_cal(p, &old);
        }
        if g.changed(&[ParamGroupId::Atc]) {
            self.pid.set_d_lpf_hz_axes([
                p.atc_rat_rll_fltd,
                p.atc_rat_pit_fltd,
                p.atc_rat_yaw_flte,
            ]);
            self.pid
                .set_rate_imax([p.atc_rat_rll_imax, p.atc_rat_pit_imax, p.atc_rat_yaw_imax]);
        }
        self.params = *p;
    }

    fn reload_notch(&mut self, p: &CoreParams, old: &CoreParams) {
        if any_differs(
            &[p.ins_hntch_freq_hz, p.ins_hntch_bw_hz, p.ins_hntch_att_db],
            &[
                old.ins_hntch_freq_hz,
                old.ins_hntch_bw_hz,
                old.ins_hntch_att_db,
            ],
        ) {
            self.notch = HarmonicNotchBank::new(
                self.p1_freq_hz,
                p.ins_hntch_freq_hz,
                p.ins_hntch_bw_hz,
                p.ins_hntch_att_db,
            );
            self.notch.update_harmonic_mask(p.ins_hntch_hmncs);
        } else if p.ins_hntch_hmncs != old.ins_hntch_hmncs {
            self.notch.update_harmonic_mask(p.ins_hntch_hmncs);
        }
    }

    /// Replaces only the calibration terms whose parameters changed; per IMU boot gyro
    /// biases survive accel edits and unrelated reloads.
    fn reload_imu_cal(&mut self, p: &CoreParams, old: &CoreParams) {
        let new_cal = cal_data_from_params(p);
        let old_cal = cal_data_from_params(old);
        let gyro = gyro_cal_changed(&new_cal, &old_cal);
        let accel = accel_cal_changed(&new_cal, &old_cal);
        if !(gyro || accel) {
            return;
        }
        for c in &mut self.per_imu_cal.imus {
            if gyro {
                c.gyro_offset_rad_s = new_cal.gyro_offset_rad_s;
            }
            if accel {
                c.accel_offset_mps2 = new_cal.accel_offset_mps2;
                c.accel_scale = new_cal.accel_scale;
            }
        }
    }
}

impl SlowLoopKernel {
    /// Applies `p`, reconfiguring only what depends on changed parameters.
    pub fn apply_params(&mut self, p: &CoreParams) {
        self.apply_selected(p, Groups::ALL);
    }

    /// Like [`Self::apply_params`], but only groups whose generation moved are examined.
    pub fn apply_params_with_generations(&mut self, p: &CoreParams, gens: &ParamGenerations) {
        let last = self.param_gens;
        self.apply_selected(
            p,
            Groups {
                gens: Some((gens, &last)),
            },
        );
        self.param_gens = *gens;
    }

    fn apply_selected(&mut self, p: &CoreParams, g: Groups<'_>) {
        use ParamGroupId as G;
        let old = self.params;
        let p = &hold_skipped(p, &old, g);
        if g.changed(&[G::Frame]) && p.frame_class != old.frame_class {
            self.vehicle_class = rp_vehicles::VehicleClass::from_frame_class(p.frame_class);
        }
        if g.changed(&[G::Ins, G::Compass]) {
            let new_cal = cal_data_from_params(p);
            if gyro_cal_changed(&new_cal, &self.cal_data)
                || accel_cal_changed(&new_cal, &self.cal_data)
                || mag_cal_changed(&new_cal, &self.cal_data)
            {
                self.cal_data = new_cal;
            }
        }
        if g.changed(&[G::Failsafe, G::Batt]) {
            self.failsafe.apply_params(p);
        }
        let nav = [
            G::Rtl,
            G::Land,
            G::Wpnav,
            G::Psc,
            G::Fence,
            G::Motor,
            G::Other,
        ];
        if g.changed(&nav) {
            self.mode_mgr.apply_params(p);
        }
        if g.changed(&[G::Ek3]) && p.ek3_enable != self.eskf.extended_enabled() {
            self.eskf.set_extended_enabled(p.ek3_enable);
        }
        self.params = *p;
    }
}
