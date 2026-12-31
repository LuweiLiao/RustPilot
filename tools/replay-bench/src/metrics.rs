//! 姿态与高度误差累积及精度指标。

use rp_math::{wrap_pi, EulerRpy};

use crate::{DEG2RAD, RAD2DEG};

#[derive(Copy, Clone, Debug, Default)]
pub(crate) struct ErrorAccumulator {
    count: usize,
    sum_sq_roll: f64,
    sum_sq_pitch: f64,
    sum_sq_yaw: f64,
    max_roll: f32,
    max_pitch: f32,
    max_yaw: f32,
    alt_count: usize,
    sum_sq_alt: f64,
    max_alt: f32,
}

impl ErrorAccumulator {
    pub(crate) fn push_att(
        &mut self,
        est: EulerRpy,
        ref_roll_deg: f32,
        ref_pitch_deg: f32,
        ref_yaw_deg: f32,
    ) {
        let e_r = (wrap_pi(est.roll - ref_roll_deg * DEG2RAD) * RAD2DEG).abs();
        let e_p = (wrap_pi(est.pitch - ref_pitch_deg * DEG2RAD) * RAD2DEG).abs();
        let e_y = (wrap_pi(est.yaw - ref_yaw_deg * DEG2RAD) * RAD2DEG).abs();

        self.count += 1;
        self.sum_sq_roll += (e_r as f64) * (e_r as f64);
        self.sum_sq_pitch += (e_p as f64) * (e_p as f64);
        self.sum_sq_yaw += (e_y as f64) * (e_y as f64);
        if e_r > self.max_roll {
            self.max_roll = e_r;
        }
        if e_p > self.max_pitch {
            self.max_pitch = e_p;
        }
        if e_y > self.max_yaw {
            self.max_yaw = e_y;
        }
    }

    pub(crate) fn push_alt(&mut self, est_alt_m: f32, ref_alt_m: f32) {
        let e_a = (est_alt_m - ref_alt_m).abs();
        self.alt_count += 1;
        self.sum_sq_alt += (e_a as f64) * (e_a as f64);
        if e_a > self.max_alt {
            self.max_alt = e_a;
        }
    }

    pub(crate) fn finalize(self) -> AccuracyMetrics {
        let att_n = self.count.max(1) as f64;
        let alt_n = self.alt_count.max(1) as f64;
        AccuracyMetrics {
            att_samples: self.count,
            alt_samples: self.alt_count,
            rmse_roll_deg: if self.count > 0 {
                (self.sum_sq_roll / att_n).sqrt() as f32
            } else {
                0.0
            },
            max_roll_deg: self.max_roll,
            rmse_pitch_deg: if self.count > 0 {
                (self.sum_sq_pitch / att_n).sqrt() as f32
            } else {
                0.0
            },
            max_pitch_deg: self.max_pitch,
            rmse_yaw_deg: if self.count > 0 {
                (self.sum_sq_yaw / att_n).sqrt() as f32
            } else {
                0.0
            },
            max_yaw_deg: self.max_yaw,
            rmse_alt_m: if self.alt_count > 0 {
                (self.sum_sq_alt / alt_n).sqrt() as f32
            } else {
                0.0
            },
            max_alt_m: self.max_alt,
        }
    }
}

/// 姿态与高度回放精度指标（RMSE 与最大绝对误差）
#[derive(Copy, Clone, Debug, Default)]
pub struct AccuracyMetrics {
    pub att_samples: usize,
    pub alt_samples: usize,
    pub rmse_roll_deg: f32,
    pub max_roll_deg: f32,
    pub rmse_pitch_deg: f32,
    pub max_pitch_deg: f32,
    pub rmse_yaw_deg: f32,
    pub max_yaw_deg: f32,
    pub rmse_alt_m: f32,
    pub max_alt_m: f32,
}
