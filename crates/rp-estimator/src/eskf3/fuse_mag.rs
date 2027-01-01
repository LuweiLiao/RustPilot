//! 24 态磁罗盘融合：航向模式（对准期）与三轴矢量模式（地磁地球场 + 机体硬铁场耦合估计）。
//!
//! 三轴矢量模式只在机动（低通角速率超过阈值）时启用：姿态不变时 $R^T\mathbf m_e$ 的航向误差可以被
//! $\mathbf m_b$ 吸收，两者不可分，此时退回航向模式（仍扣除已估计的机体硬铁）。
//!
//! - 航向模式：$\psi_m = \mathrm{atan2}(m^n_E, m^n_N)$，$m^n = R(\mathbf m - \mathbf m_b)$，
//!   $y = \mathrm{wrap}(\delta - \psi_m)$，$H_\theta = [R_{20}, R_{21}, R_{22}]$（只修正航向，不污染倾角）。
//! - 矢量模式：$h(\mathbf x) = R^T \mathbf m_e + \mathbf m_b$。右扰动 $R_{true} = R\,\mathrm{Exp}(\delta\boldsymbol\theta)$ 给出
//!   $H_\theta = [R^T\mathbf m_e]_\times$，$H_{m_e} = R^T$，$H_{m_b} = I$；并附加磁偏角伪观测
//!   $h_\delta = \mathrm{atan2}(m_{e,E}, m_{e,N})$，$H = [-m_{e,E}, m_{e,N}]/(m_{e,N}^2 + m_{e,E}^2)$ 锁定航向可观性。

use rp_bus::TimestampUs;
use rp_math::wrap_pi;

use super::{Eskf3Core, EKF3_IDX_MAG_BODY, EKF3_IDX_MAG_EARTH, EKF3_STATE_DIM as N};
use crate::eskf::math::{mat3_mul_vec3, quat_to_dcm, skew3};
use crate::eskf::DelayedStateSnapshot;
use crate::FusionStatus;

/// 航向模式累计接受次数达到该值且航向足够确定后切换到矢量模式
const VECTOR_MODE_MIN_HEADING_FUSIONS: u32 = 10;

impl Eskf3Core {
    pub fn fuse_mag(
        &mut self,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        variance: f32,
    ) -> FusionStatus {
        let reference = self.current_snapshot();
        self.fuse_mag_ref(&reference, mag_body_ut, declination_rad, variance)
    }

    /// 时间对齐延迟磁罗盘融合
    pub fn fuse_mag_at(
        &mut self,
        obs_time: TimestampUs,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        variance: f32,
    ) -> FusionStatus {
        let reference = self.state_at(obs_time);
        self.fuse_mag_ref(&reference, mag_body_ut, declination_rad, variance)
    }

    /// 航向误差方差 $h P h^T$，$h = [R_{20}, R_{21}, R_{22}, 0, \dots]$
    pub(super) fn yaw_variance(&self) -> f32 {
        let r = quat_to_dcm(&self.att_b2n);
        let h = r[2];
        let mut v = 0.0;
        for i in 0..3 {
            for j in 0..3 {
                v += h[i] * self.covariance[i * N + j] * h[j];
            }
        }
        v
    }

    fn fuse_mag_ref(
        &mut self,
        reference: &DelayedStateSnapshot,
        m: [f32; 3],
        decl: f32,
        r_var: f32,
    ) -> FusionStatus {
        let valid = m.iter().all(|v| v.is_finite())
            && decl.is_finite()
            && r_var.is_finite()
            && r_var > 1e-6;
        if !valid {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        let norm = libm::sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
        let rel_bad = self.mag.initialized
            && self.mag.norm_ema_ut > 1.0
            && libm::fabsf(norm - self.mag.norm_ema_ut) / self.mag.norm_ema_ut
                > self.config.mag_norm_rel_tol;
        if norm < self.config.mag_norm_min_ut || norm > self.config.mag_norm_max_ut || rel_bad {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedMagneticDisturbance {
                field_norm_ut: norm,
            };
        }
        let rate = self.last_gyro_corr.norm();
        self.mag.rate_lpf_rad_s += 0.1 * (rate - self.mag.rate_lpf_rad_s);
        let maneuvering = self.mag.rate_lpf_rad_s >= self.ext_cfg.mag_vector_min_rate_rad_s;
        let status = if self.extended_enabled && self.mag.field_initialized && maneuvering {
            self.fuse_mag_vector(reference, m, decl)
        } else {
            self.fuse_mag_heading(reference, m, decl, r_var)
        };
        if status.is_accepted() {
            self.mag.declination_rad = decl;
            self.mag.norm_ema_ut = if self.mag.initialized {
                0.98 * self.mag.norm_ema_ut + 0.02 * norm
            } else {
                norm
            };
            self.mag.initialized = true;
            self.stats.mag_accepted = self.stats.mag_accepted.saturating_add(1);
        } else {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
        }
        status
    }

    fn fuse_mag_heading(
        &mut self,
        reference: &DelayedStateSnapshot,
        m: [f32; 3],
        decl: f32,
        r_var: f32,
    ) -> FusionStatus {
        let mb = if self.extended_enabled {
            self.extended.mag_body_ut
        } else {
            [0.0; 3]
        };
        let m_corr = [m[0] - mb[0], m[1] - mb[1], m[2] - mb[2]];
        let r_obs = quat_to_dcm(&reference.att_b2n);
        let m_ned = mat3_mul_vec3(&r_obs, m_corr);
        if libm::sqrtf(m_ned[0] * m_ned[0] + m_ned[1] * m_ned[1]) < 1.0 {
            let n = libm::sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
            return FusionStatus::RejectedMagneticDisturbance { field_norm_ut: n };
        }
        let y = wrap_pi(decl - libm::atan2f(m_ned[1], m_ned[0]));
        let r = quat_to_dcm(&self.att_b2n);
        let h = [(0, r[2][0]), (1, r[2][1]), (2, r[2][2])];
        let gate = if self.mag.initialized {
            self.config.mag_gate_sigma * self.config.mag_gate_sigma
        } else {
            100.0
        };
        let before = self.current_snapshot();
        let status = self.scalar_update(&h, y, r_var, gate);
        if !status.is_accepted() {
            return status;
        }
        self.finish_update(&before);
        if self.extended_enabled && !self.mag.field_initialized {
            // 用修正后的观测时刻姿态重构地球场，作为矢量模式初值
            let r_post = quat_to_dcm(&self.state_at(reference.timestamp).att_b2n);
            let me = mat3_mul_vec3(&r_post, m_corr);
            for (e, n) in self.extended.mag_earth_ut.iter_mut().zip(me) {
                *e = 0.8 * *e + 0.2 * n;
            }
            let yaw_std_ok = self.yaw_variance()
                < self.ext_cfg.mag_vector_min_yaw_std_rad * self.ext_cfg.mag_vector_min_yaw_std_rad;
            if yaw_std_ok && self.stats.mag_accepted + 1 >= VECTOR_MODE_MIN_HEADING_FUSIONS {
                self.extended.mag_earth_ut = me;
                let var = self.ext_cfg.mag_earth_init_std_ut * self.ext_cfg.mag_earth_init_std_ut;
                for i in 0..3 {
                    super::covariance::reset_state_variance(
                        &mut self.covariance,
                        EKF3_IDX_MAG_EARTH + i,
                        var,
                    );
                }
                self.mag.field_initialized = true;
            }
        }
        status
    }

    fn fuse_mag_vector(
        &mut self,
        reference: &DelayedStateSnapshot,
        m: [f32; 3],
        decl: f32,
    ) -> FusionStatus {
        let r_axis = self.ext_cfg.mag_axis_noise_ut * self.ext_cfg.mag_axis_noise_ut;
        let gate = self.ext_cfg.mag_vector_gate_sigma * self.ext_cfg.mag_vector_gate_sigma;
        let before = self.current_snapshot();
        let mut worst = 0.0f32;
        for axis in 0..3 {
            // 观测时刻姿态叠加本轮已注入的修正量
            let mut obs = *reference;
            obs.apply_correction(&before.correction_to(&self.current_snapshot()));
            let me = self.extended.mag_earth_ut;
            let mb = self.extended.mag_body_ut;
            let r_obs = quat_to_dcm(&obs.att_b2n);
            let pred_obs = mat3_mul_vec3(&transpose(&r_obs), me);
            let y = m[axis] - (pred_obs[axis] + mb[axis]);
            let r = quat_to_dcm(&self.att_b2n);
            let rt = transpose(&r);
            let sk = skew3(mat3_mul_vec3(&rt, me));
            let h = [
                (0, sk[axis][0]),
                (1, sk[axis][1]),
                (2, sk[axis][2]),
                (EKF3_IDX_MAG_EARTH, rt[axis][0]),
                (EKF3_IDX_MAG_EARTH + 1, rt[axis][1]),
                (EKF3_IDX_MAG_EARTH + 2, rt[axis][2]),
                (EKF3_IDX_MAG_BODY + axis, 1.0),
            ];
            match self.scalar_update(&h, y, r_axis, gate) {
                FusionStatus::Accepted { nis } => worst = worst.max(nis),
                other => {
                    self.finish_update(&before);
                    return other;
                }
            }
        }
        // 磁偏角伪观测：约束地球场水平方向，保证航向可观
        let me = self.extended.mag_earth_ut;
        let h2 = me[0] * me[0] + me[1] * me[1];
        if h2 > 1.0 {
            let y = wrap_pi(decl - libm::atan2f(me[1], me[0]));
            let h = [
                (EKF3_IDX_MAG_EARTH, -me[1] / h2),
                (EKF3_IDX_MAG_EARTH + 1, me[0] / h2),
            ];
            let _ = self.scalar_update(&h, y, 0.0025, 1e6);
        }
        self.finish_update(&before);
        self.aux_stats.mag_vector_accepted = self.aux_stats.mag_vector_accepted.saturating_add(1);
        FusionStatus::Accepted { nis: worst }
    }
}

#[inline]
pub(super) fn transpose(m: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}
