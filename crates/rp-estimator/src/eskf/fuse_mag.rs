//! 三轴磁罗盘航向融合（防磁干扰门限 + 倾角解耦）。

use rp_math::wrap_pi;

use super::delay_buffer::DelayedStateSnapshot;
use super::math::{mat3_mul_vec3, quat_to_dcm};
use super::{EskfCore, FusionStatus, IDX_THETA};

impl EskfCore {
    /// 融合机体 FRD 三轴磁罗盘测量（`mag_body_ut` 单位 μT，`declination_rad` 东偏为正，`r_var` 航向方差 rad²）。
    ///
    /// 采用水平投影航向观测与 NED 垂直轴雅可比 $H_\theta = [R_{20}, R_{21}, R_{22}]$，
    /// 在任意滚转/俯仰角下仅修正航向与陀螺 Z 零偏，绝不因磁倾角异常污染滚转/俯仰姿态。
    pub fn fuse_mag(
        &mut self,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        r_var: f32,
    ) -> FusionStatus {
        let reference = self.current_snapshot();
        self.fuse_mag_with_reference(&reference, mag_body_ut, declination_rad, r_var)
    }

    /// 以参考名义姿态（当前或观测时刻插值）计算航向新息的磁罗盘融合内核
    pub(super) fn fuse_mag_with_reference(
        &mut self,
        reference: &DelayedStateSnapshot,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        r_var: f32,
    ) -> FusionStatus {
        let before = self.current_snapshot();
        if !mag_body_ut[0].is_finite()
            || !mag_body_ut[1].is_finite()
            || !mag_body_ut[2].is_finite()
            || !declination_rad.is_finite()
            || !r_var.is_finite()
            || r_var <= 1e-6
        {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }

        let norm = libm::sqrtf(
            mag_body_ut[0] * mag_body_ut[0]
                + mag_body_ut[1] * mag_body_ut[1]
                + mag_body_ut[2] * mag_body_ut[2],
        );

        // 1. 磁场模长绝对门限检验（过滤传感器断线与强铁磁干扰）
        if norm < self.config.mag_norm_min_ut || norm > self.config.mag_norm_max_ut {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedMagneticDisturbance {
                field_norm_ut: norm,
            };
        }

        // 2. 相对基线磁场突发畸变门限检验
        if self.mag_initialized && self.mag_norm_ema_ut > 1.0 {
            let rel_err = libm::fabsf(norm - self.mag_norm_ema_ut) / self.mag_norm_ema_ut;
            if rel_err > self.config.mag_norm_rel_tol {
                self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
                return FusionStatus::RejectedMagneticDisturbance {
                    field_norm_ut: norm,
                };
            }
        }

        // 3. 将机体磁场向量以观测时刻姿态投影至导航系 NED（雅可比取当前姿态）
        let r = quat_to_dcm(&self.att_b2n);
        let r_obs = quat_to_dcm(&reference.att_b2n);
        let mag_ned = mat3_mul_vec3(&r_obs, mag_body_ut);
        let horiz_norm = libm::sqrtf(mag_ned[0] * mag_ned[0] + mag_ned[1] * mag_ned[1]);
        if horiz_norm < 1.0 {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedMagneticDisturbance {
                field_norm_ut: norm,
            };
        }

        // 4. 计算航向新息：yaw_innov = wrap_pi(declination - atan2(m_E, m_N))
        let measured_mag_az = libm::atan2f(mag_ned[1], mag_ned[0]);
        let y = wrap_pi(declination_rad - measured_mag_az);

        // 5. 雅可比：NED 航向误差 δψ = e_3^T * R * δθ = [R20, R21, R22] · δθ
        let h_nz = [
            (IDX_THETA, r[2][0]),
            (IDX_THETA + 1, r[2][1]),
            (IDX_THETA + 2, r[2][2]),
        ];

        let gate_sq = if !self.mag_initialized {
            // 首帧允许大初始航向差（最大 π rad）平滑收敛
            100.0
        } else {
            self.config.mag_gate_sigma * self.config.mag_gate_sigma
        };

        let status = self.scalar_joseph_update_sparse(&h_nz, y, r_var, gate_sq, true);
        if status.is_accepted() {
            self.mag_declination_rad = declination_rad;
            if !self.mag_initialized {
                self.mag_norm_ema_ut = norm;
                self.mag_initialized = true;
            } else {
                self.mag_norm_ema_ut = 0.98 * self.mag_norm_ema_ut + 0.02 * norm;
            }
            // 更新估计地磁参考场（使用修正后的姿态）
            self.commit_history_correction(&before);
            let r_post = quat_to_dcm(&self.state_at(reference.timestamp).att_b2n);
            let ned_post = mat3_mul_vec3(&r_post, mag_body_ut);
            for (e, &n) in self.mag_earth_ned_ut.iter_mut().zip(ned_post.iter()) {
                *e = 0.95 * (*e) + 0.05 * n;
            }
            self.stats.mag_accepted = self.stats.mag_accepted.saturating_add(1);
        } else {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
        }
        status
    }
}
