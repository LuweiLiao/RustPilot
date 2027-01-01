//! 测距仪 / 地形高度 / 光流融合（耦合 `p_z`、`terrain` 与水平速度、姿态）。
//!
//! - 测距（机体 +Z 向下安装）：$h = (-p_z - h_t)/R_{22}$，$H_{p_z} = H_{h_t} = -1/R_{22}$，
//!   $H_{\theta} = -\tfrac{h_{agl}}{R_{22}^2}[-R_{21},\ R_{20},\ 0]$（由 $R_{22}^{true} = R_{22} + R_{20}\delta\theta_y - R_{21}\delta\theta_x$）。
//! - 光流（下视相机，绕机体 X/Y 的视线角速率，去旋后）：$\mathbf f_c = \mathbf f_{raw} - \boldsymbol\omega_{xy}$，
//!   $h_x = v^b_y/\rho$，$h_y = -v^b_x/\rho$，$\rho = h_{agl}/R_{22}$，$\mathbf v^b = R^T\mathbf v$；
//!   $H_v = \pm (R^T)_{row}/\rho$，$H_\theta = \pm([\mathbf v^b]_\times)_{row}/\rho$。

use rp_math::clamp_f32;

use super::covariance::reset_state_variance;
use super::fuse_mag::transpose;
use super::{Eskf3Core, EKF3_IDX_POS, EKF3_IDX_TERRAIN, EKF3_IDX_VEL, EKF3_STATE_DIM as N};
use crate::eskf::math::{mat3_mul_vec3, quat_to_dcm, skew3};
use crate::FusionStatus;

impl Eskf3Core {
    /// 当前估计离地高度 $-p_z - h_t$（m）
    pub fn height_agl_m(&self) -> f32 {
        -self.pos_ned.z() - self.extended.terrain_height_m
    }

    /// 直接融合地形高度观测（例如地形数据库，`terrain_height_m` 向上为正）
    pub fn fuse_terrain(&mut self, terrain_height_m: f32, variance: f32) -> FusionStatus {
        if !self.extended_enabled
            || !terrain_height_m.is_finite()
            || !variance.is_finite()
            || variance <= 0.0
        {
            return FusionStatus::RejectedInvalid;
        }
        let y = terrain_height_m - self.extended.terrain_height_m;
        if libm::fabsf(y) > 100.0 {
            return FusionStatus::RejectedInnovation {
                nis: libm::fabsf(y),
            };
        }
        let before = self.current_snapshot();
        let status = self.scalar_update(&[(EKF3_IDX_TERRAIN, 1.0)], y, variance, 1e6);
        if status.is_accepted() {
            self.finish_update(&before);
            self.terrain_initialized = true;
        }
        status
    }

    /// 测距仪斜距融合（`range_m` 沿机体 +Z 轴，`r_var` 单位 m²），耦合更新 `p_z` 与地形高度
    pub fn fuse_rangefinder(&mut self, range_m: f32, r_var: f32) -> FusionStatus {
        if !self.extended_enabled
            || !range_m.is_finite()
            || range_m <= 0.0
            || !r_var.is_finite()
            || r_var <= 1e-6
        {
            self.aux_stats.range_rejected = self.aux_stats.range_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        let r = quat_to_dcm(&self.att_b2n);
        let c = r[2][2];
        if c < self.ext_cfg.range_min_tilt_cos {
            self.aux_stats.range_rejected = self.aux_stats.range_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        if !self.terrain_initialized {
            self.extended.terrain_height_m = -self.pos_ned.z() - range_m * c;
            let var = r_var + self.covariance[(EKF3_IDX_POS + 2) * (N + 1)];
            reset_state_variance(&mut self.covariance, EKF3_IDX_TERRAIN, var);
            self.terrain_initialized = true;
            self.aux_stats.range_accepted = self.aux_stats.range_accepted.saturating_add(1);
            return FusionStatus::Accepted { nis: 0.0 };
        }
        let agl = self.height_agl_m();
        let pred = agl / c;
        let k = -agl / (c * c);
        let h = [
            (0, -k * r[2][1]),
            (1, k * r[2][0]),
            (EKF3_IDX_POS + 2, -1.0 / c),
            (EKF3_IDX_TERRAIN, -1.0 / c),
        ];
        let gate = self.ext_cfg.range_gate_sigma * self.ext_cfg.range_gate_sigma;
        let before = self.current_snapshot();
        let status = self.scalar_update(&h, range_m - pred, r_var, gate);
        if status.is_accepted() {
            self.finish_update(&before);
            self.aux_stats.range_accepted = self.aux_stats.range_accepted.saturating_add(1);
        } else {
            self.aux_stats.range_rejected = self.aux_stats.range_rejected.saturating_add(1);
        }
        status
    }

    /// 光流融合：`flow_rad_s` 为绕机体 X/Y 的原始视线角速率（含机体转动），`gyro_rad_s` 为同期陀螺，
    /// `height_agl_m` 为离地高度（非正或非有限时改用滤波器自身估计），`r_var` 单位 (rad/s)²
    pub fn fuse_optical_flow(
        &mut self,
        flow_rad_s: [f32; 2],
        gyro_rad_s: [f32; 3],
        height_agl_m: f32,
        r_var: f32,
    ) -> FusionStatus {
        let valid = flow_rad_s
            .iter()
            .chain(gyro_rad_s.iter())
            .all(|v| v.is_finite())
            && r_var.is_finite()
            && r_var > 1e-9;
        let r = quat_to_dcm(&self.att_b2n);
        let c = r[2][2];
        let h_agl = if height_agl_m.is_finite() && height_agl_m > 0.0 {
            height_agl_m
        } else {
            self.height_agl_m()
        };
        if !valid || c < self.ext_cfg.range_min_tilt_cos || h_agl < self.ext_cfg.flow_min_height_m {
            self.aux_stats.flow_rejected = self.aux_stats.flow_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        // 去旋：扣除陀螺零偏后的机体角速率
        let bg = self.gyro_bias.raw;
        let comp = [
            flow_rad_s[0] - (gyro_rad_s[0] - bg[0]),
            flow_rad_s[1] - (gyro_rad_s[1] - bg[1]),
        ];
        let inv_rho = clamp_f32(c / h_agl, 0.0, 1.0 / self.ext_cfg.flow_min_height_m);
        let gate = self.ext_cfg.flow_gate_sigma * self.ext_cfg.flow_gate_sigma;
        let before = self.current_snapshot();
        let mut worst = 0.0f32;
        for (axis, (row, sign)) in [(1usize, 1.0f32), (0usize, -1.0f32)]
            .into_iter()
            .enumerate()
        {
            let rt = transpose(&quat_to_dcm(&self.att_b2n));
            let v_b = mat3_mul_vec3(&rt, self.vel_ned.raw);
            let sk = skew3(v_b);
            let g = sign * inv_rho;
            let h = [
                (0, g * sk[row][0]),
                (1, g * sk[row][1]),
                (2, g * sk[row][2]),
                (EKF3_IDX_VEL, g * rt[row][0]),
                (EKF3_IDX_VEL + 1, g * rt[row][1]),
                (EKF3_IDX_VEL + 2, g * rt[row][2]),
            ];
            let y = comp[axis] - g * v_b[row];
            match self.scalar_update(&h, y, r_var, gate) {
                FusionStatus::Accepted { nis } => worst = worst.max(nis),
                other => {
                    self.finish_update(&before);
                    self.aux_stats.flow_rejected = self.aux_stats.flow_rejected.saturating_add(1);
                    return other;
                }
            }
        }
        self.finish_update(&before);
        self.aux_stats.flow_accepted = self.aux_stats.flow_accepted.saturating_add(1);
        FusionStatus::Accepted { nis: worst }
    }
}
