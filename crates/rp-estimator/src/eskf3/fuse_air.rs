//! 真空速（TAS）与合成侧滑融合，耦合更新速度、风速与姿态。
//!
//! 相对气流 $\mathbf v_r = \mathbf v - [w_N, w_E, 0]^T$：
//! - TAS：$h = \|\mathbf v_r\|$，$H_{v} = \mathbf v_r^T/\|\mathbf v_r\|$，$H_{w} = -[v_{r,N}, v_{r,E}]/\|\mathbf v_r\|$；
//! - 侧滑（$\beta \approx 0$ 伪观测）：$h = (R^T\mathbf v_r)_y$，$H_v = (R^T)_{1,:}$，$H_w = -(R^T)_{1,0..2}$，
//!   $H_\theta = ([R^T\mathbf v_r]_\times)_{1,:}$（由 $R_{true}^T \approx (I - [\delta\boldsymbol\theta]_\times)R^T$ 得到）。
//!
//! TAS 只约束相对气流的模长，侧滑约束其方向，两者合用时风速在直线飞行中即可观。

use rp_math::clamp_f32;

use super::covariance::reset_state_variance;
use super::fuse_mag::transpose;
use super::{Eskf3Core, EKF3_IDX_VEL, EKF3_IDX_WIND_NE};
use crate::eskf::math::{mat3_mul_vec3, quat_to_dcm, skew3};
use crate::FusionStatus;

impl Eskf3Core {
    fn rel_air_ned(&self) -> [f32; 3] {
        let w = self.extended.wind_ne_mps;
        [
            self.vel_ned.x() - w[0],
            self.vel_ned.y() - w[1],
            self.vel_ned.z(),
        ]
    }

    /// 兼容接口：融合空速并以 `heading_ne`（机头水平单位方向，可为零向量）辅助初始化风速。
    ///
    /// 风速尚未初始化或预测空速过低（雅可比奇异）时，按 ArduPilot EKF3 的做法以
    /// $\mathbf w = \mathbf v_{ne} - \mathrm{TAS}\,\hat{\mathbf u}_{heading}$ 初始化风速并重置其方差；
    /// 否则依次执行 [`Self::fuse_tas`] 与 [`Self::fuse_sideslip`]。
    pub fn fuse_airspeed(
        &mut self,
        airspeed_mps: f32,
        heading_ne: [f32; 2],
        variance: f32,
    ) -> FusionStatus {
        if !self.extended_enabled {
            return FusionStatus::RejectedInvalid;
        }
        let valid = airspeed_mps.is_finite()
            && airspeed_mps > 0.0
            && heading_ne.iter().all(|v| v.is_finite())
            && variance.is_finite()
            && variance > 0.0;
        if !valid {
            self.aux_stats.airspeed_rejected = self.aux_stats.airspeed_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        let v_r = self.rel_air_ned();
        let pred = libm::sqrtf(v_r[0] * v_r[0] + v_r[1] * v_r[1] + v_r[2] * v_r[2]);
        if !self.wind_initialized || pred < self.ext_cfg.airspeed_min_tas_mps {
            self.init_wind_from_airspeed(airspeed_mps, heading_ne);
            return FusionStatus::Accepted { nis: 0.0 };
        }
        let status = self.fuse_tas(airspeed_mps, variance);
        if status.is_accepted() {
            let _ = self.fuse_sideslip(variance.max(0.01));
        }
        status
    }

    fn init_wind_from_airspeed(&mut self, tas: f32, heading_ne: [f32; 2]) {
        let mut u = heading_ne;
        let n = libm::sqrtf(u[0] * u[0] + u[1] * u[1]);
        if n > 1e-3 {
            u = [u[0] / n, u[1] / n];
        } else {
            let r = quat_to_dcm(&self.att_b2n);
            let hn = libm::sqrtf(r[0][0] * r[0][0] + r[1][0] * r[1][0]).max(1e-3);
            u = [r[0][0] / hn, r[1][0] / hn];
        }
        self.extended.wind_ne_mps = [
            clamp_f32(self.vel_ned.x() - tas * u[0], -80.0, 80.0),
            clamp_f32(self.vel_ned.y() - tas * u[1], -80.0, 80.0),
        ];
        let var = self.ext_cfg.wind_init_std_mps * self.ext_cfg.wind_init_std_mps;
        for i in 0..2 {
            reset_state_variance(&mut self.covariance, EKF3_IDX_WIND_NE + i, var);
        }
        self.wind_initialized = true;
        self.last_airspeed_mps = Some(tas);
        self.aux_stats.airspeed_accepted = self.aux_stats.airspeed_accepted.saturating_add(1);
    }

    /// 真空速模长融合（真 Jacobian $\partial\|\mathbf v - \mathbf w\|/\partial\mathbf x$，耦合修正速度与风速）
    pub fn fuse_tas(&mut self, tas_mps: f32, r_var: f32) -> FusionStatus {
        if !self.extended_enabled {
            return FusionStatus::RejectedInvalid;
        }
        let v_r = self.rel_air_ned();
        let pred = libm::sqrtf(v_r[0] * v_r[0] + v_r[1] * v_r[1] + v_r[2] * v_r[2]);
        let valid = tas_mps.is_finite()
            && tas_mps > 0.0
            && r_var.is_finite()
            && r_var > 1e-6
            && pred >= self.ext_cfg.airspeed_min_tas_mps;
        if !valid {
            self.aux_stats.airspeed_rejected = self.aux_stats.airspeed_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        let inv = 1.0 / pred;
        let h = [
            (EKF3_IDX_VEL, v_r[0] * inv),
            (EKF3_IDX_VEL + 1, v_r[1] * inv),
            (EKF3_IDX_VEL + 2, v_r[2] * inv),
            (EKF3_IDX_WIND_NE, -v_r[0] * inv),
            (EKF3_IDX_WIND_NE + 1, -v_r[1] * inv),
        ];
        let gate = self.ext_cfg.airspeed_gate_sigma * self.ext_cfg.airspeed_gate_sigma;
        let before = self.current_snapshot();
        let status = self.scalar_update(&h, tas_mps - pred, r_var, gate);
        if let FusionStatus::Accepted { nis } = status {
            self.finish_update(&before);
            self.wind_initialized = true;
            self.last_airspeed_mps = Some(tas_mps);
            self.lane.innovation_ratio = clamp_f32(libm::sqrtf(nis), 0.0, 10.0);
            self.aux_stats.airspeed_accepted = self.aux_stats.airspeed_accepted.saturating_add(1);
        } else {
            self.aux_stats.airspeed_rejected = self.aux_stats.airspeed_rejected.saturating_add(1);
        }
        status
    }

    /// 合成侧滑伪观测（机体 Y 向相对气流为 0，`r_var` 单位 (m/s)²）
    pub fn fuse_sideslip(&mut self, r_var: f32) -> FusionStatus {
        if !self.extended_enabled || !r_var.is_finite() || r_var <= 1e-6 {
            return FusionStatus::RejectedInvalid;
        }
        let v_r = self.rel_air_ned();
        let min_tas = self.ext_cfg.airspeed_min_tas_mps;
        if v_r[0] * v_r[0] + v_r[1] * v_r[1] < min_tas * min_tas {
            return FusionStatus::RejectedInvalid;
        }
        let rt = transpose(&quat_to_dcm(&self.att_b2n));
        let v_b = mat3_mul_vec3(&rt, v_r);
        let sk = skew3(v_b);
        let h = [
            (0, sk[1][0]),
            (1, sk[1][1]),
            (2, sk[1][2]),
            (EKF3_IDX_VEL, rt[1][0]),
            (EKF3_IDX_VEL + 1, rt[1][1]),
            (EKF3_IDX_VEL + 2, rt[1][2]),
            (EKF3_IDX_WIND_NE, -rt[1][0]),
            (EKF3_IDX_WIND_NE + 1, -rt[1][1]),
        ];
        let gate = self.ext_cfg.sideslip_gate_sigma * self.ext_cfg.sideslip_gate_sigma;
        let before = self.current_snapshot();
        let status = self.scalar_update(&h, -v_b[1], r_var, gate);
        if status.is_accepted() {
            self.finish_update(&before);
            self.aux_stats.sideslip_accepted = self.aux_stats.sideslip_accepted.saturating_add(1);
        }
        status
    }
}
