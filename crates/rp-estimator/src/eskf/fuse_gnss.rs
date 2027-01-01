//! GNSS 三维位置与速度融合。

use rp_math::{clamp_f32, Meters, Mps, Vec3, WorldNed};

use super::delay_buffer::DelayedStateSnapshot;
use super::{EskfCore, FusionStatus, IDX_POS, IDX_VEL, STATE_DIM};

impl EskfCore {
    /// 融合 GNSS 三维 NED 位置与速度观测（`r_pos` 单位 m²，`r_vel` 单位 (m/s)²）。
    ///
    /// 采用对角观测等价的顺序标量 Joseph 更新，同时抑制野值并自然观测水平姿态与加计零偏。
    /// 观测视为当前时刻有效；带延迟的 GNSS 请使用 [`Self::fuse_gnss_pos_vel_at`]。
    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        r_pos: f32,
        r_vel: f32,
    ) -> FusionStatus {
        let reference = self.current_snapshot();
        self.fuse_gnss_with_reference(&reference, pos_ned, vel_ned, r_pos, r_vel)
    }

    /// 以参考名义状态 `reference`（当前或观测时刻插值）计算新息的 GNSS 融合内核。
    ///
    /// 顺序标量更新中，第 k 轴新息为 $y_k = z_k - \hat x_k(t_{obs}) - (\hat x_k - \hat x_k^{-})$，
    /// 其中最后一项是本轮前序标量更新已经注入的修正量。
    pub(super) fn fuse_gnss_with_reference(
        &mut self,
        reference: &DelayedStateSnapshot,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        r_pos: f32,
        r_vel: f32,
    ) -> FusionStatus {
        let before = self.current_snapshot();
        if !pos_ned.is_finite()
            || !vel_ned.is_finite()
            || !r_pos.is_finite()
            || !r_vel.is_finite()
            || r_pos <= 1e-6
            || r_vel <= 1e-6
        {
            self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }

        let pos_gate_sq = self.config.gnss_pos_gate_sigma * self.config.gnss_pos_gate_sigma;
        let vel_gate_sq = self.config.gnss_vel_gate_sigma * self.config.gnss_vel_gate_sigma;

        // 预检位置与速度单轴最大 NIS，防止单帧多路径跳变部分污染状态
        let mut max_pos_nis = 0.0f32;
        let mut max_vel_nis = 0.0f32;
        for axis in 0..3 {
            let y_p = pos_ned.raw[axis] - reference.pos_ned.raw[axis];
            let s_p = self.p[(IDX_POS + axis) * STATE_DIM + (IDX_POS + axis)] + r_pos;
            let nis_p = (y_p * y_p) / s_p.max(1e-9);
            if nis_p > max_pos_nis {
                max_pos_nis = nis_p;
            }

            let y_v = vel_ned.raw[axis] - reference.vel_ned.raw[axis];
            let s_v = self.p[(IDX_VEL + axis) * STATE_DIM + (IDX_VEL + axis)] + r_vel;
            let nis_v = (y_v * y_v) / s_v.max(1e-9);
            if nis_v > max_vel_nis {
                max_vel_nis = nis_v;
            }
        }

        // 首次 GNSS 锁定直接采用大协方差宽门限接入
        let first_lock = !self.gnss_active && self.stats.gnss_accepted == 0;
        if !first_lock && (max_pos_nis > pos_gate_sq || max_vel_nis > vel_gate_sq) {
            self.gnss_reject_streak = self.gnss_reject_streak.saturating_add(1);
            if self.gnss_reject_streak < self.config.max_consecutive_gnss_rejects {
                self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
                return FusionStatus::RejectedInnovation {
                    nis: max_pos_nis.max(max_vel_nis),
                };
            }
            // 连续长时间失锁后重锁定：适度膨胀位置/速度方差
            for axis in 0..3 {
                let pi = (IDX_POS + axis) * STATE_DIM + (IDX_POS + axis);
                let vi = (IDX_VEL + axis) * STATE_DIM + (IDX_VEL + axis);
                self.p[pi] = self.p[pi].max(100.0);
                self.p[vi] = self.p[vi].max(25.0);
            }
            self.gnss_reject_streak = 0;
        }

        if first_lock {
            for axis in 0..3 {
                let pi = (IDX_POS + axis) * STATE_DIM + (IDX_POS + axis);
                let vi = (IDX_VEL + axis) * STATE_DIM + (IDX_VEL + axis);
                let dp = pos_ned.raw[axis] - reference.pos_ned.raw[axis];
                let dv = vel_ned.raw[axis] - reference.vel_ned.raw[axis];
                self.p[pi] = self.p[pi].max(dp * dp + r_pos * 4.0);
                self.p[vi] = self.p[vi].max(dv * dv + r_vel * 4.0);
            }
        }

        let eff_pos_gate = if first_lock { 1e6 } else { pos_gate_sq * 2.0 };
        let eff_vel_gate = if first_lock { 1e6 } else { vel_gate_sq * 2.0 };

        let mut worst_nis = 0.0f32;
        let mut any_accepted = false;

        // 顺序融合 3 轴速度（最先提供水平倾角与加计零偏可观性）
        for axis in 0..3 {
            let h_nz = [(IDX_VEL + axis, 1.0f32)];
            let applied = self.vel_ned.raw[axis] - before.vel_ned.raw[axis];
            let y = vel_ned.raw[axis] - reference.vel_ned.raw[axis] - applied;
            if let FusionStatus::Accepted { nis } =
                self.scalar_joseph_update_sparse(&h_nz, y, r_vel, eff_vel_gate, false)
            {
                any_accepted = true;
                if nis > worst_nis {
                    worst_nis = nis;
                }
            }
        }

        // 顺序融合 3 轴位置
        for axis in 0..3 {
            let h_nz = [(IDX_POS + axis, 1.0f32)];
            let applied = self.pos_ned.raw[axis] - before.pos_ned.raw[axis];
            let y = pos_ned.raw[axis] - reference.pos_ned.raw[axis] - applied;
            if let FusionStatus::Accepted { nis } =
                self.scalar_joseph_update_sparse(&h_nz, y, r_pos, eff_pos_gate, false)
            {
                any_accepted = true;
                if nis > worst_nis {
                    worst_nis = nis;
                }
            }
        }

        if any_accepted {
            self.enforce_covariance_bounds();
            self.commit_history_correction(&before);
            self.gnss_active = true;
            self.gnss_last_fuse_us = self.timestamp;
            self.gnss_reject_streak = 0;
            self.stats.gnss_accepted = self.stats.gnss_accepted.saturating_add(1);
            self.lane.innovation_ratio = clamp_f32(libm::sqrtf(worst_nis.max(0.0)), 0.0, 10.0);
            FusionStatus::Accepted { nis: worst_nis }
        } else {
            self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
            FusionStatus::RejectedInnovation {
                nis: max_pos_nis.max(max_vel_nis),
            }
        }
    }
}
