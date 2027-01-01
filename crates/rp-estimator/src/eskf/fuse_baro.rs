//! 气压高度融合（带新息门限检验与连续阶跃自恢复）。

use rp_math::clamp_f32;

use super::delay_buffer::DelayedStateSnapshot;
use super::{EskfCore, FusionStatus, IDX_POS, IDX_VEL, STATE_DIM};

impl EskfCore {
    /// 融合气压计相对/绝对高度观测（`alt_m` 向上为正，`r_var` 单位 m²）。
    ///
    /// 自动通过交叉协方差同步更新垂直位置 `p_z`、垂直速度 `v_z` 与加计 Z 轴零偏 `ba_z`。
    pub fn fuse_baro(&mut self, alt_m: f32, r_var: f32) -> FusionStatus {
        let reference = self.current_snapshot();
        self.fuse_baro_with_reference(&reference, alt_m, r_var)
    }

    /// 以参考名义状态 `reference`（当前或观测时刻插值）计算新息的气压融合内核
    pub(super) fn fuse_baro_with_reference(
        &mut self,
        reference: &DelayedStateSnapshot,
        alt_m: f32,
        r_var: f32,
    ) -> FusionStatus {
        let before = self.current_snapshot();
        let status = self.fuse_baro_inner(reference.pos_ned.z(), alt_m, r_var);
        if status.is_accepted() {
            self.commit_history_correction(&before);
        }
        status
    }

    fn fuse_baro_inner(&mut self, ref_pos_z: f32, alt_m: f32, r_var: f32) -> FusionStatus {
        if !alt_m.is_finite() || !r_var.is_finite() || r_var <= 1e-6 {
            self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }

        // 观测方程：z = -p_z + baro_alt_offset_m  =>  H[IDX_POS + 2] = -1.0
        let h_nz = [(IDX_POS + 2, -1.0f32)];

        // 若 GNSS 正在活跃融合，慢速跟踪气压与 GNSS 的零点漂移，避免两者拉锯
        if self.gnss_active && self.baro_initialized {
            let target_offset = alt_m - (-ref_pos_z);
            let alpha = clamp_f32(0.02 / self.config.baro_bias_tau_s.max(1.0), 0.0005, 0.05);
            self.baro_alt_offset_m += alpha * (target_offset - self.baro_alt_offset_m);
        }

        let predicted_alt = -ref_pos_z + self.baro_alt_offset_m;
        let y = alt_m - predicted_alt;
        let gate_sq = self.config.baro_gate_sigma * self.config.baro_gate_sigma;

        // 首帧直接宽门限对齐，防止初始高度大偏置被门限锁死
        let eff_gate_sq = if !self.baro_initialized { 1e6 } else { gate_sq };

        let status = self.scalar_joseph_update_sparse(&h_nz, y, r_var, eff_gate_sq, true);
        match status {
            FusionStatus::Accepted { nis } => {
                self.baro_initialized = true;
                self.last_baro_alt_m = alt_m;
                self.baro_reject_streak = 0;
                self.stats.baro_accepted = self.stats.baro_accepted.saturating_add(1);
                self.lane.innovation_ratio = clamp_f32(libm::sqrtf(nis.max(0.0)), 0.0, 10.0);
                status
            }
            FusionStatus::RejectedInnovation { .. } => {
                self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
                // 检查连续拒收读数是否彼此自洽（真实高度阶跃而非随机野值）
                if self.baro_reject_streak == 0
                    || libm::fabsf(alt_m - self.baro_pending_alt_m) < 3.0
                {
                    self.baro_reject_streak = self.baro_reject_streak.saturating_add(1);
                    self.baro_pending_alt_m = alt_m;
                } else {
                    self.baro_reject_streak = 1;
                    self.baro_pending_alt_m = alt_m;
                }

                // 连续一致新息超过阈值时，适度膨胀垂直位置/速度协方差以平滑重锁定
                if self.baro_reject_streak >= self.config.max_consecutive_baro_rejects {
                    let dz = alt_m - (-ref_pos_z + self.baro_alt_offset_m);
                    let inflate = (dz * dz).clamp(25.0, 2500.0);
                    let pz_idx = (IDX_POS + 2) * STATE_DIM + (IDX_POS + 2);
                    let vz_idx = (IDX_VEL + 2) * STATE_DIM + (IDX_VEL + 2);
                    self.p[pz_idx] = self.p[pz_idx].max(inflate);
                    self.p[vz_idx] = self.p[vz_idx].max(9.0);
                    self.baro_reject_streak = 0;
                    let retry =
                        self.scalar_joseph_update_sparse(&h_nz, y, r_var, gate_sq * 4.0, true);
                    if retry.is_accepted() {
                        self.baro_initialized = true;
                        self.last_baro_alt_m = alt_m;
                        self.stats.baro_accepted = self.stats.baro_accepted.saturating_add(1);
                    }
                    return retry;
                }
                status
            }
            _ => {
                self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
                status
            }
        }
    }
}
