//! 24 态 GNSS 位置/速度与气压高度融合（当前时刻与时间对齐延迟两种入口）。
//!
//! 观测 $h(\mathbf x) = \mathbf p$ 或 $\mathbf v$（$H$ 为单位选择行），$-p_z + b_{baro}$ 为气压高度。
//! 由于 $P$ 全耦合，这些观测也会经互协方差修正姿态、零偏、风速和地形。

use rp_bus::TimestampUs;
use rp_math::{clamp_f32, Meters, Mps, Vec3, WorldNed};

use super::{Eskf3Core, EKF3_IDX_POS, EKF3_IDX_VEL, EKF3_STATE_DIM as N};
use crate::eskf::DelayedStateSnapshot;
use crate::FusionStatus;

impl Eskf3Core {
    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        let reference = self.current_snapshot();
        self.fuse_gnss_ref(&reference, pos_ned, vel_ned, pos_var, vel_var)
    }

    /// 时间对齐延迟 GNSS 融合：新息 $y = z - h(\hat{\mathbf x}(t_{obs}))$
    pub fn fuse_gnss_pos_vel_at(
        &mut self,
        obs_time: TimestampUs,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        let reference = self.state_at(obs_time);
        self.fuse_gnss_ref(&reference, pos_ned, vel_ned, pos_var, vel_var)
    }

    fn p_diag(&self, i: usize) -> f32 {
        self.covariance[i * N + i]
    }

    fn fuse_gnss_ref(
        &mut self,
        reference: &DelayedStateSnapshot,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        r_pos: f32,
        r_vel: f32,
    ) -> FusionStatus {
        let valid = pos.is_finite()
            && vel.is_finite()
            && r_pos.is_finite()
            && r_vel.is_finite()
            && r_pos > 1e-6
            && r_vel > 1e-6;
        if !valid {
            self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        let pos_gate = self.config.gnss_pos_gate_sigma * self.config.gnss_pos_gate_sigma;
        let vel_gate = self.config.gnss_vel_gate_sigma * self.config.gnss_vel_gate_sigma;
        let mut max_pos_nis = 0.0f32;
        let mut max_vel_nis = 0.0f32;
        for a in 0..3 {
            let yp = pos.raw[a] - reference.pos_ned.raw[a];
            let yv = vel.raw[a] - reference.vel_ned.raw[a];
            max_pos_nis = max_pos_nis.max(yp * yp / (self.p_diag(EKF3_IDX_POS + a) + r_pos));
            max_vel_nis = max_vel_nis.max(yv * yv / (self.p_diag(EKF3_IDX_VEL + a) + r_vel));
        }
        let first_lock = !self.gnss.active && self.stats.gnss_accepted == 0;
        if !first_lock && (max_pos_nis > pos_gate || max_vel_nis > vel_gate) {
            self.gnss.reject_streak = self.gnss.reject_streak.saturating_add(1);
            if self.gnss.reject_streak < self.config.max_consecutive_gnss_rejects {
                self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
                return FusionStatus::RejectedInnovation {
                    nis: max_pos_nis.max(max_vel_nis),
                };
            }
            for a in 0..3 {
                let pi = (EKF3_IDX_POS + a) * (N + 1);
                let vi = (EKF3_IDX_VEL + a) * (N + 1);
                self.covariance[pi] = self.covariance[pi].max(100.0);
                self.covariance[vi] = self.covariance[vi].max(25.0);
            }
            self.gnss.reject_streak = 0;
        }
        if first_lock {
            for a in 0..3 {
                let dp = pos.raw[a] - reference.pos_ned.raw[a];
                let dv = vel.raw[a] - reference.vel_ned.raw[a];
                let pi = (EKF3_IDX_POS + a) * (N + 1);
                let vi = (EKF3_IDX_VEL + a) * (N + 1);
                self.covariance[pi] = self.covariance[pi].max(dp * dp + 4.0 * r_pos);
                self.covariance[vi] = self.covariance[vi].max(dv * dv + 4.0 * r_vel);
            }
        }
        let eff_pos = if first_lock { 1e6 } else { 2.0 * pos_gate };
        let eff_vel = if first_lock { 1e6 } else { 2.0 * vel_gate };

        let before = self.current_snapshot();
        let mut worst = 0.0f32;
        let mut any = false;
        for (base, z, r, gate) in [
            (EKF3_IDX_VEL, vel.raw, r_vel, eff_vel),
            (EKF3_IDX_POS, pos.raw, r_pos, eff_pos),
        ] {
            for (a, z_a) in z.iter().enumerate() {
                let (cur, prev, refv) = if base == EKF3_IDX_VEL {
                    (
                        self.vel_ned.raw[a],
                        before.vel_ned.raw[a],
                        reference.vel_ned.raw[a],
                    )
                } else {
                    (
                        self.pos_ned.raw[a],
                        before.pos_ned.raw[a],
                        reference.pos_ned.raw[a],
                    )
                };
                let y = z_a - refv - (cur - prev);
                if let FusionStatus::Accepted { nis } =
                    self.scalar_update(&[(base + a, 1.0)], y, r, gate)
                {
                    any = true;
                    worst = worst.max(nis);
                }
            }
        }
        if !any {
            self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
            return FusionStatus::RejectedInnovation {
                nis: max_pos_nis.max(max_vel_nis),
            };
        }
        self.finish_update(&before);
        self.gnss.active = true;
        self.gnss.last_fuse_us = self.timestamp;
        self.gnss.reject_streak = 0;
        self.stats.gnss_accepted = self.stats.gnss_accepted.saturating_add(1);
        self.lane.innovation_ratio = clamp_f32(libm::sqrtf(worst), 0.0, 10.0);
        FusionStatus::Accepted { nis: worst }
    }

    pub fn fuse_baro(&mut self, altitude_m: f32, variance: f32) -> FusionStatus {
        let reference = self.current_snapshot();
        self.fuse_baro_ref(&reference, altitude_m, variance)
    }

    /// 时间对齐延迟气压融合
    pub fn fuse_baro_at(
        &mut self,
        obs_time: TimestampUs,
        altitude_m: f32,
        variance: f32,
    ) -> FusionStatus {
        let reference = self.state_at(obs_time);
        self.fuse_baro_ref(&reference, altitude_m, variance)
    }

    fn fuse_baro_ref(
        &mut self,
        reference: &DelayedStateSnapshot,
        alt_m: f32,
        r_var: f32,
    ) -> FusionStatus {
        if !alt_m.is_finite() || !r_var.is_finite() || r_var <= 1e-6 {
            self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }
        let ref_alt = -reference.pos_ned.z();
        if self.gnss.active && self.baro.initialized {
            let alpha = clamp_f32(0.02 / self.config.baro_bias_tau_s.max(1.0), 0.0005, 0.05);
            self.baro.offset_m += alpha * ((alt_m - ref_alt) - self.baro.offset_m);
        }
        let h = [(EKF3_IDX_POS + 2, -1.0f32)];
        let y = alt_m - (ref_alt + self.baro.offset_m);
        let gate = self.config.baro_gate_sigma * self.config.baro_gate_sigma;
        let eff_gate = if self.baro.initialized { gate } else { 1e6 };
        let before = self.current_snapshot();
        let mut status = self.scalar_update(&h, y, r_var, eff_gate);

        if let FusionStatus::RejectedInnovation { .. } = status {
            self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
            let consistent = libm::fabsf(alt_m - self.baro.pending_alt_m) < 3.0;
            self.baro.reject_streak = if self.baro.reject_streak == 0 || consistent {
                self.baro.reject_streak.saturating_add(1)
            } else {
                1
            };
            self.baro.pending_alt_m = alt_m;
            if self.baro.reject_streak < self.config.max_consecutive_baro_rejects {
                return status;
            }
            let pz = (EKF3_IDX_POS + 2) * (N + 1);
            let vz = (EKF3_IDX_VEL + 2) * (N + 1);
            self.covariance[pz] = self.covariance[pz].max((y * y).clamp(25.0, 2500.0));
            self.covariance[vz] = self.covariance[vz].max(9.0);
            self.baro.reject_streak = 0;
            status = self.scalar_update(&h, y, r_var, 4.0 * gate);
            if !status.is_accepted() {
                return status;
            }
        } else if !status.is_accepted() {
            self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
            return status;
        } else {
            self.baro.reject_streak = 0;
        }
        self.finish_update(&before);
        self.baro.initialized = true;
        self.stats.baro_accepted = self.stats.baro_accepted.saturating_add(1);
        if let FusionStatus::Accepted { nis } = status {
            self.lane.innovation_ratio = clamp_f32(libm::sqrtf(nis.max(0.0)), 0.0, 10.0);
        }
        status
    }
}
