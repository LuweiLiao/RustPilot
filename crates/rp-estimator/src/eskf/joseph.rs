//! 对称标量 Joseph 协方差更新、新息门限、误差状态注入与协方差/状态健康保护。

use rp_math::{clamp_f32, BodyFrd, RadPerSec, Vec3};

use super::{EskfCore, FusionStatus, IDX_BA, IDX_BG, IDX_POS, IDX_THETA, IDX_VEL, STATE_DIM};

impl EskfCore {
    pub(super) fn scalar_joseph_update_sparse(
        &mut self,
        h_nz: &[(usize, f32)],
        y: f32,
        r_var: f32,
        gate_nis_max: f32,
        enforce_bounds: bool,
    ) -> FusionStatus {
        if !y.is_finite() || !r_var.is_finite() || r_var <= 1e-12 || h_nz.is_empty() {
            return FusionStatus::RejectedInvalid;
        }

        // p_h = P * h^T（仅遍历非零观测项，气压/GNSS 为 1 项，重力/磁罗盘为 3 项）
        let mut p_h = [0.0f32; STATE_DIM];
        for (i, p_h_i) in p_h.iter_mut().enumerate() {
            let row = i * STATE_DIM;
            let mut sum = 0.0f32;
            for &(j, hj) in h_nz {
                sum += self.p[row + j] * hj;
            }
            *p_h_i = sum;
        }

        // S = h * P * h^T + R
        let mut h_p_h = 0.0f32;
        for &(j, hj) in h_nz {
            h_p_h += hj * p_h[j];
        }
        let s = h_p_h + r_var;
        if !s.is_finite() || s <= 1e-12 {
            return FusionStatus::RejectedInvalid;
        }

        let nis = (y * y) / s;
        if !nis.is_finite() || nis > gate_nis_max {
            return FusionStatus::RejectedInnovation { nis };
        }

        // 卡尔曼增益 k = P h^T / S、误差态 dx = k * y、以及 Joseph 辅助向量 a_h = (P - k p_h^T) h^T
        let inv_s = 1.0 / s;
        let mut k = [0.0f32; STATE_DIM];
        let mut dx = [0.0f32; STATE_DIM];
        let mut a_h = [0.0f32; STATE_DIM];
        for i in 0..STATE_DIM {
            let phi = p_h[i];
            let ki = phi * inv_s;
            k[i] = ki;
            dx[i] = ki * y;
            a_h[i] = phi - ki * h_p_h;
        }

        // 对称上三角原地 Joseph 更新（仅 120 项，零 225×4 字节栈缓冲）：
        // P+ = 0.5 * ((A - a_h k^T) + (A - a_h k^T)^T) + r k k^T
        for i in 0..STATE_DIM {
            let row = i * STATE_DIM;
            let ki = k[i];
            let phi = p_h[i];
            let ahi = a_h[i];
            let r_ki = r_var * ki;

            // 对角元 (i, i)
            let p_ii = self.p[row + i];
            self.p[row + i] = (p_ii - ki * phi) - ahi * ki + r_ki * ki;

            // 严格上三角 (i, j), j > i，并直接镜像到 (j, i)
            for j in (i + 1)..STATE_DIM {
                let p_ij = self.p[row + j];
                let kj = k[j];
                let aij = p_ij - ki * p_h[j];
                let aji = p_ij - kj * phi;
                let v = 0.5 * ((aij - ahi * kj) + (aji - a_h[j] * ki)) + r_ki * kj;
                self.p[row + j] = v;
                self.p[j * STATE_DIM + i] = v;
            }
        }

        // 注入名义状态并执行误差态重置
        self.inject_error_state(&dx);
        if enforce_bounds {
            self.enforce_covariance_bounds();
        }

        FusionStatus::Accepted { nis }
    }

    /// 将误差状态 `dx` 注入名义状态并清零误差态（含姿态切空间重置雅可比）
    fn inject_error_state(&mut self, dx: &[f32; STATE_DIM]) {
        // 限幅单步姿态修正以防止极端病态发散（单次最多 0.5 rad ≈ 28.6°）
        let dth = Vec3::<BodyFrd, RadPerSec>::new(
            clamp_f32(dx[IDX_THETA], -0.5, 0.5),
            clamp_f32(dx[IDX_THETA + 1], -0.5, 0.5),
            clamp_f32(dx[IDX_THETA + 2], -0.5, 0.5),
        );
        self.att_b2n = self.att_b2n.integrate_body_rate(dth, 1.0);

        self.vel_ned = Vec3::new(
            clamp_f32(self.vel_ned.x() + dx[IDX_VEL], -500.0, 500.0),
            clamp_f32(self.vel_ned.y() + dx[IDX_VEL + 1], -500.0, 500.0),
            clamp_f32(self.vel_ned.z() + dx[IDX_VEL + 2], -500.0, 500.0),
        );
        self.pos_ned = Vec3::new(
            clamp_f32(self.pos_ned.x() + dx[IDX_POS], -1e5, 1e5),
            clamp_f32(self.pos_ned.y() + dx[IDX_POS + 1], -1e5, 1e5),
            clamp_f32(self.pos_ned.z() + dx[IDX_POS + 2], -1e5, 1e5),
        );
        self.gyro_bias = Vec3::new(
            clamp_f32(self.gyro_bias.x() + dx[IDX_BG], -0.5, 0.5),
            clamp_f32(self.gyro_bias.y() + dx[IDX_BG + 1], -0.5, 0.5),
            clamp_f32(self.gyro_bias.z() + dx[IDX_BG + 2], -0.5, 0.5),
        );
        self.accel_bias = Vec3::new(
            clamp_f32(self.accel_bias.x() + dx[IDX_BA], -3.0, 3.0),
            clamp_f32(self.accel_bias.y() + dx[IDX_BA + 1], -3.0, 3.0),
            clamp_f32(self.accel_bias.z() + dx[IDX_BA + 2], -3.0, 3.0),
        );

        // 大姿态增量时应用 ESKF 重置雅可比 G_theta = I - 0.5 * [dtheta]_x 到 P 的前 3 行/列
        let dth_norm = dth.norm();
        if dth_norm > 0.01 {
            let g_th = [
                [1.0, 0.5 * dth.z(), -0.5 * dth.y()],
                [-0.5 * dth.z(), 1.0, 0.5 * dth.x()],
                [0.5 * dth.y(), -0.5 * dth.x(), 1.0],
            ];
            // 左乘 G 到前 3 行
            let mut rows03 = [[0.0f32; STATE_DIM]; 3];
            for (g_row, dst_row) in g_th.iter().zip(rows03.iter_mut()) {
                for (col, slot) in dst_row.iter_mut().enumerate() {
                    *slot = g_row[0] * self.p[col]
                        + g_row[1] * self.p[STATE_DIM + col]
                        + g_row[2] * self.p[2 * STATE_DIM + col];
                }
            }
            for (i, src_row) in rows03.iter().enumerate() {
                self.p[i * STATE_DIM..(i + 1) * STATE_DIM].copy_from_slice(src_row);
            }
            // 右乘 G^T 到前 3 列
            for row in 0..STATE_DIM {
                let r_off = row * STATE_DIM;
                let c0 = self.p[r_off];
                let c1 = self.p[r_off + 1];
                let c2 = self.p[r_off + 2];
                self.p[r_off] = c0 * g_th[0][0] + c1 * g_th[0][1] + c2 * g_th[0][2];
                self.p[r_off + 1] = c0 * g_th[1][0] + c1 * g_th[1][1] + c2 * g_th[1][2];
                self.p[r_off + 2] = c0 * g_th[2][0] + c1 * g_th[2][1] + c2 * g_th[2][2];
            }
        }
    }

    /// 对称化 + 对角线上下界保护 + 非对角线 Cauchy-Schwarz 相关性约束
    pub(super) fn enforce_covariance_bounds(&mut self) {
        const P_MIN: [f32; STATE_DIM] = [
            1e-6, 1e-6, 1e-6, // theta (rad^2)
            1e-5, 1e-5, 1e-5, // vel (m/s)^2
            1e-4, 1e-4, 1e-4, // pos (m^2)
            1e-9, 1e-9, 1e-9, // bg (rad/s)^2
            1e-7, 1e-7, 1e-7, // ba (m/s^2)^2
        ];
        const P_MAX: [f32; STATE_DIM] = [
            4.0, 4.0, 4.0, // theta
            400.0, 400.0, 400.0, // vel
            1e4, 1e4, 1e4, // pos
            0.25, 0.25, 0.25, // bg
            9.0, 9.0, 9.0, // ba
        ];

        // 1. 对角线限幅与 NaN 自愈
        let mut diag_sqrt = [0.0f32; STATE_DIM];
        for i in 0..STATE_DIM {
            let idx = i * STATE_DIM + i;
            let v = self.p[idx];
            let clamped = if v.is_finite() {
                clamp_f32(v, P_MIN[i], P_MAX[i])
            } else {
                P_MAX[i] * 0.1
            };
            self.p[idx] = clamped;
            diag_sqrt[i] = libm::sqrtf(clamped);
        }

        // 2. 强制对称化并满足 |P_ij| <= 0.995 * sqrt(P_ii * P_jj)
        for i in 0..STATE_DIM {
            for j in (i + 1)..STATE_DIM {
                let ij = i * STATE_DIM + j;
                let ji = j * STATE_DIM + i;
                let avg = 0.5 * (self.p[ij] + self.p[ji]);
                let lim = 0.995 * diag_sqrt[i] * diag_sqrt[j];
                let clean = if avg.is_finite() {
                    clamp_f32(avg, -lim, lim)
                } else {
                    0.0
                };
                self.p[ij] = clean;
                self.p[ji] = clean;
            }
        }
    }

    pub(super) fn is_state_finite(&self) -> bool {
        self.att_b2n.wxyz.iter().all(|v| v.is_finite())
            && self.vel_ned.is_finite()
            && self.pos_ned.is_finite()
            && self.gyro_bias.is_finite()
            && self.accel_bias.is_finite()
    }
}
