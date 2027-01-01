//! 24×24 全耦合误差协方差：状态转移传播、对称标量 Joseph 更新、姿态重置雅可比与数值界保护。
//!
//! 误差状态 $\delta\mathbf x = [\delta\boldsymbol\theta, \delta\mathbf v, \delta\mathbf p, \delta\mathbf b_g, \delta\mathbf b_a,
//! \delta\mathbf w_{ne}, \delta\mathbf m_e, \delta\mathbf m_b, \delta h_t]^T \in \mathbb R^{24}$。
//! 离散状态转移 $F = \mathrm{blkdiag}(F_{15}, I_9)$，其中
//! - $F_{\theta\theta} = \mathrm{Exp}(-\boldsymbol\omega\Delta t)$，$F_{\theta b_g} = -I\Delta t$；
//! - $F_{v\theta} = -R[\mathbf a]_\times\Delta t$，$F_{v b_a} = -R\Delta t$；
//! - $F_{p v} = I\Delta t$，$F_{p\theta} = -R[\mathbf a]_\times\Delta t^2/2$，$F_{p b_a} = -R\Delta t^2/2$。
//!
//! 扩展状态为随机游走，其与核心状态的互协方差由观测更新建立，再经 $F$ 传播：
//! $P_{core,ext}^+ = F_{15} P_{core,ext}$。传播使用 $FPF^T = F (FP)^T$（$P$ 对称），
//! 只需对 48 个列向量施加稀疏的 $F$ 乘法。

use rp_math::clamp_f32;

use super::{EKF3_COV_LEN, EKF3_STATE_DIM as N};
use crate::eskf::math::{exp_so3, mat3_mul, skew3};
use crate::FusionStatus;

const IDX_TH: usize = 0;
const IDX_V: usize = 3;
const IDX_P: usize = 6;
const IDX_BG: usize = 9;
const IDX_BA: usize = 12;
/// 扩展状态起始索引
pub(super) const IDX_EXT: usize = 15;

/// 对角线下界（防止协方差塌缩失去可塑性）
const P_MIN: [f32; N] = [
    1e-6, 1e-6, 1e-6, 1e-5, 1e-5, 1e-5, 1e-4, 1e-4, 1e-4, 1e-9, 1e-9, 1e-9, 1e-7, 1e-7, 1e-7, 1e-4,
    1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4,
];
/// 对角线上界（防止发散溢出）
const P_MAX: [f32; N] = [
    4.0, 4.0, 4.0, 400.0, 400.0, 400.0, 1e4, 1e4, 1e4, 0.25, 0.25, 0.25, 9.0, 9.0, 9.0, 400.0,
    400.0, 2500.0, 2500.0, 2500.0, 2500.0, 2500.0, 2500.0, 1e4,
];

/// 一步传播所需的 $F_{15}$ 稀疏非零块
pub(super) struct TransitionBlocks {
    f00: [[f32; 3]; 3],
    f10: [[f32; 3]; 3],
    f20: [[f32; 3]; 3],
    f14: [[f32; 3]; 3],
    f24: [[f32; 3]; 3],
    dt: f32,
}

impl TransitionBlocks {
    pub(super) fn new(r: &[[f32; 3]; 3], omega: [f32; 3], accel: [f32; 3], dt: f32) -> Self {
        let f00 = exp_so3([-omega[0] * dt, -omega[1] * dt, -omega[2] * dt]);
        let r_askew = mat3_mul(r, &skew3(accel));
        let half_dt2 = 0.5 * dt * dt;
        let mut blk = Self {
            f00,
            f10: [[0.0; 3]; 3],
            f20: [[0.0; 3]; 3],
            f14: [[0.0; 3]; 3],
            f24: [[0.0; 3]; 3],
            dt,
        };
        for i in 0..3 {
            for j in 0..3 {
                blk.f10[i][j] = -r_askew[i][j] * dt;
                blk.f20[i][j] = -r_askew[i][j] * half_dt2;
                blk.f14[i][j] = -r[i][j] * dt;
                blk.f24[i][j] = -r[i][j] * half_dt2;
            }
        }
        blk
    }

    /// 计算 $F \mathbf x$（扩展状态与零偏行为恒等映射）
    fn apply(&self, x: &[f32; N]) -> [f32; N] {
        let mut y = *x;
        let th = [x[IDX_TH], x[IDX_TH + 1], x[IDX_TH + 2]];
        let ba = [x[IDX_BA], x[IDX_BA + 1], x[IDX_BA + 2]];
        let dot = |m: &[[f32; 3]; 3], i: usize, v: &[f32; 3]| {
            m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]
        };
        for i in 0..3 {
            y[IDX_TH + i] = dot(&self.f00, i, &th) - self.dt * x[IDX_BG + i];
            y[IDX_V + i] = x[IDX_V + i] + dot(&self.f10, i, &th) + dot(&self.f14, i, &ba);
            y[IDX_P + i] = x[IDX_P + i]
                + self.dt * x[IDX_V + i]
                + dot(&self.f20, i, &th)
                + dot(&self.f24, i, &ba);
        }
        y
    }
}

/// `P <- F P F^T + diag(q)`
pub(super) fn propagate(p: &mut [f32; EKF3_COV_LEN], blk: &TransitionBlocks, q: &[f32; N]) {
    // A = F P：逐列施加 F，按行存储 A^T（即 a_t[col] = F * P[:, col]）
    let mut a_t = [[0.0f32; N]; N];
    for (col, dst) in a_t.iter_mut().enumerate() {
        let mut c = [0.0f32; N];
        for (row, slot) in c.iter_mut().enumerate() {
            *slot = p[row * N + col];
        }
        *dst = blk.apply(&c);
    }
    // P' = F A^T：A^T 的第 j 列为 A 的第 j 行 = (a_t[k][j])_k
    for j in 0..N {
        let mut c = [0.0f32; N];
        for (k, slot) in c.iter_mut().enumerate() {
            *slot = a_t[k][j];
        }
        let col = blk.apply(&c);
        for (i, v) in col.iter().enumerate() {
            p[i * N + j] = *v;
        }
    }
    for (i, qi) in q.iter().enumerate() {
        p[i * N + i] += *qi;
    }
}

/// 对称标量 Joseph 更新 $P^+ = (I-kh)P(I-kh)^T + r\,kk^T$（仅遍历稀疏观测项）。
///
/// 通过门限时返回 `(nis, dx)`，其中 `dx = k y` 为误差态修正量。
pub(super) fn joseph_scalar(
    p: &mut [f32; EKF3_COV_LEN],
    h_nz: &[(usize, f32)],
    y: f32,
    r_var: f32,
    gate_nis_max: f32,
) -> Result<(f32, [f32; N]), FusionStatus> {
    if !y.is_finite() || !r_var.is_finite() || r_var <= 1e-12 || h_nz.is_empty() {
        return Err(FusionStatus::RejectedInvalid);
    }
    if h_nz.iter().any(|&(j, hj)| j >= N || !hj.is_finite()) {
        return Err(FusionStatus::RejectedInvalid);
    }
    let mut p_h = [0.0f32; N];
    for (i, slot) in p_h.iter_mut().enumerate() {
        let row = i * N;
        *slot = h_nz.iter().map(|&(j, hj)| p[row + j] * hj).sum();
    }
    let h_p_h: f32 = h_nz.iter().map(|&(j, hj)| hj * p_h[j]).sum();
    let s = h_p_h + r_var;
    if !s.is_finite() || s <= 1e-12 {
        return Err(FusionStatus::RejectedInvalid);
    }
    let nis = y * y / s;
    if !nis.is_finite() || nis > gate_nis_max {
        return Err(FusionStatus::RejectedInnovation { nis });
    }
    let inv_s = 1.0 / s;
    let mut k = [0.0f32; N];
    let mut dx = [0.0f32; N];
    let mut a_h = [0.0f32; N];
    for i in 0..N {
        k[i] = p_h[i] * inv_s;
        dx[i] = k[i] * y;
        a_h[i] = p_h[i] - k[i] * h_p_h;
    }
    for i in 0..N {
        let row = i * N;
        let (ki, phi, ahi) = (k[i], p_h[i], a_h[i]);
        let r_ki = r_var * ki;
        p[row + i] = (p[row + i] - ki * phi) - ahi * ki + r_ki * ki;
        for j in (i + 1)..N {
            let p_ij = p[row + j];
            let kj = k[j];
            let aij = p_ij - ki * p_h[j];
            let aji = p_ij - kj * phi;
            let v = 0.5 * ((aij - ahi * kj) + (aji - a_h[j] * ki)) + r_ki * kj;
            p[row + j] = v;
            p[j * N + i] = v;
        }
    }
    Ok((nis, dx))
}

/// 姿态注入后的 ESKF 重置雅可比 $G = I - \tfrac12[\delta\boldsymbol\theta]_\times$：$P \leftarrow G P G^T$（仅前 3 行/列）
pub(super) fn apply_theta_reset(p: &mut [f32; EKF3_COV_LEN], dth: [f32; 3]) {
    let g = [
        [1.0, 0.5 * dth[2], -0.5 * dth[1]],
        [-0.5 * dth[2], 1.0, 0.5 * dth[0]],
        [0.5 * dth[1], -0.5 * dth[0], 1.0],
    ];
    let mut rows = [[0.0f32; N]; 3];
    for (g_row, dst) in g.iter().zip(rows.iter_mut()) {
        for (col, slot) in dst.iter_mut().enumerate() {
            *slot = g_row[0] * p[col] + g_row[1] * p[N + col] + g_row[2] * p[2 * N + col];
        }
    }
    for (i, src) in rows.iter().enumerate() {
        p[i * N..(i + 1) * N].copy_from_slice(src);
    }
    for row in 0..N {
        let o = row * N;
        let c = [p[o], p[o + 1], p[o + 2]];
        for (i, g_row) in g.iter().enumerate() {
            p[o + i] = c[0] * g_row[0] + c[1] * g_row[1] + c[2] * g_row[2];
        }
    }
}

/// 对称化 + 对角线上下界 + 非对角 Cauchy-Schwarz 限幅 $|P_{ij}| \le 0.995\sqrt{P_{ii}P_{jj}}$
pub(super) fn enforce_bounds(p: &mut [f32; EKF3_COV_LEN]) {
    let mut sd = [0.0f32; N];
    for i in 0..N {
        let idx = i * N + i;
        let v = p[idx];
        let c = if v.is_finite() {
            clamp_f32(v, P_MIN[i], P_MAX[i])
        } else {
            P_MAX[i] * 0.1
        };
        p[idx] = c;
        sd[i] = libm::sqrtf(c);
    }
    for i in 0..N {
        for j in (i + 1)..N {
            let avg = 0.5 * (p[i * N + j] + p[j * N + i]);
            let lim = 0.995 * sd[i] * sd[j];
            let v = if avg.is_finite() {
                clamp_f32(avg, -lim, lim)
            } else {
                0.0
            };
            p[i * N + j] = v;
            p[j * N + i] = v;
        }
    }
}

/// 清除扩展状态与核心状态（及扩展状态之间）的互协方差，保留对角线
pub(super) fn decouple_extended(p: &mut [f32; EKF3_COV_LEN]) {
    for i in IDX_EXT..N {
        for j in 0..N {
            if i != j {
                p[i * N + j] = 0.0;
                p[j * N + i] = 0.0;
            }
        }
    }
}

/// 把状态 `idx` 的方差抬升到至少 `var`，并清除其互协方差（用于状态重新初始化）
pub(super) fn reset_state_variance(p: &mut [f32; EKF3_COV_LEN], idx: usize, var: f32) {
    for j in 0..N {
        p[idx * N + j] = 0.0;
        p[j * N + idx] = 0.0;
    }
    p[idx * N + idx] = var;
}
