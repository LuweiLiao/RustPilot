//! 单一职责：效率矩阵分配器的纯 `f32` 数值核心（健康掩码阻尼伪逆、Cholesky 秩检测、去饱和增益）。
//!
//! 全部运算在栈上完成，零堆分配；伪逆求解为 `O(16 + 16 N)` 次乘加，仅在掩码或 `B` 变化时调用。

/// 伪逆求解结果：保留了哪些控制轴
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PinvMode {
    /// 滚转、俯仰、偏航、推力四轴全部可控
    Full,
    /// 剩余电机无法产生独立偏航力矩（如四旋翼单发失效）：放弃偏航，保滚转/俯仰/推力
    NoYaw,
    /// 剩余电机连滚转/俯仰/推力都无法独立控制（如四旋翼双发失效）
    Degenerate,
}

/// Cholesky 主元相对阈值：扣除阻尼后的主元低于对角元的该比例即视为秩亏
const RANK_TOL: f32 = 1e-3;

/// 去饱和方向分量的相对忽略阈值
const D_REL_TOL: f32 = 1e-3;

/// 消元顺序：滚转、俯仰、推力、偏航。偏航放在最后，秩亏时只丢偏航。
const AXIS_ORDER: [usize; 4] = [0, 1, 3, 2];

/// 计算健康掩码下的阻尼 Moore-Penrose 伪逆 `P = B_a^T (B_a B_a^T + lambda I)^-1`。
///
/// - `B_a` 为 `B` 中失效电机列清零后的矩阵；失效电机对应的 `P` 行恒为 0。
/// - `damping` 为相对阻尼系数，实际 `lambda = damping * trace(B_a B_a^T) / 4`，与 `B` 的量纲无关。
/// - 偏航主元秩亏时退化为三轴 `[roll, pitch, thrust]` 求解，`P` 的偏航列置 0。
pub fn build_pinv<const N: usize>(
    b: &[[f32; N]; 4],
    healthy_mask: u16,
    damping: f32,
    pinv: &mut [[f32; 4]; N],
) -> PinvMode {
    let mut b_a = *b;
    for row in b_a.iter_mut() {
        for (i, slot) in row.iter_mut().enumerate() {
            if i >= 16 || (healthy_mask & (1u16 << i)) == 0 {
                *slot = 0.0;
            }
        }
    }

    let mut gram = [[0.0f32; 4]; 4];
    for j in 0..4 {
        for k in 0..4 {
            gram[j][k] = dot(&b_a[j], &b_a[k]);
        }
    }
    let trace = gram[0][0] + gram[1][1] + gram[2][2] + gram[3][3];
    *pinv = [[0.0; 4]; N];
    if !trace.is_finite() || trace <= 1e-12 {
        return PinvMode::Degenerate;
    }
    let lam = damping.max(0.0) * trace * 0.25;

    // 按 AXIS_ORDER 置换后的 Cholesky 分解 L L^T = G + lambda I
    let mut l = [[0.0f32; 4]; 4];
    let mut kept = 0usize;
    for j in 0..4 {
        let gj = gram[AXIS_ORDER[j]][AXIS_ORDER[j]];
        let d = gj + lam - dot(&l[j][..j], &l[j][..j]);
        if !d.is_finite() || gj <= 1e-6 * trace || (d - lam) <= RANK_TOL * gj {
            break;
        }
        l[j][j] = libm::sqrtf(d);
        for i in (j + 1)..4 {
            let s = gram[AXIS_ORDER[i]][AXIS_ORDER[j]] - dot(&l[i][..j], &l[j][..j]);
            l[i][j] = s / l[j][j];
        }
        kept += 1;
    }

    let mode = match kept {
        4 => PinvMode::Full,
        3 => PinvMode::NoYaw,
        _ => {
            // 姿态不可控：退化为仅推力的最小范数解，把集体推力均摊给剩余健康电机
            let t_norm = gram[3][3];
            if t_norm > 1e-9 {
                for (i, row) in pinv.iter_mut().enumerate() {
                    row[3] = b_a[3][i] / t_norm;
                }
            }
            return PinvMode::Degenerate;
        }
    };

    // 对每台电机求解 (G + lambda I) x = B_a[:, i]，得到 P 的第 i 行
    for (i, row) in pinv.iter_mut().enumerate() {
        let mut y = [0.0f32; 4];
        for r in 0..kept {
            let mut s = b_a[AXIS_ORDER[r]][i];
            for k in 0..r {
                s -= l[r][k] * y[k];
            }
            y[r] = s / l[r][r];
        }
        let mut x = [0.0f32; 4];
        for r in (0..kept).rev() {
            let mut s = y[r];
            for k in (r + 1)..kept {
                s -= l[k][r] * x[k];
            }
            x[r] = s / l[r][r];
        }
        for r in 0..kept {
            row[AXIS_ORDER[r]] = x[r];
        }
    }
    mode
}

/// 计算沿方向 `d` 把 `u` 推回 `[u_min, u_max]` 所需的增益（PX4 `computeDesaturationGain` 同款）。
///
/// 对每个越界执行器求出使其恰好回到边界的增益，返回最负与最正增益之和；
/// `|d_i| < D_REL_TOL * max|d|` 的执行器（含失效电机）不参与。
pub fn desaturation_gain<const N: usize>(
    d: &[f32; N],
    u: &[f32; N],
    u_min: &[f32; N],
    u_max: &[f32; N],
) -> f32 {
    // 阻尼伪逆会在"理论为 0"的分量上留下 ~lambda 量级的残差，必须用相对阈值忽略，
    // 否则极小分量会求出巨大增益，把其余电机整体推饱和
    let mut d_max = 0.0f32;
    for &di in d.iter() {
        d_max = d_max.max(libm::fabsf(di));
    }
    if d_max < 1e-6 {
        return 0.0;
    }
    let d_tol = D_REL_TOL * d_max;
    let mut k_min = 0.0f32;
    let mut k_max = 0.0f32;
    for i in 0..N {
        if libm::fabsf(d[i]) < d_tol {
            continue;
        }
        let k = if u[i] < u_min[i] {
            (u_min[i] - u[i]) / d[i]
        } else if u[i] > u_max[i] {
            (u_max[i] - u[i]) / d[i]
        } else {
            continue;
        };
        k_min = k_min.min(k);
        k_max = k_max.max(k);
    }
    k_min + k_max
}

/// 两个等长切片的点积
#[inline]
fn dot(a: &[f32], b: &[f32]) -> f32 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

/// `u += k * d`
#[inline]
pub fn axpy<const N: usize>(u: &mut [f32; N], k: f32, d: &[f32; N]) {
    for i in 0..N {
        u[i] += k * d[i];
    }
}
