//! 标定内部数值核：定长线性方程组求解与对角椭球 LM 拟合（`f64`，零堆分配）。

use super::types::CalError;

#[inline(always)]
pub(super) fn vec3_is_finite(v: [f32; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

/// 局部主元 `f64` 高斯消元求解 `N×N` 线性方程组 `A x = b`（零堆分配）。
pub(super) fn solve_linear_system<const N: usize>(
    mut a: [[f64; N]; N],
    mut b: [f64; N],
) -> Option<[f64; N]> {
    for col in 0..N {
        let mut pivot_row = col;
        let mut max_abs = libm::fabs(a[col][col]);
        for (row, rdata) in a.iter().enumerate().skip(col + 1) {
            let v = libm::fabs(rdata[col]);
            if v > max_abs {
                max_abs = v;
                pivot_row = row;
            }
        }

        if !max_abs.is_finite() || max_abs < 1e-12 {
            return None;
        }

        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }

        let pivot_row_vals = a[col];
        let pivot = pivot_row_vals[col];
        for row in (col + 1)..N {
            let factor = a[row][col] / pivot;
            a[row][col] = 0.0;
            for (dst, &src) in a[row][(col + 1)..]
                .iter_mut()
                .zip(pivot_row_vals[(col + 1)..].iter())
            {
                *dst -= factor * src;
            }
            b[row] -= factor * b[col];
        }
    }

    let mut x = [0.0f64; N];
    for row in (0..N).rev() {
        let mut sum = b[row];
        for k in (row + 1)..N {
            sum -= a[row][k] * x[k];
        }
        let diag = a[row][row];
        if !diag.is_finite() || libm::fabs(diag) < 1e-12 {
            return None;
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        x[row] = val;
    }

    Some(x)
}

/// 评估对角椭球残差总平方和 `sum((||(p - ofs) * diag|| - radius)^2)`。
fn eval_ellipsoid_sse(pts: &[[f64; 3]], ofs: [f64; 3], diag: [f64; 3], radius: f64) -> Option<f64> {
    let mut sse = 0.0f64;
    for p in pts {
        let cx = diag[0] * (p[0] - ofs[0]);
        let cy = diag[1] * (p[1] - ofs[1]);
        let cz = diag[2] * (p[2] - ofs[2]);
        let n = libm::sqrt(cx * cx + cy * cy + cz * cz);
        if !n.is_finite() {
            return None;
        }
        let r = n - radius;
        sse += r * r;
    }
    if sse.is_finite() {
        Some(sse)
    } else {
        None
    }
}

/// 6 参数（`ofs[3]` + `diag[3]`）Levenberg-Marquardt 阻尼 Gauss-Newton 椭球精修求解器（`f64`，零堆分配）。
pub(super) fn fit_diagonal_ellipsoid_lm(
    pts: &[[f64; 3]],
    init_ofs: [f64; 3],
    init_diag: [f64; 3],
    target_radius: f64,
    max_iters: usize,
) -> Result<([f64; 3], [f64; 3], f64, bool), CalError> {
    let n_pts = pts.len();
    if n_pts < 6 {
        return Err(CalError::InsufficientSamples);
    }

    let mut ofs = init_ofs;
    let mut diag = init_diag;
    let mut sse =
        eval_ellipsoid_sse(pts, ofs, diag, target_radius).ok_or(CalError::NonFiniteInput)?;
    let mut lambda = 1e-4f64;
    let mut converged = false;

    for _ in 0..max_iters {
        let mut h = [[0.0f64; 6]; 6];
        let mut g = [0.0f64; 6];

        for p in pts {
            let dx = p[0] - ofs[0];
            let dy = p[1] - ofs[1];
            let dz = p[2] - ofs[2];
            let cx = diag[0] * dx;
            let cy = diag[1] * dy;
            let cz = diag[2] * dz;
            let norm = libm::sqrt(cx * cx + cy * cy + cz * cz);
            if !norm.is_finite() || norm < 1e-9 {
                return Err(CalError::SingularMatrix);
            }
            let r = norm - target_radius;
            let inv_norm = 1.0 / norm;
            let j_row = [
                -diag[0] * cx * inv_norm,
                -diag[1] * cy * inv_norm,
                -diag[2] * cz * inv_norm,
                cx * dx * inv_norm,
                cy * dy * inv_norm,
                cz * dz * inv_norm,
            ];

            for ((h_row, &jr), g_slot) in h.iter_mut().zip(j_row.iter()).zip(g.iter_mut()) {
                *g_slot -= jr * r;
                for (h_slot, &jc) in h_row.iter_mut().zip(j_row.iter()) {
                    *h_slot += jr * jc;
                }
            }
        }

        let mut accepted = false;
        let mut last_step_inf = 0.0f64;

        for _ in 0..10 {
            let mut h_damped = h;
            for (i, row) in h_damped.iter_mut().enumerate() {
                let scale_diag = if row[i] > 1.0 { row[i] } else { 1.0 };
                row[i] += lambda * scale_diag;
            }

            if let Some(delta) = solve_linear_system(h_damped, g) {
                let cand_ofs = [ofs[0] + delta[0], ofs[1] + delta[1], ofs[2] + delta[2]];
                let cand_diag = [diag[0] + delta[3], diag[1] + delta[4], diag[2] + delta[5]];

                if cand_diag[0] > 0.1 && cand_diag[1] > 0.1 && cand_diag[2] > 0.1 {
                    if let Some(cand_sse) =
                        eval_ellipsoid_sse(pts, cand_ofs, cand_diag, target_radius)
                    {
                        if cand_sse <= sse {
                            let mut step_inf = 0.0f64;
                            for d in delta {
                                let ad = libm::fabs(d);
                                if ad > step_inf {
                                    step_inf = ad;
                                }
                            }
                            let improvement = sse - cand_sse;
                            ofs = cand_ofs;
                            diag = cand_diag;
                            sse = cand_sse;
                            lambda = (lambda * 0.3).max(1e-12);
                            last_step_inf = step_inf;
                            accepted = true;

                            if step_inf < 1e-9 || (improvement < 1e-14 && step_inf < 1e-6) {
                                converged = true;
                            }
                            break;
                        }
                    }
                }
            }

            lambda = (lambda * 10.0).min(1e9);
            if lambda >= 1e9 {
                break;
            }
        }

        if converged || (!accepted && last_step_inf < 1e-9 && lambda >= 1e9) {
            break;
        }
    }

    let rms = libm::sqrt(sse / (n_pts as f64));
    Ok((ofs, diag, rms, converged))
}
