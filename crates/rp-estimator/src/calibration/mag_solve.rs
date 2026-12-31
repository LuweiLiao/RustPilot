//! 磁力计两阶段求解：Kasa 代数球面初值 + 对角椭球 LM 精修。

use super::linalg::{fit_diagonal_ellipsoid_lm, solve_linear_system, vec3_is_finite};
use super::mag::MagCalibrator;
use super::types::{CalError, MagCalResult, MAG_CAL_MAX_SAMPLES};

impl MagCalibrator {
    /// 两阶段磁力计标定求解：
    /// 1. 阶段一：中心平移后的 `f64` Kasa 4×4 代数球面拟合（局部主元高斯消元）获得硬铁初值 `ofs` 与半径 `R`；
    /// 2. 阶段二：6 参数 Levenberg-Marquardt 阻尼 Gauss-Newton 精修硬铁偏移与对角软铁缩放因子。
    pub fn solve(&self) -> Result<MagCalResult, CalError> {
        self.solve_internal(None)
    }

    /// 与 [`Self::solve`] 相同，但在已知当地参考地磁场总强 `ref_field_mgauss`（例如来自 WMM 模型）时，
    /// 将对角软铁缩放因子与磁场强度按参考值精确归一化。
    pub fn solve_with_reference_field(
        &self,
        ref_field_mgauss: f32,
    ) -> Result<MagCalResult, CalError> {
        if !ref_field_mgauss.is_finite()
            || !(Self::MIN_FIELD_STRENGTH_MGAUSS..=Self::MAX_FIELD_STRENGTH_MGAUSS)
                .contains(&ref_field_mgauss)
        {
            return Err(CalError::InvalidFieldStrength);
        }
        self.solve_internal(Some(ref_field_mgauss as f64))
    }

    fn solve_internal(&self, ref_field: Option<f64>) -> Result<MagCalResult, CalError> {
        if self.count < Self::MIN_SAMPLES_TO_SOLVE
            || self.octant_mask.count_ones() < Self::MIN_OCTANTS_TO_SOLVE
        {
            return Err(CalError::InsufficientSamples);
        }

        let mut pts = [[0.0f64; 3]; MAG_CAL_MAX_SAMPLES];
        for (dst, src) in pts[..self.count]
            .iter_mut()
            .zip(self.samples[..self.count].iter())
        {
            if !vec3_is_finite(*src) {
                return Err(CalError::NonFiniteInput);
            }
            *dst = [src[0] as f64, src[1] as f64, src[2] as f64];
        }
        let slice = &pts[..self.count];

        // 阶段一：Kasa 4x4 代数球面拟合（先减样本均值提升矩阵条件数）
        let (kasa_ofs, kasa_radius) = kasa_sphere_fit(slice)?;
        if !kasa_radius.is_finite()
            || (kasa_radius as f32) < Self::MIN_FIELD_STRENGTH_MGAUSS
            || (kasa_radius as f32) > Self::MAX_FIELD_STRENGTH_MGAUSS
        {
            return Err(CalError::InvalidFieldStrength);
        }

        let target_radius = ref_field.unwrap_or(kasa_radius);
        let init_diag = [target_radius / kasa_radius; 3];

        // 阶段二：6 参数 Levenberg-Marquardt 对角椭球精修（ofs[3] + diag[3]）
        let (ofs, diag, rms, converged) =
            fit_diagonal_ellipsoid_lm(slice, kasa_ofs, init_diag, target_radius, 80)?;

        for d in diag {
            if !d.is_finite()
                || (d as f32) < Self::MIN_VALID_DIAG
                || (d as f32) > Self::MAX_VALID_DIAG
            {
                return Err(CalError::ScaleOutOfRange);
            }
        }
        for o in ofs {
            if !o.is_finite() {
                return Err(CalError::DidNotConverge);
            }
        }

        let fitness_f32 = rms as f32;
        if !fitness_f32.is_finite() || fitness_f32 > self.max_fitness_mgauss {
            return Err(CalError::ExcessiveResidual);
        }
        if !converged && fitness_f32 > 5.0 {
            return Err(CalError::DidNotConverge);
        }

        Ok(MagCalResult {
            offset_mgauss: [ofs[0] as f32, ofs[1] as f32, ofs[2] as f32],
            diag: [diag[0] as f32, diag[1] as f32, diag[2] as f32],
            field_strength_mgauss: target_radius as f32,
            fitness_mgauss: fitness_f32,
        })
    }
}

/// 阶段一：中心平移后的 Kasa 4×4 代数球面拟合（`f64`）。
fn kasa_sphere_fit(pts: &[[f64; 3]]) -> Result<([f64; 3], f64), CalError> {
    let n = pts.len();
    if n < 4 {
        return Err(CalError::InsufficientSamples);
    }

    let inv_n = 1.0 / (n as f64);
    let mut mean = [0.0f64; 3];
    for p in pts {
        mean[0] += p[0];
        mean[1] += p[1];
        mean[2] += p[2];
    }
    mean[0] *= inv_n;
    mean[1] *= inv_n;
    mean[2] *= inv_n;

    let mut ata = [[0.0f64; 4]; 4];
    let mut atb = [0.0f64; 4];

    for p in pts {
        let qx = p[0] - mean[0];
        let qy = p[1] - mean[1];
        let qz = p[2] - mean[2];
        let row = [qx, qy, qz, 1.0];
        let rhs = qx * qx + qy * qy + qz * qz;

        for r in 0..4 {
            atb[r] += row[r] * rhs;
            for c in 0..4 {
                ata[r][c] += row[r] * row[c];
            }
        }
    }

    let sol = solve_linear_system(ata, atb).ok_or(CalError::SingularMatrix)?;
    let dc = [0.5 * sol[0], 0.5 * sol[1], 0.5 * sol[2]];
    let r_sq = sol[3] + dc[0] * dc[0] + dc[1] * dc[1] + dc[2] * dc[2];
    if !r_sq.is_finite() || r_sq <= 1e-6 {
        return Err(CalError::InvalidFieldStrength);
    }

    let ofs = [mean[0] + dc[0], mean[1] + dc[1], mean[2] + dc[2]];
    Ok((ofs, libm::sqrt(r_sq)))
}
