//! ArduPilot 6 面加速度计标定器（[`AccelCalibrator`]）：逐面静止采样与椭球求解。

use super::linalg::{fit_diagonal_ellipsoid_lm, vec3_is_finite};
use super::types::{AccelCalResult, AccelFace, CalError};

pub(super) const STANDARD_GRAVITY_F64: f64 = 9.806_65;

/// ArduPilot 6 面加速度计标定器（静止均采 + 轴对齐初值 + 6 参数 LM 阻尼椭球精修）。
#[derive(Copy, Clone, Debug)]
pub struct AccelCalibrator {
    active: bool,
    samples_per_face: u16,
    max_accel_delta_mps2: f32,
    max_accel_var_mps2_sq: f32,
    face_averages: [[f32; 3]; 6],
    captured_mask: u8,
    current_face: Option<AccelFace>,
    accum_count: u16,
    accum_mean: [f64; 3],
    accum_m2: [f64; 3],
}

impl AccelCalibrator {
    pub const DEFAULT_SAMPLES_PER_FACE: u16 = 64;
    pub const MAX_RMS_ERROR_MPS2: f32 = 0.6;
    pub const MIN_VALID_SCALE: f32 = 0.75;
    pub const MAX_VALID_SCALE: f32 = 1.25;

    const DEFAULT_MAX_DELTA_MPS2: f32 = 0.8;
    const DEFAULT_MAX_VAR_MPS2_SQ: f32 = 0.25;

    pub const fn new() -> Self {
        Self {
            active: false,
            samples_per_face: Self::DEFAULT_SAMPLES_PER_FACE,
            max_accel_delta_mps2: Self::DEFAULT_MAX_DELTA_MPS2,
            max_accel_var_mps2_sq: Self::DEFAULT_MAX_VAR_MPS2_SQ,
            face_averages: [[0.0; 3]; 6],
            captured_mask: 0,
            current_face: None,
            accum_count: 0,
            accum_mean: [0.0; 3],
            accum_m2: [0.0; 3],
        }
    }

    /// 自定义每面静止平均采样拍数（默认 64 拍）。
    pub const fn with_samples_per_face(mut self, samples: u16) -> Self {
        self.samples_per_face = if samples == 0 { 1 } else { samples };
        self
    }

    /// 重置全部 6 个面状态并开始新一轮加速度标定。
    pub fn start(&mut self) {
        self.active = true;
        self.face_averages = [[0.0; 3]; 6];
        self.captured_mask = 0;
        self.reset_face_accum();
    }

    /// 取消标定。
    pub fn cancel(&mut self) {
        self.active = false;
        self.reset_face_accum();
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[inline]
    pub const fn samples_per_face(&self) -> u16 {
        self.samples_per_face
    }

    #[inline]
    pub const fn captured_mask(&self) -> u8 {
        self.captured_mask
    }

    #[inline]
    pub const fn is_face_captured(&self, face: AccelFace) -> bool {
        (self.captured_mask & (1 << (face as u8))) != 0
    }

    #[inline]
    pub const fn all_faces_captured(&self) -> bool {
        self.captured_mask == 0b0011_1111
    }

    #[inline]
    pub fn face_average(&self, face: AccelFace) -> Option<[f32; 3]> {
        if self.is_face_captured(face) {
            Some(self.face_averages[face.index()])
        } else {
            None
        }
    }

    /// 对指定面推入一拍原始加速度采样（m/s²），实时执行静止校验并在凑满 `samples_per_face` 拍后锁存该面均值。
    ///
    /// 返回 `true` 表示该面刚刚完成采集并已记录；返回 `false` 表示仍在采集中或因抖动已重置该面累加器。
    pub fn capture_face_sample(&mut self, face: AccelFace, raw_accel: [f32; 3]) -> bool {
        if !vec3_is_finite(raw_accel) {
            self.reset_face_accum();
            return false;
        }
        let norm_sq =
            raw_accel[0] * raw_accel[0] + raw_accel[1] * raw_accel[1] + raw_accel[2] * raw_accel[2];
        // 静止加速度模长物理合理窗口（约 0.2g..2.5g），拒绝传感器饱和/零帧
        if !(4.0..=625.0).contains(&norm_sq) {
            self.reset_face_accum();
            return false;
        }

        if self.current_face != Some(face) {
            self.reset_face_accum();
            self.current_face = Some(face);
        }

        if self.accum_count > 0 {
            let max_d = self.max_accel_delta_mps2 as f64;
            for (&raw_i, &mean_i) in raw_accel.iter().zip(self.accum_mean.iter()) {
                if libm::fabs(raw_i as f64 - mean_i) > max_d {
                    self.reset_face_accum();
                    self.current_face = Some(face);
                    return false;
                }
            }
        }

        let next = self.accum_count + 1;
        let n_f64 = next as f64;
        for ((&raw_i, mean_i), m2_i) in raw_accel
            .iter()
            .zip(self.accum_mean.iter_mut())
            .zip(self.accum_m2.iter_mut())
        {
            let a = raw_i as f64;
            let delta = a - *mean_i;
            *mean_i += delta / n_f64;
            let delta2 = a - *mean_i;
            *m2_i += delta * delta2;
        }
        self.accum_count = next;

        if self.accum_count >= 2 {
            let denom = (self.accum_count - 1) as f64;
            let max_var = self.max_accel_var_mps2_sq as f64;
            for m2 in self.accum_m2 {
                if (m2 / denom) > max_var {
                    self.reset_face_accum();
                    self.current_face = Some(face);
                    return false;
                }
            }
        }

        if self.accum_count >= self.samples_per_face {
            let avg = [
                self.accum_mean[0] as f32,
                self.accum_mean[1] as f32,
                self.accum_mean[2] as f32,
            ];
            self.record_face_average(face, avg);
            self.reset_face_accum();
            return true;
        }

        false
    }

    /// 直接写入某一姿态面的平均加速度向量（适用于脚本化、预平均或快速标定）。
    pub fn record_face_average(&mut self, face: AccelFace, avg: [f32; 3]) {
        let idx = face.index();
        self.face_averages[idx] = avg;
        self.captured_mask |= 1 << (face as u8);
    }

    /// 求解 6 面加速度计零偏与比例因子：
    /// 1. 校验 6 个面齐全、有限且覆盖全部 6 个正交主轴方向（±X、±Y、±Z）；
    /// 2. 计算轴对齐 6 点解析初值；
    /// 3. 运行 6 参数 Levenberg-Marquardt 阻尼 Gauss-Newton 椭球精修（对每面轻微倾角免疫）；
    /// 4. 校验残差 `<= 0.6 m/s²` 与比例因子在 `[0.75..=1.25]` 内。
    pub fn solve(&self) -> Result<AccelCalResult, CalError> {
        if !self.all_faces_captured() {
            return Err(CalError::MissingFace);
        }

        let mut pts = [[0.0f64; 3]; 6];
        for (k, raw) in self.face_averages.iter().enumerate() {
            if !vec3_is_finite(*raw) {
                return Err(CalError::NonFiniteInput);
            }
            pts[k] = [raw[0] as f64, raw[1] as f64, raw[2] as f64];
        }

        // 1. 轴对齐 6 点极值初值估计（对任意面符号约定均稳健）
        let mut init_ofs = [0.0f64; 3];
        let mut init_scale = [1.0f64; 3];
        for j in 0..3 {
            let mut vmin = pts[0][j];
            let mut vmax = pts[0][j];
            for p in &pts[1..] {
                if p[j] < vmin {
                    vmin = p[j];
                }
                if p[j] > vmax {
                    vmax = p[j];
                }
            }
            let span = vmax - vmin;
            if span < STANDARD_GRAVITY_F64 {
                return Err(CalError::MissingFace);
            }
            init_ofs[j] = 0.5 * (vmax + vmin);
            init_scale[j] = (2.0 * STANDARD_GRAVITY_F64) / span;
        }

        // 确认 6 个面确实分别落在 ±X、±Y、±Z 6 个主方向附近（每方向内积 > 0.7，即约 45° 内）
        let mut dir_mask: u8 = 0;
        for p in &pts {
            let dx = (p[0] - init_ofs[0]) * init_scale[0];
            let dy = (p[1] - init_ofs[1]) * init_scale[1];
            let dz = (p[2] - init_ofs[2]) * init_scale[2];
            let norm = libm::sqrt(dx * dx + dy * dy + dz * dz);
            if norm < 1e-6 {
                return Err(CalError::SingularMatrix);
            }
            let ux = dx / norm;
            let uy = dy / norm;
            let uz = dz / norm;
            let ax = libm::fabs(ux);
            let ay = libm::fabs(uy);
            let az = libm::fabs(uz);
            let (dir_bit, dom) = if ax >= ay && ax >= az {
                (if ux >= 0.0 { 0 } else { 1 }, ax)
            } else if ay >= ax && ay >= az {
                (if uy >= 0.0 { 2 } else { 3 }, ay)
            } else {
                (if uz >= 0.0 { 4 } else { 5 }, az)
            };
            if dom < 0.7 {
                return Err(CalError::MissingFace);
            }
            dir_mask |= 1 << dir_bit;
        }
        if dir_mask != 0b0011_1111 {
            return Err(CalError::MissingFace);
        }

        // 2. 6 参数 Levenberg-Marquardt 阻尼 Gauss-Newton 椭球精修
        let (ofs, scale, rms, converged) =
            fit_diagonal_ellipsoid_lm(&pts, init_ofs, init_scale, STANDARD_GRAVITY_F64, 60)?;

        for s in scale {
            if !s.is_finite()
                || (s as f32) < Self::MIN_VALID_SCALE
                || (s as f32) > Self::MAX_VALID_SCALE
            {
                return Err(CalError::ScaleOutOfRange);
            }
        }
        for o in ofs {
            if !o.is_finite() || libm::fabs(o) > 50.0 {
                return Err(CalError::ExcessiveResidual);
            }
        }

        let rms_f32 = rms as f32;
        if !rms_f32.is_finite() || rms_f32 > Self::MAX_RMS_ERROR_MPS2 {
            return Err(CalError::ExcessiveResidual);
        }
        if !converged && rms_f32 > 0.05 {
            return Err(CalError::DidNotConverge);
        }

        Ok(AccelCalResult {
            offset_mps2: [ofs[0] as f32, ofs[1] as f32, ofs[2] as f32],
            scale: [scale[0] as f32, scale[1] as f32, scale[2] as f32],
            rms_error_mps2: rms_f32,
        })
    }

    fn reset_face_accum(&mut self) {
        self.current_face = None;
        self.accum_count = 0;
        self.accum_mean = [0.0; 3];
        self.accum_m2 = [0.0; 3];
    }
}

impl Default for AccelCalibrator {
    fn default() -> Self {
        Self::new()
    }
}
