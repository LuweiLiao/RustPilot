//! 单 IMU 静止验证陀螺零偏标定器（[`GyroCalibrator`]）。

use super::linalg::vec3_is_finite;
use super::types::GyroCalStatus;

/// 多样本静止验证陀螺零偏标定器（零堆分配，`f64` 高精度累加 + Welford 在线加速度方差）。
#[derive(Copy, Clone, Debug)]
pub struct GyroCalibrator {
    active: bool,
    target_samples: u16,
    count: u16,
    max_motion_rad_s: f32,
    max_accel_delta_mps2: f32,
    max_accel_var_mps2_sq: f32,
    gyro_sum: [f64; 3],
    prev_gyro: [f32; 3],
    accel_mean: [f64; 3],
    accel_m2: [f64; 3],
    retry_count: u32,
    last_bias: Option<[f32; 3]>,
}

impl GyroCalibrator {
    const DEFAULT_MAX_MOTION_RAD_S: f32 = 0.05;
    const DEFAULT_MAX_ACCEL_DELTA_MPS2: f32 = 0.8;
    const DEFAULT_MAX_ACCEL_VAR_MPS2_SQ: f32 = 0.16;

    pub const fn new() -> Self {
        Self {
            active: false,
            target_samples: 0,
            count: 0,
            max_motion_rad_s: Self::DEFAULT_MAX_MOTION_RAD_S,
            max_accel_delta_mps2: Self::DEFAULT_MAX_ACCEL_DELTA_MPS2,
            max_accel_var_mps2_sq: Self::DEFAULT_MAX_ACCEL_VAR_MPS2_SQ,
            gyro_sum: [0.0; 3],
            prev_gyro: [0.0; 3],
            accel_mean: [0.0; 3],
            accel_m2: [0.0; 3],
            retry_count: 0,
            last_bias: None,
        }
    }

    /// 配置加速度静止门限（单拍最大跳变 m/s² 与在线方差上限 (m/s²)²）。
    pub fn with_accel_thresholds(
        mut self,
        max_accel_delta_mps2: f32,
        max_accel_var_mps2_sq: f32,
    ) -> Self {
        if max_accel_delta_mps2.is_finite() && max_accel_delta_mps2 > 0.0 {
            self.max_accel_delta_mps2 = max_accel_delta_mps2;
        }
        if max_accel_var_mps2_sq.is_finite() && max_accel_var_mps2_sq > 0.0 {
            self.max_accel_var_mps2_sq = max_accel_var_mps2_sq;
        }
        self
    }

    /// 启动一次陀螺零偏标定。
    ///
    /// - `target_samples`：目标静止采样拍数（最小钳位为 1）；
    /// - `max_motion_rad_s`：允许的最大单轴陀螺瞬时跳变或偏离均值门限（rad/s）。
    pub fn start(&mut self, target_samples: u16, max_motion_rad_s: f32) {
        self.active = true;
        self.target_samples = target_samples.max(1);
        self.max_motion_rad_s = if max_motion_rad_s.is_finite() && max_motion_rad_s > 0.0 {
            max_motion_rad_s
        } else {
            Self::DEFAULT_MAX_MOTION_RAD_S
        };
        self.retry_count = 0;
        self.reset_accumulators();
    }

    /// 取消当前标定并回到空闲态。
    pub fn cancel(&mut self) {
        self.active = false;
        self.reset_accumulators();
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[inline]
    pub const fn sample_count(&self) -> u16 {
        self.count
    }

    #[inline]
    pub const fn retry_count(&self) -> u32 {
        self.retry_count
    }

    #[inline]
    pub const fn last_bias(&self) -> Option<[f32; 3]> {
        self.last_bias
    }

    /// 推入一帧 IMU 原始采样（`gyro`: rad/s，`accel`: m/s²），实时执行静止校验与累加。
    pub fn push_sample(&mut self, gyro: [f32; 3], accel: [f32; 3]) -> GyroCalStatus {
        if !self.active {
            return GyroCalStatus::Idle;
        }

        if !vec3_is_finite(gyro) || !vec3_is_finite(accel) {
            self.retry_count = self.retry_count.saturating_add(1);
            self.reset_accumulators();
            return GyroCalStatus::MovedRetry;
        }

        if self.count > 0 {
            let inv_n = 1.0 / (self.count as f64);
            let max_g = self.max_motion_rad_s as f64;
            let max_a = self.max_accel_delta_mps2 as f64;

            for i in 0..3 {
                let step_g = libm::fabs((gyro[i] - self.prev_gyro[i]) as f64);
                let mean_g = self.gyro_sum[i] * inv_n;
                let dev_g = libm::fabs(gyro[i] as f64 - mean_g);
                let dev_a = libm::fabs(accel[i] as f64 - self.accel_mean[i]);
                if step_g > max_g || dev_g > max_g || dev_a > max_a {
                    self.retry_count = self.retry_count.saturating_add(1);
                    self.reset_accumulators();
                    return GyroCalStatus::MovedRetry;
                }
            }
        }

        // 更新陀螺累加和与加速度 Welford 在线均值/方差
        let next_count = self.count + 1;
        let n_f64 = next_count as f64;
        for i in 0..3 {
            self.gyro_sum[i] += gyro[i] as f64;
            let a = accel[i] as f64;
            let delta = a - self.accel_mean[i];
            self.accel_mean[i] += delta / n_f64;
            let delta2 = a - self.accel_mean[i];
            self.accel_m2[i] += delta * delta2;
        }
        self.prev_gyro = gyro;
        self.count = next_count;

        // 样本数 >= 2 时校核三轴加速度样本方差
        if self.count >= 2 {
            let denom = (self.count - 1) as f64;
            let max_var = self.max_accel_var_mps2_sq as f64;
            for m2 in self.accel_m2 {
                if (m2 / denom) > max_var {
                    self.retry_count = self.retry_count.saturating_add(1);
                    self.reset_accumulators();
                    return GyroCalStatus::MovedRetry;
                }
            }
        }

        if self.count >= self.target_samples {
            let inv = 1.0 / (self.count as f64);
            let bias = [
                (self.gyro_sum[0] * inv) as f32,
                (self.gyro_sum[1] * inv) as f32,
                (self.gyro_sum[2] * inv) as f32,
            ];
            self.last_bias = Some(bias);
            self.active = false;
            self.reset_accumulators();
            return GyroCalStatus::Done(bias);
        }

        let pct = (((self.count as u32) * 100) / (self.target_samples as u32)).min(99) as u8;
        GyroCalStatus::Collecting { progress_pct: pct }
    }

    fn reset_accumulators(&mut self) {
        self.count = 0;
        self.gyro_sum = [0.0; 3];
        self.prev_gyro = [0.0; 3];
        self.accel_mean = [0.0; 3];
        self.accel_m2 = [0.0; 3];
    }
}

impl Default for GyroCalibrator {
    fn default() -> Self {
        Self::new()
    }
}
