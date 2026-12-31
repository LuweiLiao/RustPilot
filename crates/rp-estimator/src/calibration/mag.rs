//! 磁力计标定器（[`MagCalibrator`]）的空间均匀采样缓冲与球面覆盖度统计。

use core::f32::consts::FRAC_PI_2;

use super::linalg::vec3_is_finite;
use super::types::{MagCalProgress, MAG_CAL_MAX_SAMPLES};

/// 3D 磁力计球面 + 对角椭球标定器（零堆分配、固定 96 点缓冲区、MAVLink 进度掩码兼容）。
#[derive(Copy, Clone, Debug)]
pub struct MagCalibrator {
    pub(super) samples: [[f32; 3]; MAG_CAL_MAX_SAMPLES],
    pub(super) count: usize,
    min_raw: [f32; 3],
    max_raw: [f32; 3],
    min_separation_mgauss: f32,
    pub(super) max_fitness_mgauss: f32,
    completion_mask: [u8; 10],
    pub(super) octant_mask: u8,
    completion_pct: u8,
    active: bool,
}

impl MagCalibrator {
    pub const MIN_SAMPLES_TO_SOLVE: usize = 16;
    pub const MIN_OCTANTS_TO_SOLVE: u32 = 6;
    pub const DEFAULT_MIN_SEPARATION_MGAUSS: f32 = 35.0;
    pub const DEFAULT_MAX_FITNESS_MGAUSS: f32 = 35.0;
    pub const MIN_VALID_DIAG: f32 = 0.5;
    pub const MAX_VALID_DIAG: f32 = 2.0;
    pub const MIN_FIELD_STRENGTH_MGAUSS: f32 = 100.0;
    pub const MAX_FIELD_STRENGTH_MGAUSS: f32 = 1_200.0;

    pub const fn new() -> Self {
        Self {
            samples: [[0.0; 3]; MAG_CAL_MAX_SAMPLES],
            count: 0,
            min_raw: [0.0; 3],
            max_raw: [0.0; 3],
            min_separation_mgauss: Self::DEFAULT_MIN_SEPARATION_MGAUSS,
            max_fitness_mgauss: Self::DEFAULT_MAX_FITNESS_MGAUSS,
            completion_mask: [0; 10],
            octant_mask: 0,
            completion_pct: 0,
            active: false,
        }
    }

    /// 配置样本间最小欧氏距离门槛（mGauss，默认 35 mG）。
    pub fn with_min_separation_mgauss(mut self, sep_mgauss: f32) -> Self {
        if sep_mgauss.is_finite() && sep_mgauss >= 0.0 {
            self.min_separation_mgauss = sep_mgauss;
        }
        self
    }

    /// 配置求解可接受的最大残差门限（mGauss，默认 35 mG）。
    pub fn with_max_fitness_mgauss(mut self, max_fitness_mgauss: f32) -> Self {
        if max_fitness_mgauss.is_finite() && max_fitness_mgauss > 0.0 {
            self.max_fitness_mgauss = max_fitness_mgauss;
        }
        self
    }

    /// 清空采样缓冲区并启动磁力计标定。
    pub fn start(&mut self) {
        self.count = 0;
        self.min_raw = [0.0; 3];
        self.max_raw = [0.0; 3];
        self.completion_mask = [0; 10];
        self.octant_mask = 0;
        self.completion_pct = 0;
        self.active = true;
    }

    /// 停止采样标志（保留已采集样本供后续查阅或求解）。
    pub fn stop(&mut self) {
        self.active = false;
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[inline]
    pub const fn sample_count(&self) -> usize {
        self.count
    }

    #[inline]
    pub const fn completion_mask(&self) -> [u8; 10] {
        self.completion_mask
    }

    #[inline]
    pub const fn completion_pct(&self) -> u8 {
        self.completion_pct
    }

    #[inline]
    pub const fn octant_mask(&self) -> u8 {
        self.octant_mask
    }

    #[inline]
    pub const fn progress(&self) -> MagCalProgress {
        MagCalProgress {
            completion_pct: self.completion_pct,
            completion_mask: self.completion_mask,
            octant_mask: self.octant_mask,
            sample_count: self.count as u8,
        }
    }

    /// 推入一帧原始三轴磁场采样（单位 mGauss）。
    ///
    /// 强制最小空间间距以防原地堆积；当 96 槽位已满且新点位于更稀疏区域时，自动替换最拥挤的冗余样本。
    /// 返回 `true` 表示样本被采纳。
    pub fn push_sample(&mut self, raw_mgauss: [f32; 3]) -> bool {
        if !vec3_is_finite(raw_mgauss) {
            return false;
        }
        // 拒绝异常饱和或全零无效值
        let mag_sq = raw_mgauss[0] * raw_mgauss[0]
            + raw_mgauss[1] * raw_mgauss[1]
            + raw_mgauss[2] * raw_mgauss[2];
        if !(1.0..=2.5e9).contains(&mag_sq) {
            return false;
        }

        let min_sep_sq = self.min_separation_mgauss * self.min_separation_mgauss;

        // 检查新点与所有已有样本的最小距离
        let mut min_new_dist_sq = f32::MAX;
        for sample in &self.samples[..self.count] {
            let d2 = dist_sq_f32(raw_mgauss, *sample);
            if d2 < min_new_dist_sq {
                min_new_dist_sq = d2;
            }
        }

        if self.count > 0 && min_new_dist_sq < min_sep_sq {
            return false;
        }

        if self.count < MAG_CAL_MAX_SAMPLES {
            self.samples[self.count] = raw_mgauss;
            self.count += 1;
        } else {
            // 缓冲区满时：若新点比现有最拥挤的一对点更稀疏，则替换其中一点以提升全球覆盖度
            let mut closest_pair_sq = f32::MAX;
            let mut replace_idx = 0usize;
            for i in 0..MAG_CAL_MAX_SAMPLES {
                for j in (i + 1)..MAG_CAL_MAX_SAMPLES {
                    let d2 = dist_sq_f32(self.samples[i], self.samples[j]);
                    if d2 < closest_pair_sq {
                        closest_pair_sq = d2;
                        replace_idx = j;
                    }
                }
            }
            if min_new_dist_sq <= closest_pair_sq {
                return false;
            }
            self.samples[replace_idx] = raw_mgauss;
        }

        self.recompute_coverage();
        true
    }

    fn recompute_coverage(&mut self) {
        if self.count == 0 {
            self.completion_mask = [0; 10];
            self.octant_mask = 0;
            self.completion_pct = 0;
            return;
        }

        let mut min_v = self.samples[0];
        let mut max_v = self.samples[0];
        for s in &self.samples[1..self.count] {
            for i in 0..3 {
                if s[i] < min_v[i] {
                    min_v[i] = s[i];
                }
                if s[i] > max_v[i] {
                    max_v[i] = s[i];
                }
            }
        }
        self.min_raw = min_v;
        self.max_raw = max_v;

        let center = [
            0.5 * (min_v[0] + max_v[0]),
            0.5 * (min_v[1] + max_v[1]),
            0.5 * (min_v[2] + max_v[2]),
        ];

        let mut mask = [0u8; 10];
        let mut oct_mask = 0u8;
        for s in &self.samples[..self.count] {
            let dx = s[0] - center[0];
            let dy = s[1] - center[1];
            let dz = s[2] - center[2];
            let norm = libm::sqrtf(dx * dx + dy * dy + dz * dz);
            if norm < 1e-3 {
                continue;
            }
            let ux = dx / norm;
            let uy = dy / norm;
            let uz = dz / norm;

            let oct = usize::from(ux >= 0.0)
                | (usize::from(uy >= 0.0) << 1)
                | (usize::from(uz >= 0.0) << 2);
            oct_mask |= 1 << oct;

            // 每卦限划分为 2(高程 |uz| 等面积) × 5(方位角) = 10 个等面积子块，总计 80 bit
            let el_bin = usize::from(libm::fabsf(uz) >= 0.5);
            let az_norm = libm::atan2f(libm::fabsf(uy), libm::fabsf(ux)) / FRAC_PI_2;
            let az_bin = ((az_norm * 5.0) as usize).min(4);
            let bit = oct * 10 + el_bin * 5 + az_bin;
            mask[bit / 8] |= 1 << (bit % 8);
        }

        let mut bins_filled = 0u32;
        for b in mask {
            bins_filled += b.count_ones();
        }
        let octs_filled = oct_mask.count_ones();

        // 8 卦限覆盖占 50% 权重 + 48 个等面积球面子块覆盖占 50% 权重
        let oct_score = (octs_filled * 50) / 8;
        let bin_score = (bins_filled.min(48) * 50) / 48;
        let mut pct = (oct_score + bin_score).min(100) as u8;
        if self.count < Self::MIN_SAMPLES_TO_SOLVE && pct >= 100 {
            pct = 99;
        }

        self.completion_mask = mask;
        self.octant_mask = oct_mask;
        self.completion_pct = pct;
    }
}

impl Default for MagCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

#[inline(always)]
fn dist_sq_f32(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}
