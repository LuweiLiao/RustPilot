//! 单一职责：64 点 Radix-2 FFT 振动主频跟踪。

use core::f32::consts::{PI, TAU};
use rp_math::clamp_f32;

/// FFT 点数（固定 64 点，零堆分配）
pub const FFT_SIZE: usize = 64;

/// 64 点 FFT 单边频谱 bin 数量（含 DC 到 Nyquist）
const FFT_HALF: usize = FFT_SIZE / 2;

/// 纯 `no_std` 64 点实数 Radix-2 Cooley-Tukey FFT 振动主频跟踪器（Hann 窗 + 对数谱抛物线插值）
#[derive(Clone, Debug)]
pub struct FftPeakTracker {
    sample_hz: f32,
    min_hz: f32,
    max_hz: f32,
    ring: [f32; FFT_SIZE],
    write_idx: usize,
    filled: usize,
    hop_size: usize,
    since_last_fft: usize,
    min_energy: f32,
    peak_hz: f32,
    peak_snr_db: f32,
    has_peak: bool,
}

impl FftPeakTracker {
    /// 创建 64 点 FFT 峰值跟踪器（默认半重叠 hop=32，追踪 `[min_hz, max_hz]` 内最强振动主频）
    pub fn new(sample_hz: f32, min_hz: f32, max_hz: f32) -> Self {
        let safe_fs = if sample_hz.is_finite() && sample_hz > 10.0 {
            sample_hz
        } else {
            1000.0
        };
        let safe_max = clamp_f32(max_hz, 2.0, safe_fs * 0.48);
        let safe_min = clamp_f32(min_hz.max(45.0), 45.0, safe_max);
        Self {
            sample_hz: safe_fs,
            min_hz: safe_min,
            max_hz: safe_max,
            ring: [0.0; FFT_SIZE],
            write_idx: 0,
            filled: 0,
            hop_size: FFT_SIZE / 2,
            since_last_fft: FFT_SIZE / 2,
            min_energy: 1e-4,
            peak_hz: safe_min,
            peak_snr_db: 0.0,
            has_peak: false,
        }
    }

    /// 配置滑动步进长度（`1..=64`）
    pub fn set_hop_size(&mut self, hop: usize) {
        self.hop_size = hop.clamp(1, FFT_SIZE);
    }

    /// 配置有效振动检测能量门限（抑制静态噪声误触发）
    pub fn set_min_energy(&mut self, min_energy: f32) {
        if min_energy.is_finite() && min_energy >= 0.0 {
            self.min_energy = min_energy;
        }
    }

    /// 重置采样缓冲区与跟踪状态
    pub fn reset(&mut self) {
        self.ring = [0.0; FFT_SIZE];
        self.write_idx = 0;
        self.filled = 0;
        self.since_last_fft = self.hop_size;
        self.peak_hz = self.min_hz;
        self.peak_snr_db = 0.0;
        self.has_peak = false;
    }

    /// 喂入单个高频采样点；当满 64 点并到达步进周期时运行 FFT 并返回主频估计（Hz）
    pub fn push_sample(&mut self, sample: f32) -> Option<f32> {
        let s = if sample.is_finite() { sample } else { 0.0 };
        self.ring[self.write_idx] = s;
        self.write_idx = (self.write_idx + 1) % FFT_SIZE;
        if self.filled < FFT_SIZE {
            self.filled += 1;
            if self.filled < FFT_SIZE {
                return None;
            }
            // 首次满 64 点立即分析
            self.since_last_fft = self.hop_size;
        } else {
            self.since_last_fft += 1;
        }

        if self.since_last_fft < self.hop_size {
            return None;
        }
        self.since_last_fft = 0;

        // 按时间顺序展开环形缓冲区
        let mut ordered = [0.0f32; FFT_SIZE];
        for (i, slot) in ordered.iter_mut().enumerate() {
            *slot = self.ring[(self.write_idx + i) % FFT_SIZE];
        }

        if let Some((freq_hz, snr_db)) = self.analyze_window_with_snr(&ordered) {
            self.peak_hz = freq_hz;
            self.peak_snr_db = snr_db;
            self.has_peak = true;
            Some(freq_hz)
        } else {
            None
        }
    }

    /// 直接对 64 点实数窗口执行 Hann 加窗 + Radix-2 FFT + 对数抛物线峰值估计
    pub fn analyze_window(&self, samples: &[f32; FFT_SIZE]) -> Option<f32> {
        self.analyze_window_with_snr(samples).map(|(f, _)| f)
    }

    fn analyze_window_with_snr(&self, samples: &[f32; FFT_SIZE]) -> Option<(f32, f32)> {
        // 1. 去直流均值，避免大陀螺偏置泄漏至低频 bin
        let mut mean = 0.0f32;
        for &x in samples.iter() {
            mean += x;
        }
        mean /= FFT_SIZE as f32;

        // 2. 应用 Hann 窗并按 6-bit 位反转顺序装入实部数组
        let mut re = [0.0f32; FFT_SIZE];
        let mut im = [0.0f32; FFT_SIZE];
        for (n, &x) in samples.iter().enumerate() {
            let w = 0.5 * (1.0 - libm::cosf(TAU * (n as f32) / (FFT_SIZE as f32)));
            re[bit_reverse_6(n)] = (x - mean) * w;
        }

        // 3. 原位迭代 Radix-2 Cooley-Tukey 蝶形变换（6 级：len = 2, 4, 8, 16, 32, 64）
        let mut half = 1usize;
        while half < FFT_SIZE {
            let step = half << 1;
            let angle_step = -PI / (half as f32);
            for j in 0..half {
                let (wi, wr) = libm::sincosf(angle_step * (j as f32));
                let mut k = j;
                while k < FFT_SIZE {
                    let k2 = k + half;
                    let tr = wr * re[k2] - wi * im[k2];
                    let ti = wr * im[k2] + wi * re[k2];
                    re[k2] = re[k] - tr;
                    im[k2] = im[k] - ti;
                    re[k] += tr;
                    im[k] += ti;
                    k += step;
                }
            }
            half = step;
        }

        // 4. 计算单边功率谱（bin 1..=31；bin 0 为 DC，bin 32 为 Nyquist）
        let mut power = [0.0f32; FFT_HALF + 1];
        for k in 0..=FFT_HALF {
            power[k] = re[k] * re[k] + im[k] * im[k];
        }

        let df = self.sample_hz / (FFT_SIZE as f32);
        let min_bin =
            (libm::floorf(self.min_hz / df) as isize).clamp(1, (FFT_HALF - 1) as isize) as usize;
        let max_bin = (libm::ceilf(self.max_hz / df) as isize)
            .clamp(min_bin as isize, (FFT_HALF - 1) as isize) as usize;

        // 5. 在 [min_bin..=max_bin] 内寻找最大功率 bin
        let mut peak_bin = min_bin;
        let mut peak_power = power[min_bin];
        let mut total_power = 0.0f32;
        for (k, &p) in power.iter().enumerate().take(max_bin + 1).skip(min_bin) {
            total_power += p;
            if p > peak_power {
                peak_power = p;
                peak_bin = k;
            }
        }

        if peak_power < self.min_energy {
            return None;
        }

        // 6. 对数幅度二次抛物线插值（Hann 窗主瓣近似高斯，对数插值偏差 < 0.02 bin）
        let y_prev = 0.5 * libm::logf(power[peak_bin - 1].max(1e-20));
        let y_curr = 0.5 * libm::logf(power[peak_bin].max(1e-20));
        let y_next = 0.5 * libm::logf(power[peak_bin + 1].max(1e-20));
        let denom = y_prev - 2.0 * y_curr + y_next;
        let delta = if libm::fabsf(denom) > 1e-9 {
            clamp_f32(0.5 * (y_prev - y_next) / denom, -0.5, 0.5)
        } else {
            0.0
        };

        let est_hz = clamp_f32(((peak_bin as f32) + delta) * df, self.min_hz, self.max_hz);
        let bins = (max_bin - min_bin + 1).max(1) as f32;
        let avg_power = (total_power / bins).max(1e-20);
        let snr_db = 10.0 * libm::log10f((peak_power / avg_power).max(1.0));
        Some((est_hz, snr_db))
    }

    #[inline(always)]
    pub const fn peak_hz(&self) -> f32 {
        self.peak_hz
    }

    #[inline(always)]
    pub const fn peak_snr_db(&self) -> f32 {
        self.peak_snr_db
    }

    #[inline(always)]
    pub const fn has_peak(&self) -> bool {
        self.has_peak
    }
}

/// 6-bit（0..64）位反转索引计算
#[inline(always)]
const fn bit_reverse_6(x: usize) -> usize {
    ((x & 0b00_0001) << 5)
        | ((x & 0b00_0010) << 3)
        | ((x & 0b00_0100) << 1)
        | ((x & 0b00_1000) >> 1)
        | ((x & 0b01_0000) >> 3)
        | ((x & 0b10_0000) >> 5)
}
