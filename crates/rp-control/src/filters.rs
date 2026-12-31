//! 动态谐波陷波滤波器（Dynamic Harmonic Notch）与纯 `no_std` 64 点 Radix-2 FFT 振动主频跟踪器。
//!
//! 特点：
//! - 零堆分配、`#![forbid(unsafe_code)]`，可直接运行在 1 kHz 实时控制环
//! - `BiquadNotch` 采用 Direct Form II Transposed 结构，支持指定中心频率、带宽与衰减深度 (dB) 的无冲击在线系数更新
//! - `HarmonicNotchBank<const HARMONICS: usize>` 同时抑制 3 轴陀螺仪上的基频及多次谐波
//! - `FftPeakTracker` 采用 Hann 窗 + 64 点实数 Radix-2 Cooley-Tukey FFT + 对数谱抛物线插值，实现 < 2 Hz 精度峰值跟踪

use core::f32::consts::{PI, TAU};
use rp_math::clamp_f32;

/// FFT 点数（固定 64 点，零堆分配）
pub const FFT_SIZE: usize = 64;

/// 64 点 FFT 单边频谱 bin 数量（含 DC 到 Nyquist）
const FFT_HALF: usize = FFT_SIZE / 2;

/// Second-order Butterworth low-pass for gyro anti-aliasing before decimation.
#[derive(Copy, Clone, Debug)]
pub struct BiquadLpf {
    b0: f32, b1: f32, b2: f32, a1: f32, a2: f32, z1: f32, z2: f32,
}

impl BiquadLpf {
    pub fn new(sample_hz: f32, cutoff_hz: f32) -> Self {
        let mut out = Self { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0, z1: 0.0, z2: 0.0 };
        out.reconfigure(sample_hz, cutoff_hz);
        out
    }

    pub fn reconfigure(&mut self, sample_hz: f32, cutoff_hz: f32) {
        if !sample_hz.is_finite() || !cutoff_hz.is_finite() || sample_hz <= 0.0 || cutoff_hz <= 0.0 { return; }
        let fc = clamp_f32(cutoff_hz, 1.0, sample_hz * 0.45);
        let w = TAU * fc / sample_hz;
        let (s, c) = libm::sincosf(w);
        let alpha = s / (2.0 * core::f32::consts::SQRT_2);
        let a0 = 1.0 + alpha;
        self.b0 = (1.0 - c) * 0.5 / a0;
        self.b1 = (1.0 - c) / a0;
        self.b2 = self.b0;
        self.a1 = -2.0 * c / a0;
        self.a2 = (1.0 - alpha) / a0;
    }

    #[inline] pub fn apply(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
    pub fn reset(&mut self, x: f32) { self.z1 = x * (1.0 - self.b0); self.z2 = x * (self.b2 - self.a2); }
}

/// 二阶陷波滤波器（Direct Form II Transposed，带安全 Nyquist 限幅与可调衰减深度）
#[derive(Copy, Clone, Debug)]
pub struct BiquadNotch {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
    center_hz: f32,
    enabled: bool,
}

impl Default for BiquadNotch {
    fn default() -> Self {
        Self::passthrough()
    }
}

impl BiquadNotch {
    /// 构造直通（旁路）陷波器
    pub const fn passthrough() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
            center_hz: 0.0,
            enabled: false,
        }
    }

    /// 构造并按给定参数初始化陷波器
    pub fn new(sample_hz: f32, center_hz: f32, bandwidth_hz: f32, attenuation_db: f32) -> Self {
        let mut notch = Self::passthrough();
        notch.reconfigure(sample_hz, center_hz, bandwidth_hz, attenuation_db);
        notch
    }

    /// 在线无冲击重配置陷波器参数（保留延迟状态 `z1`/`z2` 避免阶跃冲击）。
    ///
    /// - 当 `center_hz` 超出安全 Nyquist 边界（`>= 0.48 * sample_hz` 或 `<= 0`）时自动切换为直通，杜绝混叠与发散。
    /// - `attenuation_db` 指定中心频率处的衰减深度（dB，范围 `[0.0, 80.0]`），典型值 `30.0..=40.0`。
    pub fn reconfigure(
        &mut self,
        sample_hz: f32,
        center_hz: f32,
        bandwidth_hz: f32,
        attenuation_db: f32,
    ) {
        if !sample_hz.is_finite()
            || !center_hz.is_finite()
            || !bandwidth_hz.is_finite()
            || !attenuation_db.is_finite()
            || sample_hz <= 0.0
            || center_hz < 45.0
            || center_hz >= sample_hz * 0.48
            || bandwidth_hz <= 0.0
        {
            self.b0 = 1.0;
            self.b1 = 0.0;
            self.b2 = 0.0;
            self.a1 = 0.0;
            self.a2 = 0.0;
            self.center_hz = 0.0;
            self.enabled = false;
            return;
        }

        let nyquist_safe = sample_hz * 0.48;
        let fc = clamp_f32(center_hz, 45.0, nyquist_safe);
        let bw = clamp_f32(bandwidth_hz, 0.5, fc * 1.5);
        let atten = clamp_f32(attenuation_db, 0.0, 80.0);

        let q = clamp_f32(fc / bw, 0.25, 40.0);
        let g = libm::powf(10.0, -atten / 20.0);

        let omega = TAU * fc / sample_hz;
        let (sin_w, cos_w) = libm::sincosf(omega);
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;

        self.b0 = (1.0 + g * alpha) / a0;
        self.b1 = (-2.0 * cos_w) / a0;
        self.b2 = (1.0 - g * alpha) / a0;
        self.a1 = (-2.0 * cos_w) / a0;
        self.a2 = (1.0 - alpha) / a0;
        self.center_hz = fc;
        self.enabled = true;
    }

    /// 执行一步 Direct Form II Transposed 滤波（非有限输入时保护状态不污染）
    #[inline(always)]
    pub fn apply(&mut self, x: f32) -> f32 {
        if !x.is_finite() {
            return self.z1;
        }
        if !self.enabled {
            return x;
        }
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }

    /// 将内部状态复位到指定稳态值
    pub fn reset(&mut self, value: f32) {
        let v = if value.is_finite() { value } else { 0.0 };
        self.z1 = v * (1.0 - self.b0);
        self.z2 = v * (self.b2 - self.a2);
    }

    #[inline(always)]
    pub const fn is_enabled(&self) -> bool {
        self.enabled
    }

    #[inline(always)]
    pub const fn center_hz(&self) -> f32 {
        self.center_hz
    }
}

/// 三轴动态谐波陷波滤波器组（默认 3 次谐波：基频 + 2× + 3×）
#[derive(Copy, Clone, Debug)]
pub struct HarmonicNotchBank<const HARMONICS: usize = 3> {
    notches: [[BiquadNotch; HARMONICS]; 3],
    sample_hz: f32,
    bandwidth_hz: f32,
    attenuation_db: f32,
    min_freq_hz: f32,
    max_freq_hz: f32,
    center_hz: f32,
    freq_smoothing_alpha: f32,
    harmonic_mask: u32,
}

impl<const HARMONICS: usize> HarmonicNotchBank<HARMONICS> {
    /// 创建三轴谐波陷波滤波器组并立即配置基频及各次谐波
    pub fn new(sample_hz: f32, center_hz: f32, bandwidth_hz: f32, attenuation_db: f32) -> Self {
        let safe_fs = if sample_hz.is_finite() && sample_hz > 10.0 {
            sample_hz
        } else {
            1000.0
        };
        let min_freq_hz = 45.0;
        let max_freq_hz = safe_fs * 0.45;
        let init_center = clamp_f32(center_hz, min_freq_hz, max_freq_hz);
        let mut bank = Self {
            notches: [[BiquadNotch::passthrough(); HARMONICS]; 3],
            sample_hz: safe_fs,
            bandwidth_hz: clamp_f32(bandwidth_hz, 0.5, safe_fs * 0.25),
            attenuation_db: clamp_f32(attenuation_db, 0.0, 80.0),
            min_freq_hz,
            max_freq_hz,
            center_hz: init_center,
            freq_smoothing_alpha: 1.0,
            harmonic_mask: if HARMONICS >= 32 { u32::MAX } else { (1u32 << HARMONICS) - 1 },
        };
        bank.reconfigure_all(init_center);
        bank
    }

    /// 配置中心频率跟踪的合法范围 `[min_hz, max_hz]`
    pub fn set_freq_bounds(&mut self, min_hz: f32, max_hz: f32) {
        let safe_max = clamp_f32(max_hz, 1.0, self.sample_hz * 0.47);
        let safe_min = clamp_f32(min_hz.max(45.0), 45.0, safe_max);
        self.min_freq_hz = safe_min;
        self.max_freq_hz = safe_max;
    }

    /// Configure enabled harmonics using the ArduPilot INS_HNTCH_HMNCS mask.
    pub fn set_harmonic_mask(&mut self, mask: u32) {
        self.harmonic_mask = mask;
        self.reconfigure_all(self.center_hz);
    }

    /// 设置中心频率更新的一阶平滑系数 `alpha`（`(0.0..=1.0]`，1.0 表示无滞后立即更新）
    pub fn set_freq_smoothing(&mut self, alpha: f32) {
        self.freq_smoothing_alpha = clamp_f32(alpha, 0.01, 1.0);
    }

    /// 按基频（来自 FFT 主频、电调 RPM 或油门模型）平滑更新基频 + 2× + 3× ... 谐波陷波
    pub fn update_center_freq(&mut self, base_hz: f32) {
        if !base_hz.is_finite() || base_hz <= 0.0 {
            return;
        }
        let target = clamp_f32(base_hz, self.min_freq_hz, self.max_freq_hz);
        let smoothed = self.center_hz + self.freq_smoothing_alpha * (target - self.center_hz);
        self.center_hz = clamp_f32(smoothed, self.min_freq_hz, self.max_freq_hz);
        self.reconfigure_all(self.center_hz);
    }

    /// 按电机转速 RPM 更新谐波陷波（`base_hz = rpm / 60.0`）
    pub fn update_from_rpm(&mut self, rpm: f32) {
        if rpm.is_finite() && rpm > 0.0 {
            self.update_center_freq(rpm / 60.0);
        }
    }

    /// 按 ArduPilot 悬停油门模型更新谐波陷波（`base_hz * sqrt(throttle / ref_throttle)`）
    pub fn update_from_throttle(&mut self, throttle: f32, ref_throttle: f32, ref_freq_hz: f32) {
        if !throttle.is_finite() || !ref_throttle.is_finite() || !ref_freq_hz.is_finite() {
            return;
        }
        let denom = ref_throttle.max(0.05);
        let ratio = clamp_f32(throttle / denom, 0.05, 4.0);
        self.update_center_freq(ref_freq_hz * libm::sqrtf(ratio));
    }

    fn reconfigure_all(&mut self, base_hz: f32) {
        for h in 0..HARMONICS {
            if (self.harmonic_mask & (1u32 << h)) == 0 {
                for axis in 0..3 { self.notches[axis][h] = BiquadNotch::passthrough(); }
                continue;
            }
            let mult = (h + 1) as f32;
            let harmonic_hz = base_hz * mult;
            // 等 Q 值缩放各次谐波带宽（与 ArduPilot HarmonicNotchFilter 一致）
            let harmonic_bw = self.bandwidth_hz * mult;
            for axis in 0..3 {
                self.notches[axis][h].reconfigure(
                    self.sample_hz,
                    harmonic_hz,
                    harmonic_bw,
                    self.attenuation_db,
                );
            }
        }
    }

    /// 对三轴陀螺仪采样执行级联谐波陷波滤波
    #[inline]
    pub fn apply(&mut self, gyro: [f32; 3]) -> [f32; 3] {
        let mut out = gyro;
        for (axis, slot) in out.iter_mut().enumerate() {
            let mut v = *slot;
            for h in 0..HARMONICS {
                v = self.notches[axis][h].apply(v);
            }
            *slot = v;
        }
        out
    }

    /// 将所有通道滤波状态复位
    pub fn reset(&mut self, gyro: [f32; 3]) {
        for (axis, &g) in gyro.iter().enumerate() {
            for h in 0..HARMONICS {
                self.notches[axis][h].reset(g);
            }
        }
    }

    /// 读取当前基频中心频率（Hz）
    #[inline(always)]
    pub const fn center_hz(&self) -> f32 {
        self.center_hz
    }

    /// 查询第 `harmonic_idx`（0 表示基频，1 表示 2× 谐波）是否处于有效工作区间（未超 Nyquist）
    pub fn harmonic_enabled(&self, harmonic_idx: usize) -> bool {
        harmonic_idx < HARMONICS && self.notches[0][harmonic_idx].is_enabled()
    }
}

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
        let min_bin = (libm::floorf(self.min_hz / df) as isize).clamp(1, (FFT_HALF - 1) as isize) as usize;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn biquad_notch_attenuates_center_and_passes_dc_and_offband() {
        let fs = 1000.0;
        let f_notch = 120.0;
        let mut notch = BiquadNotch::new(fs, f_notch, 25.0, 40.0);
        assert!(notch.is_enabled());

        // 中心频率 120 Hz 处应达到接近 40 dB（幅值 < 0.03）的深度衰减
        let mut max_center = 0.0f32;
        for i in 0..1000 {
            let t = i as f32 / fs;
            let y = notch.apply(libm::sinf(TAU * f_notch * t));
            if i >= 600 {
                let ay = libm::fabsf(y);
                if ay > max_center {
                    max_center = ay;
                }
            }
        }
        assert!(max_center < 0.03, "expected deep notch attenuation, got {max_center}");

        // 低频有效控制信号（10 Hz）应几乎无衰减通过（> 0.95）
        let mut notch_pass = BiquadNotch::new(fs, f_notch, 25.0, 40.0);
        let mut max_pass = 0.0f32;
        for i in 0..1000 {
            let t = i as f32 / fs;
            let y = notch_pass.apply(libm::sinf(TAU * 10.0 * t));
            if i >= 600 {
                let ay = libm::fabsf(y);
                if ay > max_pass {
                    max_pass = ay;
                }
            }
        }
        assert!(max_pass > 0.95, "passband signal attenuated too much: {max_pass}");

        // 超过 Nyquist 安全上限时自动直通，不产生 NaN 或不稳定
        notch.reconfigure(fs, 520.0, 20.0, 40.0);
        assert!(!notch.is_enabled());
        assert!((notch.apply(0.75) - 0.75).abs() < 1e-6);
    }

    #[test]
    fn harmonic_notch_bank_attenuates_fundamental_and_harmonics() {
        let fs = 1000.0;
        let f0 = 95.0;
        let mut bank: HarmonicNotchBank<3> = HarmonicNotchBank::new(fs, f0, 20.0, 40.0);
        assert!(bank.harmonic_enabled(0)); // 95 Hz
        assert!(bank.harmonic_enabled(1)); // 190 Hz
        assert!(bank.harmonic_enabled(2)); // 285 Hz

        // 注入 1x + 2x + 3x 强谐波振动信号 + 5 Hz 低频姿态角速率信号
        let mut peak_residual_high = 0.0f32;
        let mut max_low_out = 0.0f32;
        let mut bank_high_only: HarmonicNotchBank<3> = HarmonicNotchBank::new(fs, f0, 20.0, 40.0);
        for i in 0..1200 {
            let t = i as f32 / fs;
            let vib = libm::sinf(TAU * f0 * t)
                + 0.7 * libm::sinf(TAU * (2.0 * f0) * t)
                + 0.5 * libm::sinf(TAU * (3.0 * f0) * t);
            let low = 0.8 * libm::sinf(TAU * 5.0 * t);

            let y_vib = bank_high_only.apply([vib, vib * 0.5, -vib]);
            let y_mix = bank.apply([low + vib, low, -low]);
            if i >= 800 {
                let av = libm::fabsf(y_vib[0]);
                if av > peak_residual_high {
                    peak_residual_high = av;
                }
                let am = libm::fabsf(y_mix[0]);
                if am > max_low_out {
                    max_low_out = am;
                }
            }
        }
        assert!(
            peak_residual_high < 0.06,
            "fundamental + 2x + 3x harmonics not sufficiently attenuated: {peak_residual_high}"
        );
        assert!(
            max_low_out > 0.70 && max_low_out < 0.90,
            "expected low-freq signal preserved, got {max_low_out}"
        );

        // 提高基频至 200 Hz：1x=200Hz、2x=400Hz 有效，3x=600Hz 超过 Nyquist 自动安全旁路
        bank.update_center_freq(200.0);
        assert!(bank.harmonic_enabled(0));
        assert!(bank.harmonic_enabled(1));
        assert!(!bank.harmonic_enabled(2));
    }

    #[test]
    fn fft_peak_tracker_detects_vibration_frequency_within_2hz() {
        let fs = 1000.0;
        let test_freqs = [87.5f32, 120.0, 163.2, 238.7];
        for &target_hz in &test_freqs {
            let mut tracker = FftPeakTracker::new(fs, 40.0, 400.0);
            let mut detected = None;
            for i in 0..128 {
                let t = i as f32 / fs;
                // 含直流偏置 + 目标主频 + 弱二次谐波
                let sample = 0.45
                    + 1.0 * libm::sinf(TAU * target_hz * t + 0.3)
                    + 0.25 * libm::sinf(TAU * (target_hz * 2.0).min(450.0) * t);
                if let Some(f) = tracker.push_sample(sample) {
                    detected = Some(f);
                }
            }
            let est = detected.expect("FFT tracker should emit peak estimate");
            let err = libm::fabsf(est - target_hz);
            assert!(
                err < 2.0,
                "FFT peak error {err:.2} Hz >= 2.0 Hz (target={target_hz}, est={est})"
            );
            assert!(tracker.peak_snr_db() > 5.0);
        }
    }

    #[test]
    fn fft_feeds_harmonic_notch_end_to_end() {
        let fs = 1000.0;
        let vib_hz = 134.0;
        let mut tracker = FftPeakTracker::new(fs, 50.0, 350.0);
        let mut bank: HarmonicNotchBank<3> = HarmonicNotchBank::new(fs, 80.0, 22.0, 35.0);

        let mut max_after = 0.0f32;
        for i in 0..1200 {
            let t = i as f32 / fs;
            let raw = libm::sinf(TAU * vib_hz * t) + 0.4 * libm::sinf(TAU * 2.0 * vib_hz * t);
            if let Some(peak) = tracker.push_sample(raw) {
                bank.update_center_freq(peak);
            }
            let filtered = bank.apply([raw, 0.0, 0.0]);
            if i >= 800 {
                let a = libm::fabsf(filtered[0]);
                if a > max_after {
                    max_after = a;
                }
            }
        }
        assert!(
            libm::fabsf(bank.center_hz() - vib_hz) < 2.0,
            "notch center failed to lock onto FFT peak: {}",
            bank.center_hz()
        );
        assert!(
            max_after < 0.08,
            "FFT-driven harmonic notch residual too large: {max_after}"
        );
    }
}
