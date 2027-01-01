//! 动态谐波陷波滤波器（Dynamic Harmonic Notch）与纯 `no_std` 64 点 Radix-2 FFT 振动主频跟踪器。
//!
//! 特点：
//! - 零堆分配、`#![forbid(unsafe_code)]`，可直接运行在 1 kHz 实时控制环
//! - `BiquadNotch` 采用 Direct Form II Transposed 结构，支持指定中心频率、带宽与衰减深度 (dB) 的无冲击在线系数更新
//! - `HarmonicNotchBank<const HARMONICS: usize>` 同时抑制 3 轴陀螺仪上的基频及多次谐波
//! - `HarmonicNotchBank::update_from_erpm` 由双向 DShot 多电机 eRPM 遥测直接驱动陷波，`motor_health_from_erpm` 检测失速电机
//! - `FftPeakTracker` 采用 Hann 窗 + 64 点实数 Radix-2 Cooley-Tukey FFT + 对数谱抛物线插值，实现 < 2 Hz 精度峰值跟踪

mod biquad;
mod biquad_notch;
#[cfg(test)]
mod erpm_tests;
mod fft_tracker;
mod harmonic_notch;
#[cfg(test)]
mod tests;

pub use biquad::BiquadLpf;
pub use biquad_notch::BiquadNotch;
pub use fft_tracker::{FftPeakTracker, FFT_SIZE};
pub use harmonic_notch::{
    motor_health_from_erpm, HarmonicNotchBank, ERPM_MIN_VALID_RPM, STALL_CMD_THRESHOLD,
    STALL_RPM_THRESHOLD,
};
