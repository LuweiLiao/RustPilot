//! 单一职责：单个二阶陷波滤波器。

use core::f32::consts::TAU;
use rp_math::clamp_f32;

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
