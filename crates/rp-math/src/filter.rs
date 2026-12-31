//! 二阶双二阶（Biquad）滤波器。

/// 二阶双二阶滤波器（Direct Form II Transposed），支持低通与动态谐波陷波
#[derive(Copy, Clone, Debug)]
pub struct BiquadFilter {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl BiquadFilter {
    pub const fn passthrough() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// 构造二阶巴特沃斯低通滤波器
    pub fn lowpass(sample_hz: f32, cutoff_hz: f32) -> Self {
        let mut f = Self::passthrough();
        f.configure_lowpass(sample_hz, cutoff_hz);
        f
    }

    pub fn configure_lowpass(&mut self, sample_hz: f32, cutoff_hz: f32) {
        if sample_hz <= 0.0 || cutoff_hz <= 0.0 || cutoff_hz >= sample_hz * 0.49 {
            *self = Self::passthrough();
            return;
        }
        let omega = core::f32::consts::TAU * cutoff_hz / sample_hz;
        let (sin_w, cos_w) = libm::sincosf(omega);
        let alpha = sin_w / core::f32::consts::SQRT_2;
        let a0 = 1.0 + alpha;
        self.b0 = ((1.0 - cos_w) * 0.5) / a0;
        self.b1 = (1.0 - cos_w) / a0;
        self.b2 = self.b0;
        self.a1 = (-2.0 * cos_w) / a0;
        self.a2 = (1.0 - alpha) / a0;
    }

    /// 配置二阶陷波滤波器（动态谐波陷波核心）
    pub fn configure_notch(&mut self, sample_hz: f32, center_hz: f32, q: f32) {
        if sample_hz <= 0.0 || center_hz <= 0.0 || center_hz >= sample_hz * 0.49 || q <= 0.05 {
            self.b0 = 1.0;
            self.b1 = 0.0;
            self.b2 = 0.0;
            self.a1 = 0.0;
            self.a2 = 0.0;
            return;
        }
        let omega = core::f32::consts::TAU * center_hz / sample_hz;
        let (sin_w, cos_w) = libm::sincosf(omega);
        let alpha = sin_w / (2.0 * q);
        let a0 = 1.0 + alpha;
        self.b0 = 1.0 / a0;
        self.b1 = (-2.0 * cos_w) / a0;
        self.b2 = 1.0 / a0;
        self.a1 = (-2.0 * cos_w) / a0;
        self.a2 = (1.0 - alpha) / a0;
    }

    #[inline(always)]
    pub fn apply(&mut self, x: f32) -> f32 {
        if !x.is_finite() {
            return self.z1;
        }
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }

    pub fn reset(&mut self, value: f32) {
        let v = if value.is_finite() { value } else { 0.0 };
        self.z1 = v * (1.0 - self.b0);
        self.z2 = v * (self.b2 - self.a2);
    }
}
