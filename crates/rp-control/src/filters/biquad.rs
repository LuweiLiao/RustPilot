//! 单一职责：二阶 Butterworth 低通滤波器。

use core::f32::consts::TAU;
use rp_math::clamp_f32;

/// Second-order Butterworth low-pass for gyro anti-aliasing before decimation.
#[derive(Copy, Clone, Debug)]
pub struct BiquadLpf {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl BiquadLpf {
    pub fn new(sample_hz: f32, cutoff_hz: f32) -> Self {
        let mut out = Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        };
        out.reconfigure(sample_hz, cutoff_hz);
        out
    }

    pub fn reconfigure(&mut self, sample_hz: f32, cutoff_hz: f32) {
        if !sample_hz.is_finite() || !cutoff_hz.is_finite() || sample_hz <= 0.0 || cutoff_hz <= 0.0
        {
            return;
        }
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

    #[inline]
    pub fn apply(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
    pub fn reset(&mut self, x: f32) {
        self.z1 = x * (1.0 - self.b0);
        self.z2 = x * (self.b2 - self.a2);
    }
}
