//! 单一职责：滤波器单元测试。

use super::*;
use core::f32::consts::TAU;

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
    assert!(
        max_center < 0.03,
        "expected deep notch attenuation, got {max_center}"
    );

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
    assert!(
        max_pass > 0.95,
        "passband signal attenuated too much: {max_pass}"
    );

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
