//! 单一职责：eRPM 驱动谐波陷波与电机失速检测测试。

use super::*;
use core::f32::consts::TAU;

/// 用 Goertzel 思路（对正弦/余弦投影）求 `x` 在 `f_hz` 处的幅值
fn tone_amplitude(x: &[f32], fs: f32, f_hz: f32) -> f32 {
    let mut re = 0.0f32;
    let mut im = 0.0f32;
    for (i, &v) in x.iter().enumerate() {
        let (s, c) = libm::sincosf(TAU * f_hz * i as f32 / fs);
        re += v * c;
        im += v * s;
    }
    2.0 * libm::sqrtf(re * re + im * im) / x.len() as f32
}

fn db(ratio: f32) -> f32 {
    20.0 * libm::log10f(ratio)
}

#[test]
fn update_from_erpm_tracks_9000rpm_and_attenuates_fundamental_and_2nd_harmonic() {
    let fs = 1000.0;
    let mut bank: HarmonicNotchBank<3> = HarmonicNotchBank::new(fs, 80.0, 20.0, 40.0);
    // 六台电机 ~9000 RPM，M4 上报噪声值但已被掩码剔除，M6 停转
    let rpm = [8990.0, 9010.0, 9000.0, 20000.0, 9000.0, 0.0];
    let mask = 0b11_0111;
    let mut f0 = 0.0;
    for _ in 0..40 {
        f0 = bank.update_from_erpm(&rpm, mask, 50.0, 400.0, 0.2);
    }
    assert!((f0 - 150.0).abs() < 0.5, "tracked fundamental {f0}");
    assert!((bank.center_hz() - 150.0).abs() < 0.5);
    assert!(bank.harmonic_enabled(0) && bank.harmonic_enabled(1));

    // 注入 150 Hz + 300 Hz 振动，稳态后测量
    let n = 2000;
    let settle = 1000;
    let mut raw = [0.0f32; 1000];
    let mut filt = [0.0f32; 1000];
    for i in 0..n {
        let t = i as f32 / fs;
        let vib = libm::sinf(TAU * 150.0 * t) + 0.6 * libm::sinf(TAU * 300.0 * t + 0.4);
        let y = bank.apply([vib, vib, vib]);
        if i >= settle {
            raw[i - settle] = vib;
            filt[i - settle] = y[0];
        }
    }
    let att_1 = db(tone_amplitude(&raw, fs, 150.0) / tone_amplitude(&filt, fs, 150.0));
    let att_2 = db(tone_amplitude(&raw, fs, 300.0) / tone_amplitude(&filt, fs, 300.0));
    assert!(att_1 > 20.0, "fundamental attenuation {att_1:.1} dB");
    assert!(att_2 > 20.0, "2nd harmonic attenuation {att_2:.1} dB");
}

#[test]
fn update_from_erpm_falls_back_clamps_and_guards_nyquist() {
    let fs = 1000.0;
    let mut bank: HarmonicNotchBank<3> = HarmonicNotchBank::new(fs, 120.0, 20.0, 40.0);
    // 无有效遥测：返回 0 且陷波不动
    assert_eq!(bank.update_from_erpm(&[0.0; 4], 0xF, 50.0, 400.0, 1.0), 0.0);
    assert_eq!(
        bank.update_from_erpm(&[9000.0; 4], 0, 50.0, 400.0, 1.0),
        0.0
    );
    assert_eq!(
        bank.update_from_erpm(&[f32::NAN; 4], 0xF, 50.0, 400.0, 1.0),
        0.0
    );
    assert!((bank.center_hz() - 120.0).abs() < 1e-3);

    // 下限夹紧
    let f = bank.update_from_erpm(&[1200.0; 4], 0xF, 60.0, 400.0, 1.0);
    assert!((f - 60.0).abs() < 1e-3);
    // Nyquist 保护：max_hz = 800 被压到 0.45 * fs = 450 Hz
    let f = bank.update_from_erpm(&[36000.0; 4], 0xF, 50.0, 800.0, 1.0);
    assert!((f - 450.0).abs() < 1e-3, "nyquist guard {f}");
    assert!(bank.harmonic_enabled(0));
    assert!(!bank.harmonic_enabled(1));

    // 平滑：alpha = 0.5 走一半
    let mut b2: HarmonicNotchBank<2> = HarmonicNotchBank::new(fs, 100.0, 20.0, 40.0);
    let f = b2.update_from_erpm(&[12000.0], 0x1, 50.0, 400.0, 0.5);
    assert!((f - 150.0).abs() < 1e-3);
}

#[test]
fn update_harmonic_mask_selects_ardupilot_hmncs_harmonics() {
    let mut bank: HarmonicNotchBank<4> = HarmonicNotchBank::new(1000.0, 60.0, 15.0, 40.0);
    bank.update_harmonic_mask(0b0101); // 1st + 3rd
    assert!(bank.harmonic_enabled(0));
    assert!(!bank.harmonic_enabled(1));
    assert!(bank.harmonic_enabled(2));
    assert!(!bank.harmonic_enabled(3));
    bank.update_harmonic_mask(0b0111); // 1st + 2nd + 3rd
    assert!(bank.harmonic_enabled(1) && !bank.harmonic_enabled(3));
    // eRPM 更新后掩码仍生效
    bank.update_from_erpm(&[4800.0; 4], 0xF, 50.0, 400.0, 1.0);
    assert!(bank.harmonic_enabled(2) && !bank.harmonic_enabled(3));
}

#[test]
fn motor_health_from_erpm_flags_stalled_motors_only_when_armed() {
    let cmd = [0.5, 0.5, 0.5, 0.2, 0.6, 0.6];
    let rpm = [9000.0, 500.0, 9000.0, 0.0, f32::NAN, 9100.0];
    // M2 指令 0.5 但 500 rpm -> 失速；M4 指令 0.2 不检查；M5 遥测 NaN -> 失速
    assert_eq!(motor_health_from_erpm(&cmd, &rpm, 6, true), 0b10_1101);
    assert_eq!(motor_health_from_erpm(&cmd, &rpm, 6, false), 0b11_1111);
    // 数组短于 motor_count 时缺失遥测按 0 rpm 处理
    assert_eq!(
        motor_health_from_erpm(&[0.5; 4], &[9000.0; 2], 4, true),
        0b0011
    );
    assert_eq!(motor_health_from_erpm(&[], &[], 0, true), 0);
}
