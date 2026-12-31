//! `no_std` `f32` 运算辅助：平方根与 Wasm 语义 min / max。

/// 纯 Rust 无依赖 IEEE-754 精度 `f32` 平方根（`no_std` 零 `unsafe`）
pub(super) fn sqrt_f32(x: f32) -> f32 {
    if x.is_nan() || x < 0.0 {
        return f32::NAN;
    }
    if x == 0.0 || x == f32::INFINITY {
        return x;
    }
    // 任意正有限 f32（含次正规数）转 f64 后均为正规数，牛顿迭代 5 轮即达 53-bit 精度
    let xf = x as f64;
    let guess_bits = (xf.to_bits() >> 1) + 0x1FF8_0000_0000_0000;
    let mut y = f64::from_bits(guess_bits);
    for _ in 0..5 {
        y = 0.5 * (y + xf / y);
    }
    y as f32
}

/// Wasm MVP 语义 `f32.min`（传播 NaN 且区分 `-0.0` 与 `+0.0`）
pub(super) fn wasm_f32_min(a: f32, b: f32) -> f32 {
    if a.is_nan() || b.is_nan() {
        f32::NAN
    } else if a == 0.0 && b == 0.0 {
        if a.to_bits() == 0x8000_0000 || b.to_bits() == 0x8000_0000 {
            -0.0
        } else {
            0.0
        }
    } else if a < b {
        a
    } else {
        b
    }
}

/// Wasm MVP 语义 `f32.max`（传播 NaN 且区分 `-0.0` 与 `+0.0`）
pub(super) fn wasm_f32_max(a: f32, b: f32) -> f32 {
    if a.is_nan() || b.is_nan() {
        f32::NAN
    } else if a == 0.0 && b == 0.0 {
        if a.to_bits() == 0 || b.to_bits() == 0 {
            0.0
        } else {
            -0.0
        }
    } else if a > b {
        a
    } else {
        b
    }
}
