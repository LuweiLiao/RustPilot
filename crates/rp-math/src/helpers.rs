//! 标量辅助函数：安全限幅与角度归一化。

/// 确定性安全限幅（若输入为 NaN 则返回安全中点 0.0 限幅值）
#[inline(always)]
pub fn clamp_f32(v: f32, min: f32, max: f32) -> f32 {
    if !v.is_finite() {
        return if 0.0 < min {
            min
        } else if 0.0 > max {
            max
        } else {
            0.0
        };
    }
    if v < min {
        min
    } else if v > max {
        max
    } else {
        v
    }
}

/// 将角度归一化至 `[-pi, pi]`
#[inline(always)]
pub fn wrap_pi(mut angle: f32) -> f32 {
    const PI: f32 = core::f32::consts::PI;
    const TWO_PI: f32 = core::f32::consts::TAU;
    if !angle.is_finite() {
        return 0.0;
    }
    while angle > PI {
        angle -= TWO_PI;
    }
    while angle < -PI {
        angle += TWO_PI;
    }
    angle
}
