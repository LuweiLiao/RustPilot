#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 强类型坐标系、物理单位、四元数/旋转与信号滤波数学库。
//!
//! 设计原则：
//! 1. 零成本抽象：坐标系与量纲全部通过 `PhantomData` 在编译期强校验，运行期等价于裸 `[f32; 3]`。
//! 2. 确定性与数值健壮性：提供 `is_finite` 校验与安全限幅，杜绝控制环 `NaN`/`Inf` 传播。

use core::marker::PhantomData;
use core::ops::{Add, Mul, Neg, Sub};

/// 机体坐标系：前-右-下（Front-Right-Down）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct BodyFrd;

/// 导航坐标系：北-东-地（North-East-Down）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WorldNed;

/// 外部视觉/ROS 坐标系：东-北-天（East-North-Up）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WorldEnu;

/// 固定翼气流坐标系
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct WindFrame;

/// SI 国际单位制量纲标记
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Dimensionless;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Meters;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Mps;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Mps2;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Radians;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RadPerSec;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Newtons;
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NewtonMeters;

/// 强类型三维向量：仅同坐标系、同量纲的向量允许直接加减。
#[repr(transparent)]
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Vec3<Frame, Unit> {
    pub raw: [f32; 3],
    _marker: PhantomData<(Frame, Unit)>,
}

impl<Frame, Unit> Vec3<Frame, Unit> {
    #[inline(always)]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self {
            raw: [x, y, z],
            _marker: PhantomData,
        }
    }

    #[inline(always)]
    pub const fn zero() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }

    #[inline(always)]
    pub const fn x(&self) -> f32 {
        self.raw[0]
    }

    #[inline(always)]
    pub const fn y(&self) -> f32 {
        self.raw[1]
    }

    #[inline(always)]
    pub const fn z(&self) -> f32 {
        self.raw[2]
    }

    #[inline(always)]
    pub fn is_finite(&self) -> bool {
        self.raw[0].is_finite() && self.raw[1].is_finite() && self.raw[2].is_finite()
    }

    #[inline(always)]
    pub fn norm_sq(&self) -> f32 {
        self.raw[0] * self.raw[0] + self.raw[1] * self.raw[1] + self.raw[2] * self.raw[2]
    }

    #[inline(always)]
    pub fn norm(&self) -> f32 {
        libm::sqrtf(self.norm_sq())
    }

    #[inline(always)]
    pub fn dot(&self, rhs: Self) -> f32 {
        self.raw[0] * rhs.raw[0] + self.raw[1] * rhs.raw[1] + self.raw[2] * rhs.raw[2]
    }

    #[inline(always)]
    pub fn cross(&self, rhs: Self) -> Vec3<Frame, Dimensionless> {
        Vec3::new(
            self.raw[1] * rhs.raw[2] - self.raw[2] * rhs.raw[1],
            self.raw[2] * rhs.raw[0] - self.raw[0] * rhs.raw[2],
            self.raw[0] * rhs.raw[1] - self.raw[1] * rhs.raw[0],
        )
    }
}

impl<Frame, Unit> Default for Vec3<Frame, Unit> {
    fn default() -> Self {
        Self::zero()
    }
}

impl<Frame, Unit> Add for Vec3<Frame, Unit> {
    type Output = Self;
    #[inline(always)]
    fn add(self, rhs: Self) -> Self::Output {
        Self::new(
            self.raw[0] + rhs.raw[0],
            self.raw[1] + rhs.raw[1],
            self.raw[2] + rhs.raw[2],
        )
    }
}

impl<Frame, Unit> Sub for Vec3<Frame, Unit> {
    type Output = Self;
    #[inline(always)]
    fn sub(self, rhs: Self) -> Self::Output {
        Self::new(
            self.raw[0] - rhs.raw[0],
            self.raw[1] - rhs.raw[1],
            self.raw[2] - rhs.raw[2],
        )
    }
}

impl<Frame, Unit> Neg for Vec3<Frame, Unit> {
    type Output = Self;
    #[inline(always)]
    fn neg(self) -> Self::Output {
        Self::new(-self.raw[0], -self.raw[1], -self.raw[2])
    }
}

impl<Frame, Unit> Mul<f32> for Vec3<Frame, Unit> {
    type Output = Self;
    #[inline(always)]
    fn mul(self, s: f32) -> Self::Output {
        Self::new(self.raw[0] * s, self.raw[1] * s, self.raw[2] * s)
    }
}

/// 欧拉角（ZYX 航空次序：Roll-Pitch-Yaw，弧度）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct EulerRpy {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// 强类型单位四元数：表示从 `From` 坐标系到 `To` 坐标系的旋转变换。
#[repr(transparent)]
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Quat<From, To> {
    /// `[w, x, y, z]` 单位四元数
    pub wxyz: [f32; 4],
    _marker: PhantomData<(From, To)>,
}

impl<From, To> Quat<From, To> {
    #[inline(always)]
    pub const fn identity() -> Self {
        Self {
            wxyz: [1.0, 0.0, 0.0, 0.0],
            _marker: PhantomData,
        }
    }

    pub fn from_wxyz_normalized(w: f32, x: f32, y: f32, z: f32) -> Self {
        let n = libm::sqrtf(w * w + x * x + y * y + z * z);
        if n > 1e-9 && n.is_finite() {
            Self {
                wxyz: [w / n, x / n, y / n, z / n],
                _marker: PhantomData,
            }
        } else {
            Self::identity()
        }
    }

    /// ZYX 航空欧拉角（roll, pitch, yaw，弧度）转四元数
    pub fn from_euler(rpy: EulerRpy) -> Self {
        let (sr, cr) = libm::sincosf(rpy.roll * 0.5);
        let (sp, cp) = libm::sincosf(rpy.pitch * 0.5);
        let (sy, cy) = libm::sincosf(rpy.yaw * 0.5);
        Self::from_wxyz_normalized(
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )
    }

    /// 转换为 ZYX 航空欧拉角（弧度）
    pub fn to_euler(&self) -> EulerRpy {
        let [w, x, y, z] = self.wxyz;
        let sinr_cosp = 2.0 * (w * x + y * z);
        let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        let roll = libm::atan2f(sinr_cosp, cosr_cosp);

        let sinp = clamp_f32(2.0 * (w * y - z * x), -1.0, 1.0);
        let pitch = libm::asinf(sinp);

        let siny_cosp = 2.0 * (w * z + x * y);
        let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
        let yaw = libm::atan2f(siny_cosp, cosy_cosp);

        EulerRpy { roll, pitch, yaw }
    }

    #[inline(always)]
    pub fn inverse(&self) -> Quat<To, From> {
        let [w, x, y, z] = self.wxyz;
        Quat {
            wxyz: [w, -x, -y, -z],
            _marker: PhantomData,
        }
    }

    /// 旋转复合：`self` (From -> Mid) 后接 `next` (Mid -> To)
    #[inline(always)]
    pub fn compose<Mid>(next: Quat<Mid, To>, first: Quat<From, Mid>) -> Quat<From, To> {
        let [w1, x1, y1, z1] = next.wxyz;
        let [w2, x2, y2, z2] = first.wxyz;
        Quat::from_wxyz_normalized(
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        )
    }

    /// 将向量从 `From` 坐标系显式旋转至 `To` 坐标系
    #[inline(always)]
    pub fn transform<Unit>(&self, v: Vec3<From, Unit>) -> Vec3<To, Unit> {
        let [w, qx, qy, qz] = self.wxyz;
        let [vx, vy, vz] = v.raw;
        // t = 2 * cross(q_xyz, v)
        let tx = 2.0 * (qy * vz - qz * vy);
        let ty = 2.0 * (qz * vx - qx * vz);
        let tz = 2.0 * (qx * vy - qy * vx);
        // v' = v + w * t + cross(q_xyz, t)
        Vec3::new(
            vx + w * tx + (qy * tz - qz * ty),
            vy + w * ty + (qz * tx - qx * tz),
            vz + w * tz + (qx * ty - qy * tx),
        )
    }

    /// 使用机体角速率增量积分四元数（一阶精确指数映射）
    pub fn integrate_body_rate(&self, omega_body: Vec3<BodyFrd, RadPerSec>, dt_s: f32) -> Self {
        let dx = omega_body.x() * dt_s;
        let dy = omega_body.y() * dt_s;
        let dz = omega_body.z() * dt_s;
        let theta = libm::sqrtf(dx * dx + dy * dy + dz * dz);
        let dq = if theta > 1e-6 {
            let (s, c) = libm::sincosf(0.5 * theta);
            let k = s / theta;
            [c, dx * k, dy * k, dz * k]
        } else {
            [1.0, 0.5 * dx, 0.5 * dy, 0.5 * dz]
        };
        let [w1, x1, y1, z1] = self.wxyz;
        let [w2, x2, y2, z2] = dq;
        Self::from_wxyz_normalized(
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        )
    }
}

impl<From, To> Default for Quat<From, To> {
    fn default() -> Self {
        Self::identity()
    }
}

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quaternion_euler_roundtrip_and_frame_transform() {
        let rpy = EulerRpy {
            roll: 0.25,
            pitch: -0.15,
            yaw: 1.1,
        };
        let q: Quat<BodyFrd, WorldNed> = Quat::from_euler(rpy);
        let recovered = q.to_euler();
        assert!((recovered.roll - rpy.roll).abs() < 1e-5);
        assert!((recovered.pitch - rpy.pitch).abs() < 1e-5);
        assert!((recovered.yaw - rpy.yaw).abs() < 1e-5);

        let v_body: Vec3<BodyFrd, Mps2> = Vec3::new(0.0, 0.0, -9.80665);
        let v_ned: Vec3<WorldNed, Mps2> = q.transform(v_body);
        let v_back: Vec3<BodyFrd, Mps2> = q.inverse().transform(v_ned);
        assert!((v_back.x() - v_body.x()).abs() < 1e-4);
        assert!((v_back.y() - v_body.y()).abs() < 1e-4);
        assert!((v_back.z() - v_body.z()).abs() < 1e-4);
    }

    #[test]
    fn notch_filter_attenuates_target_frequency() {
        let fs = 1000.0;
        let f_notch = 120.0;
        let mut notch = BiquadFilter::passthrough();
        notch.configure_notch(fs, f_notch, 4.0);

        let mut max_steady = 0.0f32;
        for i in 0..800 {
            let t = i as f32 / fs;
            let x = libm::sinf(core::f32::consts::TAU * f_notch * t);
            let y = notch.apply(x);
            if i > 400 {
                let ay = libm::fabsf(y);
                if ay > max_steady {
                    max_steady = ay;
                }
            }
        }
        assert!(max_steady < 0.05, "notch output too high: {max_steady}");
    }

    #[test]
    fn clamp_guards_nan() {
        assert_eq!(clamp_f32(f32::NAN, -1.0, 1.0), 0.0);
        assert_eq!(clamp_f32(f32::NAN, 0.2, 1.0), 0.2);
    }
}
