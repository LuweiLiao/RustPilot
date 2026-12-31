//! 强类型三维向量及其算术运算。

use core::marker::PhantomData;
use core::ops::{Add, Mul, Neg, Sub};

use crate::Dimensionless;

/// 强类型三维向量：仅同坐标系、同量纲的向量允许直接加减。
#[repr(transparent)]
#[derive(Debug)]
pub struct Vec3<Frame, Unit> {
    pub raw: [f32; 3],
    _marker: PhantomData<(Frame, Unit)>,
}

impl<Frame, Unit> Copy for Vec3<Frame, Unit> {}
impl<Frame, Unit> Clone for Vec3<Frame, Unit> {
    #[inline(always)]
    fn clone(&self) -> Self {
        *self
    }
}
impl<Frame, Unit> PartialEq for Vec3<Frame, Unit> {
    #[inline(always)]
    fn eq(&self, other: &Self) -> bool {
        self.raw == other.raw
    }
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
