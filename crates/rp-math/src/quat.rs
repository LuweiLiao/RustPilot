//! 单位四元数的类型定义、构造、复合与向量旋转。

use core::marker::PhantomData;

use crate::{BodyFrd, RadPerSec, Vec3};

/// 强类型单位四元数：表示从 `From` 坐标系到 `To` 坐标系的旋转变换。
#[repr(transparent)]
#[derive(Debug)]
pub struct Quat<From, To> {
    /// `[w, x, y, z]` 单位四元数
    pub wxyz: [f32; 4],
    _marker: PhantomData<(From, To)>,
}

impl<From, To> Copy for Quat<From, To> {}
impl<From, To> Clone for Quat<From, To> {
    #[inline(always)]
    fn clone(&self) -> Self {
        *self
    }
}
impl<From, To> PartialEq for Quat<From, To> {
    #[inline(always)]
    fn eq(&self, other: &Self) -> bool {
        self.wxyz == other.wxyz
    }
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
        let dq = Quat::<From, From>::exp_so3([
            omega_body.x() * dt_s,
            omega_body.y() * dt_s,
            omega_body.z() * dt_s,
        ]);
        Quat::compose(*self, dq)
    }

    /// 检查四元数所有分量是否有限
    #[inline(always)]
    pub fn is_finite(&self) -> bool {
        self.wxyz.iter().all(|v| v.is_finite())
    }
}

impl<From, To> Default for Quat<From, To> {
    fn default() -> Self {
        Self::identity()
    }
}
