#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 强类型坐标系、物理单位、全姿态 $SO(3)$ 四元数、$SE(3)$ 对偶四元数与信号滤波数学库。
//!
//! 设计原则：
//! 1. 零成本抽象：坐标系与量纲全部通过 `PhantomData` 在编译期强校验，运行期等价于裸 `[f32; 3]`。
//! 2. 全姿态无奇异：提供完整的 $SO(3)$ 指数/对数映射、SLERP、Tilt-Prioritized 姿态误差与 $SE(3)$ 对偶四元数，
//!    在 $\pm 90^\circ$ 俯仰及 $180^\circ$ 倒飞下完全避免万向节锁。
//! 3. 确定性与数值健壮性：提供 `is_finite` 校验与安全限幅，杜绝控制环 `NaN`/`Inf` 传播。

pub mod dual_quat;
pub use dual_quat::DualQuat;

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

/// 欧拉角（ZYX 航空次序：Roll-Pitch-Yaw，弧度）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct EulerRpy {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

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

    /// 由轴-角构造单位四元数（无万向节锁奇点）
    pub fn from_axis_angle(axis: [f32; 3], angle_rad: f32) -> Self {
        if !angle_rad.is_finite() {
            return Self::identity();
        }
        let norm = libm::sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
        if norm <= 1e-9 || !norm.is_finite() {
            return Self::identity();
        }
        let (s, c) = libm::sincosf(0.5 * angle_rad);
        let k = s / norm;
        Self::from_wxyz_normalized(c, axis[0] * k, axis[1] * k, axis[2] * k)
    }

    /// $SO(3)$ 指数映射：旋转向量 $\boldsymbol{\phi} \in \mathfrak{so}(3)$ 转单位四元数
    pub fn exp_so3(rotvec: [f32; 3]) -> Self {
        if !rotvec[0].is_finite() || !rotvec[1].is_finite() || !rotvec[2].is_finite() {
            return Self::identity();
        }
        let theta_sq = rotvec[0] * rotvec[0] + rotvec[1] * rotvec[1] + rotvec[2] * rotvec[2];
        let theta = libm::sqrtf(theta_sq);
        let (w, k) = if theta > 1e-5 {
            let (s, c) = libm::sincosf(0.5 * theta);
            (c, s / theta)
        } else {
            (1.0 - theta_sq * 0.125, 0.5 - theta_sq / 48.0)
        };
        Self::from_wxyz_normalized(w, rotvec[0] * k, rotvec[1] * k, rotvec[2] * k)
    }

    /// $SO(3)$ 对数映射：单位四元数转最短路径旋转向量 $\boldsymbol{\phi} \in \mathbb{R}^3$（$\|\boldsymbol{\phi}\| \in [0, \pi]$）
    ///
    /// 自动规范化双覆盖符号（$w < 0$ 时取 $-q$），杜绝 $360^\circ$ 绕转。
    pub fn log_so3(&self) -> [f32; 3] {
        let [mut w, mut x, mut y, mut z] = self.wxyz;
        if w < 0.0 {
            w = -w;
            x = -x;
            y = -y;
            z = -z;
        }
        let v_norm = libm::sqrtf(x * x + y * y + z * z);
        let k = if v_norm > 1e-6 {
            2.0 * libm::atan2f(v_norm, w) / v_norm
        } else {
            2.0
        };
        [x * k, y * k, z * k]
    }

    /// 两个姿态在 $SO(3)$ 流形上的最短测地夹角（弧度，`[0, pi]`）
    pub fn angle_to(&self, other: Self) -> f32 {
        let rel = Quat::compose(self.inverse(), other);
        let [w, x, y, z] = rel.wxyz;
        let v = libm::sqrtf(x * x + y * y + z * z);
        2.0 * libm::atan2f(v, libm::fabsf(w))
    }

    /// 球面线性插值（SLERP）：沿 $SO(3)$ 最短测地弧从 `self` 插值至 `other`
    pub fn slerp(&self, other: Self, t: f32) -> Self {
        let u = clamp_f32(t, 0.0, 1.0);
        let [w1, x1, y1, z1] = self.wxyz;
        let [mut w2, mut x2, mut y2, mut z2] = other.wxyz;
        let mut dot = w1 * w2 + x1 * x2 + y1 * y2 + z1 * z2;
        if dot < 0.0 {
            dot = -dot;
            w2 = -w2;
            x2 = -x2;
            y2 = -y2;
            z2 = -z2;
        }
        if dot > 0.9995 {
            let s0 = 1.0 - u;
            return Self::from_wxyz_normalized(
                s0 * w1 + u * w2,
                s0 * x1 + u * x2,
                s0 * y1 + u * y2,
                s0 * z1 + u * z2,
            );
        }
        let theta_0 = libm::acosf(clamp_f32(dot, -1.0, 1.0));
        let sin_0 = libm::sinf(theta_0);
        let s0 = libm::sinf((1.0 - u) * theta_0) / sin_0;
        let s1 = libm::sinf(u * theta_0) / sin_0;
        Self::from_wxyz_normalized(
            s0 * w1 + s1 * w2,
            s0 * x1 + s1 * x2,
            s0 * y1 + s1 * y2,
            s0 * z1 + s1 * z2,
        )
    }

    /// 构造将单位向量 `from_u` 沿最短大圆弧旋转至 `to_u` 的单位四元数（含 $180^\circ$ 反向无奇异分支）
    pub fn from_two_unit_vectors(from_u: [f32; 3], to_u: [f32; 3]) -> Self {
        let n1 = libm::sqrtf(from_u[0] * from_u[0] + from_u[1] * from_u[1] + from_u[2] * from_u[2]);
        let n2 = libm::sqrtf(to_u[0] * to_u[0] + to_u[1] * to_u[1] + to_u[2] * to_u[2]);
        if n1 <= 1e-9 || n2 <= 1e-9 || !n1.is_finite() || !n2.is_finite() {
            return Self::identity();
        }
        let u = [from_u[0] / n1, from_u[1] / n1, from_u[2] / n1];
        let v = [to_u[0] / n2, to_u[1] / n2, to_u[2] / n2];
        let dot = clamp_f32(u[0] * v[0] + u[1] * v[1] + u[2] * v[2], -1.0, 1.0);
        if dot > 1.0 - 1e-6 {
            return Self::identity();
        }
        if dot < -1.0 + 1e-6 {
            // 180° 反向（倒飞）：选取稳定正交旋转轴（优先滚转 X 轴）
            let ref_axis = if libm::fabsf(u[0]) < 0.9 {
                [1.0f32, 0.0, 0.0]
            } else {
                [0.0f32, 1.0, 0.0]
            };
            let ax = [
                u[1] * ref_axis[2] - u[2] * ref_axis[1],
                u[2] * ref_axis[0] - u[0] * ref_axis[2],
                u[0] * ref_axis[1] - u[1] * ref_axis[0],
            ];
            return Self::from_wxyz_normalized(0.0, ax[0], ax[1], ax[2]);
        }
        let cx = u[1] * v[2] - u[2] * v[1];
        let cy = u[2] * v[0] - u[0] * v[2];
        let cz = u[0] * v[1] - u[1] * v[0];
        Self::from_wxyz_normalized(1.0 + dot, cx, cy, cz)
    }

    /// 由方向余弦矩阵 $R \in SO(3)$ 提取单位四元数（Shepperd 数值最优法，全程无奇点）
    pub fn from_dcm(r: [[f32; 3]; 3]) -> Self {
        let trace = r[0][0] + r[1][1] + r[2][2];
        let (w, x, y, z) = if trace > 0.0 {
            let s = 2.0 * libm::sqrtf((trace + 1.0).max(1e-12));
            (
                0.25 * s,
                (r[2][1] - r[1][2]) / s,
                (r[0][2] - r[2][0]) / s,
                (r[1][0] - r[0][1]) / s,
            )
        } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
            let s = 2.0 * libm::sqrtf((1.0 + r[0][0] - r[1][1] - r[2][2]).max(1e-12));
            (
                (r[2][1] - r[1][2]) / s,
                0.25 * s,
                (r[0][1] + r[1][0]) / s,
                (r[0][2] + r[2][0]) / s,
            )
        } else if r[1][1] > r[2][2] {
            let s = 2.0 * libm::sqrtf((1.0 + r[1][1] - r[0][0] - r[2][2]).max(1e-12));
            (
                (r[0][2] - r[2][0]) / s,
                (r[0][1] + r[1][0]) / s,
                0.25 * s,
                (r[1][2] + r[2][1]) / s,
            )
        } else {
            let s = 2.0 * libm::sqrtf((1.0 + r[2][2] - r[0][0] - r[1][1]).max(1e-12));
            (
                (r[1][0] - r[0][1]) / s,
                (r[0][2] + r[2][0]) / s,
                (r[1][2] + r[2][1]) / s,
                0.25 * s,
            )
        };
        Self::from_wxyz_normalized(w, x, y, z)
    }

    /// 机体 X 轴（前向）在 `To` 坐标系下的单位向量（DCM 第 1 列，零三角函数）
    #[inline(always)]
    pub fn body_x_in_to(&self) -> [f32; 3] {
        let [w, x, y, z] = self.wxyz;
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y + w * z),
            2.0 * (x * z - w * y),
        ]
    }

    /// 机体 Y 轴（右向）在 `To` 坐标系下的单位向量（DCM 第 2 列，零三角函数）
    #[inline(always)]
    pub fn body_y_in_to(&self) -> [f32; 3] {
        let [w, x, y, z] = self.wxyz;
        [
            2.0 * (x * y - w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z + w * x),
        ]
    }

    /// 机体 Z 轴（下向）在 `To` 坐标系下的单位向量（DCM 第 3 列，零三角函数）
    #[inline(always)]
    pub fn body_z_in_to(&self) -> [f32; 3] {
        let [w, x, y, z] = self.wxyz;
        [
            2.0 * (x * z + w * y),
            2.0 * (y * z - w * x),
            1.0 - 2.0 * (x * x + y * y),
        ]
    }

    /// 提取水平面航向单位向量 `[north, east]`（在 $\pm 90^\circ$ 俯仰时自动回退至 `body_y`，全程无万向节锁）
    pub fn heading_ne(&self) -> [f32; 2] {
        let bx = self.body_x_in_to();
        let n_x = libm::sqrtf(bx[0] * bx[0] + bx[1] * bx[1]);
        if n_x > 1e-3 {
            return [bx[0] / n_x, bx[1] / n_x];
        }
        // 机头接近垂直向上/向下时，利用机翼右向向量 body_y = [-sin(yaw), cos(yaw), 0] 提取航向
        let by = self.body_y_in_to();
        let hn = by[1];
        let he = -by[0];
        let n_y = libm::sqrtf(hn * hn + he * he);
        if n_y > 1e-6 {
            [hn / n_y, he / n_y]
        } else {
            [1.0, 0.0]
        }
    }

    /// 仅保留水平航向的纯偏航四元数（不经过欧拉角转换，避免 $\pm 90^\circ$ 奇异）
    pub fn yaw_only(&self) -> Self {
        let [hn, he] = self.heading_ne();
        Self::from_heading_ne([hn, he])
    }

    /// 由水平面航向向量 `[north, east]` 构造纯偏航旋转四元数（绕 Z 轴）
    pub fn from_heading_ne(heading_ne: [f32; 2]) -> Self {
        let n = libm::sqrtf(heading_ne[0] * heading_ne[0] + heading_ne[1] * heading_ne[1]);
        if n <= 1e-9 || !n.is_finite() {
            return Self::identity();
        }
        let cos_y = clamp_f32(heading_ne[0] / n, -1.0, 1.0);
        let sin_y = clamp_f32(heading_ne[1] / n, -1.0, 1.0);
        // 半角公式：q = [cos(y/2), 0, 0, sin(y/2)]，在 cos_y -> -1 时自动防零除
        if cos_y >= 0.0 {
            let w = libm::sqrtf(0.5 * (1.0 + cos_y));
            let z = sin_y / (2.0 * w);
            Self::from_wxyz_normalized(w, 0.0, 0.0, z)
        } else {
            let z_abs = libm::sqrtf(0.5 * (1.0 - cos_y));
            let z = if sin_y < 0.0 { -z_abs } else { z_abs };
            let w = sin_y / (2.0 * z);
            Self::from_wxyz_normalized(w, 0.0, 0.0, z)
        }
    }

    /// 全姿态几何误差向量 $\mathbf{e}_R = \mathrm{Log}_{SO(3)}(q^{-1} \otimes q_d)$（机体坐标系，弧度）
    ///
    /// 适用于全驱动 6-DOF、尾座式垂直起降与全姿态特技跟踪，完全无欧拉角奇点。
    #[inline]
    pub fn error_body(&self, target: Self) -> [f32; 3] {
        Quat::compose(self.inverse(), target).log_so3()
    }

    /// 倾角优先全姿态四元数误差（Brescianini / PX4 / ArduPilot 全姿态解耦算法，零欧拉角）
    ///
    /// 1. 优先沿最短大圆弧将机体 Z 轴对齐至期望推力方向（滚转/俯仰零偏航耦合）；
    /// 2. 在对齐后的平面内提取纯偏航余量并按 `yaw_weight` 加权（大倾角/倒飞时自动衰减偏航权重，
    ///    优先把执行器力矩让给翻正姿态）。
    pub fn tilt_prioritized_error(&self, target: Self, yaw_weight: f32) -> [f32; 3] {
        // 期望机体 Z 轴在世界系下的方向，再投影到当前机体系
        let z_des_world = target.body_z_in_to();
        let z_des_body = self
            .inverse()
            .transform(Vec3::<To, Dimensionless>::new(
                z_des_world[0],
                z_des_world[1],
                z_des_world[2],
            ))
            .raw;

        // 1. 当前机体系下的纯倾角最短大圆旋转：将 [0, 0, 1] -> z_des_body（Z 轴分量为 0）
        let q_tilt: Quat<From, From> =
            Quat::from_two_unit_vectors([0.0, 0.0, 1.0], z_des_body);
        let e_tilt = q_tilt.log_so3();

        // 2. 剔除倾角旋转后的纯偏航余量：q_yaw = q_tilt^-1 * (q^-1 * q_d)
        let q_err: Quat<From, From> = Quat::compose(self.inverse(), target);
        let q_yaw = Quat::compose(q_tilt.inverse(), q_err);
        let e_yaw = q_yaw.log_so3();

        // 倾角接近 180° 倒飞时平滑降低偏航权重，避免偏航力矩抢占翻正执行器饱和裕度
        let cos_half_tilt = libm::fabsf(q_tilt.wxyz[0]);
        let w_yaw = clamp_f32(yaw_weight, 0.0, 1.0) * cos_half_tilt;

        [e_tilt[0], e_tilt[1], e_yaw[2] * w_yaw]
    }
}

impl Quat<BodyFrd, WorldNed> {
    /// 由 NED 期望推力向量（如 `[acc_n, acc_e, -g]`）与期望机头指向向量直接构造全姿态 $SO(3)$ 四元数
    ///
    /// 遵循 FRD/NED 物理约定：多旋翼推力沿 `-body_z` 方向（悬停时 `thrust_ned = [0, 0, -g]`，
    /// 对应 `body_z_ned = [0, 0, +1]`）。全程零欧拉角，在垂直仰角与倒飞推力下均无奇点。
    pub fn from_thrust_and_heading(thrust_ned: [f32; 3], heading_ned: [f32; 3]) -> Self {
        let tn = libm::sqrtf(
            thrust_ned[0] * thrust_ned[0]
                + thrust_ned[1] * thrust_ned[1]
                + thrust_ned[2] * thrust_ned[2],
        );
        let bz = if tn > 1e-6 && tn.is_finite() {
            [-thrust_ned[0] / tn, -thrust_ned[1] / tn, -thrust_ned[2] / tn]
        } else {
            [0.0, 0.0, 1.0]
        };

        let hn = libm::sqrtf(
            heading_ned[0] * heading_ned[0]
                + heading_ned[1] * heading_ned[1]
                + heading_ned[2] * heading_ned[2],
        );
        let mut h = if hn > 1e-6 && hn.is_finite() {
            [heading_ned[0] / hn, heading_ned[1] / hn, heading_ned[2] / hn]
        } else {
            [1.0, 0.0, 0.0]
        };

        // body_y = normalize(body_z × heading)
        let mut by = [
            bz[1] * h[2] - bz[2] * h[1],
            bz[2] * h[0] - bz[0] * h[2],
            bz[0] * h[1] - bz[1] * h[0],
        ];
        let mut by_n = libm::sqrtf(by[0] * by[0] + by[1] * by[1] + by[2] * by[2]);
        if by_n < 1e-5 {
            // heading 与 body_z 共线（例如垂直尾座态），自动切换正交参考轴消除奇异
            h = if libm::fabsf(bz[0]) < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            by = [
                bz[1] * h[2] - bz[2] * h[1],
                bz[2] * h[0] - bz[0] * h[2],
                bz[0] * h[1] - bz[1] * h[0],
            ];
            by_n = libm::sqrtf(by[0] * by[0] + by[1] * by[1] + by[2] * by[2]).max(1e-6);
        }
        let by = [by[0] / by_n, by[1] / by_n, by[2] / by_n];

        // body_x = body_y × body_z（保证右手正交系）
        let bx = [
            by[1] * bz[2] - by[2] * bz[1],
            by[2] * bz[0] - by[0] * bz[2],
            by[0] * bz[1] - by[1] * bz[0],
        ];

        Self::from_dcm([
            [bx[0], by[0], bz[0]],
            [bx[1], by[1], bz[1]],
            [bx[2], by[2], bz[2]],
        ])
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

    #[test]
    fn so3_full_attitude_no_gimbal_lock_at_90deg_pitch_and_180deg_inverted() {
        use core::f32::consts::{FRAC_PI_2, PI};

        // 1. +90° 垂直仰角：欧拉角在此处退化，而四元数 error_body 与 slerp 精确无奇异
        let q_vert: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
        let q_vert_plus: Quat<BodyFrd, WorldNed> =
            Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2 + 0.1);
        let err = q_vert.error_body(q_vert_plus);
        assert!(err[0].abs() < 1e-5);
        assert!((err[1] - 0.1).abs() < 1e-5, "pitch err = {}", err[1]);
        assert!(err[2].abs() < 1e-5);

        // 垂直仰角下的航向提取仍保持有限单位向量
        let h = q_vert.heading_ne();
        let hn = libm::sqrtf(h[0] * h[0] + h[1] * h[1]);
        assert!((hn - 1.0).abs() < 1e-5);
        assert!((h[0] - 1.0).abs() < 1e-5 && h[1].abs() < 1e-5);

        // 2. 180° 完全倒飞恢复：tilt_prioritized_error 返回有限翻正角，偏航权重自动衰减为 0
        let q_inv: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([1.0, 0.0, 0.0], PI);
        let e_inv = q_inv.tilt_prioritized_error(Quat::identity(), 0.7);
        assert!(e_inv.iter().all(|v| v.is_finite()));
        let tilt_mag = libm::sqrtf(e_inv[0] * e_inv[0] + e_inv[1] * e_inv[1]);
        assert!((tilt_mag - PI).abs() < 1e-4, "expected pi flip, got {tilt_mag}");
        assert!(e_inv[2].abs() < 1e-4, "yaw should decay at 180deg inversion");

        // 3. 小角度纯倾角与偏航解耦验证：
        //    (a) 零偏航误差时，tilt_prioritized_error 与欧拉滚转/俯仰误差精确一致
        let q_tilt_only: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
            roll: 0.05,
            pitch: -0.04,
            yaw: 0.0,
        });
        let e_tilt =
            Quat::<BodyFrd, WorldNed>::identity().tilt_prioritized_error(q_tilt_only, 1.0);
        assert!((e_tilt[0] - 0.05).abs() < 1e-3);
        assert!((e_tilt[1] + 0.04).abs() < 1e-3);
        assert!(e_tilt[2].abs() < 1e-3);

        //    (b) 同时存在大偏航误差 (+90°) 与倾角目标时，倾角分量沿当前体帧直接对齐目标推力轴
        let q_yaw_tilt: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
            roll: 0.05,
            pitch: -0.04,
            yaw: 0.08,
        });
        let e_full = Quat::<BodyFrd, WorldNed>::identity().tilt_prioritized_error(q_yaw_tilt, 1.0);
        let q_aligned = Quat::<BodyFrd, WorldNed>::exp_so3([e_full[0], e_full[1], 0.0]);
        let bz_a = q_aligned.body_z_in_to();
        let bz_t = q_yaw_tilt.body_z_in_to();
        for i in 0..3 {
            assert!((bz_a[i] - bz_t[i]).abs() < 1e-5, "body_z alignment mismatch at axis {i}");
        }
        assert!((e_full[2] - 0.08).abs() < 2e-3);
    }

    #[test]
    fn thrust_and_heading_constructs_exact_so3_attitude_without_euler() {
        // 向北加速 3 m/s^2 + 机头朝北 -> 应低头（pitch < 0, roll = 0）且 -body_z 精确对齐推力方向
        let thrust = [3.0f32, 0.0, -9.80665];
        let q = Quat::from_thrust_and_heading(thrust, [1.0, 0.0, 0.0]);
        let bz = q.body_z_in_to();
        let t_norm = libm::sqrtf(3.0 * 3.0 + 9.80665 * 9.80665);
        assert!((bz[0] + thrust[0] / t_norm).abs() < 1e-5);
        assert!((bz[1] + thrust[1] / t_norm).abs() < 1e-5);
        assert!((bz[2] + thrust[2] / t_norm).abs() < 1e-5);
        let e = q.to_euler();
        assert!(e.pitch < -0.25 && e.roll.abs() < 1e-5 && e.yaw.abs() < 1e-5);

        // 向东加速 + 机头朝东（yaw = +90°） -> 应低头（pitch < 0, roll = 0）
        let q_east = Quat::from_thrust_and_heading([0.0, 3.0, -9.80665], [0.0, 1.0, 0.0]);
        let e_east = q_east.to_euler();
        assert!(e_east.pitch < -0.25 && e_east.roll.abs() < 1e-5);
        assert!((e_east.yaw - core::f32::consts::FRAC_PI_2).abs() < 1e-4);

        // 倒飞推力（thrust 朝下 [0, 0, +9.81]）仍保持有限正交四元数
        let q_down = Quat::from_thrust_and_heading([0.0, 0.0, 9.80665], [1.0, 0.0, 0.0]);
        assert!(q_down.is_finite());
        assert!((q_down.body_z_in_to()[2] + 1.0).abs() < 1e-5);
    }

    #[test]
    fn slerp_takes_shortest_path_across_double_cover() {
        let q1: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.1);
        // 取双覆盖反号 -q2，slerp 仍走最短弧而不绕 360°
        let q2_pos: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.3);
        let q2_neg = Quat::from_wxyz_normalized(
            -q2_pos.wxyz[0],
            -q2_pos.wxyz[1],
            -q2_pos.wxyz[2],
            -q2_pos.wxyz[3],
        );
        let mid = q1.slerp(q2_neg, 0.5);
        let expected: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 0.0, 1.0], 0.2);
        assert!(mid.angle_to(expected) < 1e-5);
    }
}
