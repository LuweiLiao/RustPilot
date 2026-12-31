//! $SO(3)$ 流形运算：指数/对数映射、SLERP、最短弧与姿态误差。

use crate::{clamp_f32, Dimensionless, Quat, Vec3};

impl<From, To> Quat<From, To> {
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
        let q_tilt: Quat<From, From> = Quat::from_two_unit_vectors([0.0, 0.0, 1.0], z_des_body);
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
