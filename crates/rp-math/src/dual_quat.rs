//! 强类型单位对偶四元数（Unit Dual Quaternion）—— 刚体位姿李群 $SE(3)$ 无奇异表示。
//!
//! 数学约定：
//! - $\hat{q} = q_r + \varepsilon q_d$（$\varepsilon^2 = 0$），其中：
//!   * 实部 $q_r \in \mathbb{S}^3$ 表示 `From -> To` 的单位旋转四元数；
//!   * 对偶部 $q_d = \frac{1}{2} (0, \mathbf{t}) \otimes q_r$，其中 $\mathbf{t} \in \mathbb{R}^3$
//!     为 `From` 坐标系原点在 `To` 坐标系下的平移向量（单位：米）。
//! - 满足单位长度与 Plücker 正交约束：$\|q_r\| = 1,\; q_r \cdot q_d = 0$。
//! - 刚体点变换：$\mathbf{p}_{\text{to}} = R(q_r)\mathbf{p}_{\text{from}} + \mathbf{t}$。
//! - 支持精确 $SE(3)$ 李群/李代数映射（`log_se3` / `exp_se3`）、螺旋线性插值（`sclerp`）
//!   及机体旋量积分（`integrate_body_twist`），在 $\pm 90^\circ$ 垂直姿态与 $180^\circ$ 倒飞下完全无万向节锁。

use core::marker::PhantomData;

use crate::{clamp_f32, BodyFrd, Meters, Mps, Quat, RadPerSec, Vec3};

#[inline(always)]
fn quat_mul_raw(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [w1, x1, y1, z1] = a;
    let [w2, x2, y2, z2] = b;
    [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]
}

#[inline(always)]
fn quat_conj_raw(q: [f32; 4]) -> [f32; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

#[inline(always)]
fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// 强类型单位对偶四元数：表示从 `From` 坐标系到 `To` 坐标系的刚体位姿变换 $T \in SE(3)$。
///
/// 零堆分配，内存布局等价于 8 个 `f32`（32 字节）。
#[derive(Debug)]
pub struct DualQuat<From, To> {
    /// 旋转实部 $q_r$（单位四元数）
    pub real: Quat<From, To>,
    /// 平移对偶部 $q_d = \frac{1}{2} [0, t_x, t_y, t_z] \otimes q_r$
    pub dual: [f32; 4],
    _marker: PhantomData<(From, To)>,
}

impl<From, To> Copy for DualQuat<From, To> {}
impl<From, To> Clone for DualQuat<From, To> {
    #[inline(always)]
    fn clone(&self) -> Self {
        *self
    }
}
impl<From, To> PartialEq for DualQuat<From, To> {
    #[inline(always)]
    fn eq(&self, other: &Self) -> bool {
        self.real == other.real && self.dual == other.dual
    }
}

impl<From, To> DualQuat<From, To> {
    /// 单位位姿（零旋转、零平移）
    #[inline(always)]
    pub const fn identity() -> Self {
        Self {
            real: Quat::identity(),
            dual: [0.0; 4],
            _marker: PhantomData,
        }
    }

    /// 由单位旋转四元数与 `To` 系平移向量构造单位对偶四元数
    #[inline]
    pub fn from_rotation_translation(rot: Quat<From, To>, trans: Vec3<To, Meters>) -> Self {
        let r = Quat::from_wxyz_normalized(rot.wxyz[0], rot.wxyz[1], rot.wxyz[2], rot.wxyz[3]);
        let t_pure = [0.0, trans.raw[0], trans.raw[1], trans.raw[2]];
        let prod = quat_mul_raw(t_pure, r.wxyz);
        Self {
            real: r,
            dual: [0.5 * prod[0], 0.5 * prod[1], 0.5 * prod[2], 0.5 * prod[3]],
            _marker: PhantomData,
        }
    }

    /// 由原始实部与对偶部构造并投影回单位对偶四元数流形（单位长 + Plücker 正交）
    pub fn from_raw_normalized(real_wxyz: [f32; 4], dual_wxyz: [f32; 4]) -> Self {
        let n_sq = real_wxyz[0] * real_wxyz[0]
            + real_wxyz[1] * real_wxyz[1]
            + real_wxyz[2] * real_wxyz[2]
            + real_wxyz[3] * real_wxyz[3];
        let n = libm::sqrtf(n_sq);
        if n <= 1e-9 || !n.is_finite() {
            return Self::identity();
        }
        let inv_n = 1.0 / n;
        let qr = [
            real_wxyz[0] * inv_n,
            real_wxyz[1] * inv_n,
            real_wxyz[2] * inv_n,
            real_wxyz[3] * inv_n,
        ];
        let mut qd = [
            dual_wxyz[0] * inv_n,
            dual_wxyz[1] * inv_n,
            dual_wxyz[2] * inv_n,
            dual_wxyz[3] * inv_n,
        ];
        // 强制 Plücker 正交：q_r · q_d = 0
        let dot = qr[0] * qd[0] + qr[1] * qd[1] + qr[2] * qd[2] + qr[3] * qd[3];
        for i in 0..4 {
            qd[i] -= dot * qr[i];
            if !qd[i].is_finite() {
                qd[i] = 0.0;
            }
        }
        Self {
            real: Quat::from_wxyz_normalized(qr[0], qr[1], qr[2], qr[3]),
            dual: qd,
            _marker: PhantomData,
        }
    }

    /// 重新归一化并修复 Plücker 正交性（防止长期积分数值漂移）
    #[inline]
    pub fn normalized(&self) -> Self {
        Self::from_raw_normalized(self.real.wxyz, self.dual)
    }

    /// 检查全部分量是否有限
    #[inline]
    pub fn is_finite(&self) -> bool {
        self.real.wxyz.iter().all(|v| v.is_finite()) && self.dual.iter().all(|v| v.is_finite())
    }

    /// 提取旋转部分 $q_r \in SO(3)$
    #[inline(always)]
    pub const fn rotation(&self) -> Quat<From, To> {
        self.real
    }

    /// 提取平移向量 $\mathbf{t} = 2 q_d \otimes q_r^* \in \mathbb{R}^3$（在 `To` 坐标系下，单位：米）
    #[inline]
    pub fn translation(&self) -> Vec3<To, Meters> {
        let p = quat_mul_raw(self.dual, quat_conj_raw(self.real.wxyz));
        Vec3::new(2.0 * p[1], 2.0 * p[2], 2.0 * p[3])
    }

    /// 精确 $SE(3)$ 逆变换：$\hat{q}^{-1} = q_r^* + \varepsilon q_d^*$（映射 `To -> From`）
    #[inline]
    pub fn inverse(&self) -> DualQuat<To, From> {
        DualQuat {
            real: self.real.inverse(),
            dual: quat_conj_raw(self.dual),
            _marker: PhantomData,
        }
    }

    /// 刚体位姿复合：`first` (`From -> Mid`) 后接 `next` (`Mid -> To`)
    #[inline]
    pub fn compose<Mid>(next: DualQuat<Mid, To>, first: DualQuat<From, Mid>) -> DualQuat<From, To> {
        let qr = quat_mul_raw(next.real.wxyz, first.real.wxyz);
        let d1 = quat_mul_raw(next.real.wxyz, first.dual);
        let d2 = quat_mul_raw(next.dual, first.real.wxyz);
        let qd = [d1[0] + d2[0], d1[1] + d2[1], d1[2] + d2[2], d1[3] + d2[3]];
        DualQuat::from_raw_normalized(qr, qd)
    }

    /// 将 `From` 系三维点变换至 `To` 系：$\mathbf{p}_{\text{to}} = R(q_r)\mathbf{p}_{\text{from}} + \mathbf{t}$
    #[inline]
    pub fn transform_point(&self, p: Vec3<From, Meters>) -> Vec3<To, Meters> {
        self.real.transform(p) + self.translation()
    }

    /// 将 `From` 系自由向量（如速度/力）纯旋转至 `To` 系（不含平移）
    #[inline]
    pub fn transform_vector<Unit>(&self, v: Vec3<From, Unit>) -> Vec3<To, Unit> {
        self.real.transform(v)
    }

    /// 计算从当前位姿 `self` 到目标位姿 `target` 的局部相对位姿 $\hat{q}_e = \hat{q}^{-1} \otimes \hat{q}_d \in SE(3)$
    ///
    /// 自动执行最短路径双覆盖符号对齐（确保 $q_{r,e}.w \ge 0$），避免 $360^\circ$ 绕转。
    #[inline]
    pub fn relative_to(&self, target: Self) -> DualQuat<From, From> {
        let mut rel = DualQuat::compose(self.inverse(), target);
        if rel.real.wxyz[0] < 0.0 {
            rel.real = Quat::from_wxyz_normalized(
                -rel.real.wxyz[0],
                -rel.real.wxyz[1],
                -rel.real.wxyz[2],
                -rel.real.wxyz[3],
            );
            rel.dual = [-rel.dual[0], -rel.dual[1], -rel.dual[2], -rel.dual[3]];
        }
        rel
    }

    /// $SE(3)$ 李代数精确对数映射：$\hat{q} \mapsto (\boldsymbol{\phi}, \boldsymbol{\rho}) \in \mathfrak{se}(3)$
    ///
    /// 其中：
    /// - $\boldsymbol{\phi} = \mathrm{Log}_{SO(3)}(q_r)$ 为旋转向量（弧度），
    /// - $\boldsymbol{\rho} = J_l^{-1}(\boldsymbol{\phi})\,\mathbf{t}$ 为耦合平移旋量（米）。
    ///
    /// 在 $\theta \to 0$ 采用四阶泰勒展开，在 $\theta \to \pi$ 采用 $\cot(\theta/2)$ 形式，全程无奇点。
    pub fn log_se3(&self) -> ([f32; 3], [f32; 3]) {
        let phi = self.real.log_so3();
        let t = self.translation().raw;
        let theta_sq = phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2];
        let theta = libm::sqrtf(theta_sq);

        let phi_x_t = cross3(phi, t);
        let phi_x_phi_x_t = cross3(phi, phi_x_t);

        let coeff = if theta < 1e-3 {
            // 1/theta^2 - (1 + cos(theta)) / (2 * theta * sin(theta)) = 1/12 + theta^2/720 + ...
            (1.0 / 12.0) + theta_sq / 720.0
        } else {
            let (s_half, c_half) = libm::sincosf(0.5 * theta);
            let cot_half = c_half / s_half;
            (1.0 / theta_sq) - cot_half / (2.0 * theta)
        };

        let rho = [
            t[0] - 0.5 * phi_x_t[0] + coeff * phi_x_phi_x_t[0],
            t[1] - 0.5 * phi_x_t[1] + coeff * phi_x_phi_x_t[1],
            t[2] - 0.5 * phi_x_t[2] + coeff * phi_x_phi_x_t[2],
        ];
        (phi, rho)
    }

    /// $SE(3)$ 李代数精确指数映射：$(\boldsymbol{\phi}, \boldsymbol{\rho}) \in \mathfrak{se}(3) \mapsto \hat{q} \in SE(3)$
    pub fn exp_se3(phi: [f32; 3], rho: [f32; 3]) -> Self {
        let rot = Quat::exp_so3(phi);
        let theta_sq = phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2];
        let theta = libm::sqrtf(theta_sq);

        let (a, b) = if theta < 1e-3 {
            (0.5 - theta_sq / 24.0, (1.0 / 6.0) - theta_sq / 120.0)
        } else {
            let (s, c) = libm::sincosf(theta);
            ((1.0 - c) / theta_sq, (theta - s) / (theta_sq * theta))
        };

        let phi_x_rho = cross3(phi, rho);
        let phi_x_phi_x_rho = cross3(phi, phi_x_rho);
        let t = Vec3::new(
            rho[0] + a * phi_x_rho[0] + b * phi_x_phi_x_rho[0],
            rho[1] + a * phi_x_rho[1] + b * phi_x_phi_x_rho[1],
            rho[2] + a * phi_x_rho[2] + b * phi_x_phi_x_rho[2],
        );
        Self::from_rotation_translation(rot, t)
    }

    /// 螺旋线性插值（ScLERP: Screw Linear Interpolation），沿 $SE(3)$ 最短恒速螺旋测地线插值
    pub fn sclerp(&self, other: Self, t: f32) -> Self {
        let u = clamp_f32(t, 0.0, 1.0);
        let rel = self.relative_to(other);
        let (phi, rho) = rel.log_se3();
        let step = DualQuat::<From, From>::exp_se3(
            [phi[0] * u, phi[1] * u, phi[2] * u],
            [rho[0] * u, rho[1] * u, rho[2] * u],
        );
        DualQuat::compose(*self, step)
    }

    /// 使用机体角速度 $\boldsymbol{\omega}_b$ 与机体线速度 $\mathbf{v}_b$ 在 $SE(3)$ 上右乘指数积分
    pub fn integrate_body_twist(
        &self,
        omega_body: Vec3<BodyFrd, RadPerSec>,
        vel_body: Vec3<BodyFrd, Mps>,
        dt_s: f32,
    ) -> Self {
        let phi = [
            omega_body.raw[0] * dt_s,
            omega_body.raw[1] * dt_s,
            omega_body.raw[2] * dt_s,
        ];
        let rho = [
            vel_body.raw[0] * dt_s,
            vel_body.raw[1] * dt_s,
            vel_body.raw[2] * dt_s,
        ];
        let step = DualQuat::<From, From>::exp_se3(phi, rho);
        DualQuat::compose(*self, step)
    }
}

impl<From, To> Default for DualQuat<From, To> {
    fn default() -> Self {
        Self::identity()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EulerRpy, WorldNed};
    use core::f32::consts::{FRAC_PI_2, PI};

    #[test]
    fn dual_quat_roundtrip_compose_inverse_and_transform_point() {
        let rot: Quat<BodyFrd, WorldNed> = Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
        let pos: Vec3<WorldNed, Meters> = Vec3::new(12.5, -4.25, -8.0);
        let dq = DualQuat::from_rotation_translation(rot, pos);

        // Plücker 正交性
        let dot: f32 = (0..4).map(|i| dq.real.wxyz[i] * dq.dual[i]).sum();
        assert!(dot.abs() < 1e-6, "Plücker dot = {dot}");

        // 平移还原
        let t_rec = dq.translation();
        for i in 0..3 {
            assert!((t_rec.raw[i] - pos.raw[i]).abs() < 1e-5);
        }

        // 点变换与逆变换互逆
        let p_body: Vec3<BodyFrd, Meters> = Vec3::new(1.2, -0.7, 0.4);
        let p_ned = dq.transform_point(p_body);
        let inv = dq.inverse();
        let p_back = inv.transform_point(p_ned);
        for i in 0..3 {
            assert!((p_back.raw[i] - p_body.raw[i]).abs() < 1e-4);
        }

        // dq^-1 * dq = identity
        let eye = DualQuat::compose(inv, dq);
        assert!(eye.real.angle_to(Quat::identity()) < 1e-5);
        assert!(eye.translation().norm() < 1e-4);
    }

    #[test]
    fn dual_quat_log_exp_roundtrip_at_90deg_pitch_and_180deg_inversion() {
        let cases = [
            // 小角度
            (
                Quat::<BodyFrd, WorldNed>::from_euler(EulerRpy {
                    roll: 0.02,
                    pitch: -0.01,
                    yaw: 0.03,
                }),
                Vec3::new(1.0, -2.0, 0.5),
            ),
            // +90° 垂直冲天（欧拉角万向节锁奇点）
            (
                Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2),
                Vec3::new(5.0, 3.0, -10.0),
            ),
            // 180° 完全倒飞
            (
                Quat::<BodyFrd, WorldNed>::from_axis_angle([1.0, 0.0, 0.0], PI),
                Vec3::new(-3.0, 7.0, -2.0),
            ),
            // 任意复合大角度
            (
                Quat::<BodyFrd, WorldNed>::from_axis_angle([1.0, 2.0, -1.0], 2.7),
                Vec3::new(15.0, -9.0, -4.5),
            ),
        ];

        for (rot, pos) in cases {
            let dq = DualQuat::from_rotation_translation(rot, pos);
            let (phi, rho) = dq.log_se3();
            assert!(phi.iter().all(|v| v.is_finite()));
            assert!(rho.iter().all(|v| v.is_finite()));

            let rebuilt = DualQuat::<BodyFrd, WorldNed>::exp_se3(phi, rho);
            assert!(
                rebuilt.real.angle_to(dq.real) < 1e-4,
                "rotation mismatch: {}",
                rebuilt.real.angle_to(dq.real)
            );
            let pos_err = (rebuilt.translation() - dq.translation()).norm();
            assert!(pos_err < 1e-3, "translation mismatch: {pos_err}");
        }
    }

    #[test]
    fn dual_quat_sclerp_interpolates_geodesically_through_vertical_and_inverted_pose() {
        let start: DualQuat<BodyFrd, WorldNed> = DualQuat::identity();
        let target: DualQuat<BodyFrd, WorldNed> = DualQuat::from_rotation_translation(
            Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2),
            Vec3::new(0.0, 0.0, -10.0),
        );

        let mid = start.sclerp(target, 0.5);
        assert!(mid.is_finite());
        let expected_mid_rot = Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2 * 0.5);
        assert!(mid.real.angle_to(expected_mid_rot) < 1e-4);

        let end = start.sclerp(target, 1.0);
        assert!(end.real.angle_to(target.real) < 1e-4);
        assert!((end.translation() - target.translation()).norm() < 1e-3);
    }

    #[test]
    fn dual_quat_integrate_body_twist_matches_straight_and_circular_motion() {
        // 绕机体 Z 轴以 pi/2 rad/s 旋转并沿机体 X 轴前进 2 m/s，持续 1 s（400 步）
        let mut pose: DualQuat<BodyFrd, WorldNed> = DualQuat::identity();
        let dt = 0.0025;
        let omega = Vec3::new(0.0, 0.0, FRAC_PI_2);
        let vel = Vec3::new(2.0, 0.0, 0.0);
        for _ in 0..400 {
            pose = pose.integrate_body_twist(omega, vel, dt);
        }
        // 精确解析解：半径 R = v/w = 4/pi，四分之一圆后位置 = [R, R, 0]，偏航 90°
        let r = 2.0 / FRAC_PI_2;
        let pos = pose.translation();
        assert!((pos.x() - r).abs() < 1e-3, "x={}, expected={}", pos.x(), r);
        assert!((pos.y() - r).abs() < 1e-3, "y={}, expected={}", pos.y(), r);
        assert!(pos.z().abs() < 1e-4);
        let expected_q = Quat::<BodyFrd, WorldNed>::from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_2);
        assert!(pose.real.angle_to(expected_q) < 1e-3);
    }
}
