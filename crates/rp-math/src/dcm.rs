//! 方向余弦矩阵（DCM）相关：矩阵转四元数、机体轴、航向提取与推力定姿。

use crate::{clamp_f32, BodyFrd, Quat, WorldNed};

impl<From, To> Quat<From, To> {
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
            [
                -thrust_ned[0] / tn,
                -thrust_ned[1] / tn,
                -thrust_ned[2] / tn,
            ]
        } else {
            [0.0, 0.0, 1.0]
        };

        let hn = libm::sqrtf(
            heading_ned[0] * heading_ned[0]
                + heading_ned[1] * heading_ned[1]
                + heading_ned[2] * heading_ned[2],
        );
        let mut h = if hn > 1e-6 && hn.is_finite() {
            [
                heading_ned[0] / hn,
                heading_ned[1] / hn,
                heading_ned[2] / hn,
            ]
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
