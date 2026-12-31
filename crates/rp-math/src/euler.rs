//! ZYX 航空欧拉角及其与四元数的互转。

use crate::{clamp_f32, Quat};

/// 欧拉角（ZYX 航空次序：Roll-Pitch-Yaw，弧度）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct EulerRpy {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

impl<From, To> Quat<From, To> {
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
}
