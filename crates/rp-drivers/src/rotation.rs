//! 传感器安装旋转：[`SensorRotation`] 枚举及其三维旋转实现。

/// 传感器安装旋转枚举（严格对齐 ArduPilot `AP_Math/rotations.h` 约定）
///
/// 复合旋转 `A_B` 表示先施加 `A` 再施加 `B`（即 $R_B R_A \mathbf{v}$），
/// 将传感器本地坐标系向量映射至机体 FRD（前-右-下）坐标系。
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum SensorRotation {
    #[default]
    None,
    Yaw45,
    Yaw90,
    Yaw135,
    Yaw180,
    Yaw225,
    Yaw270,
    Yaw315,
    Roll180,
    Roll180Yaw45,
    Roll180Yaw90,
    Roll180Yaw135,
    Pitch180,
    Roll180Yaw225,
    Roll180Yaw270,
    Roll180Yaw315,
    Roll90,
    Roll90Yaw45,
    Roll90Yaw90,
    Roll90Yaw135,
    Roll270,
    Roll270Yaw45,
    Roll270Yaw90,
    Roll270Yaw135,
    Pitch90,
    Pitch270,
    Pitch180Yaw90,
    Pitch180Yaw270,
}

impl SensorRotation {
    #[inline(always)]
    const fn rot_x90(v: [f32; 3]) -> [f32; 3] {
        [v[0], -v[2], v[1]]
    }

    #[inline(always)]
    const fn rot_x180(v: [f32; 3]) -> [f32; 3] {
        [v[0], -v[1], -v[2]]
    }

    #[inline(always)]
    const fn rot_x270(v: [f32; 3]) -> [f32; 3] {
        [v[0], v[2], -v[1]]
    }

    #[inline(always)]
    const fn rot_y90(v: [f32; 3]) -> [f32; 3] {
        [v[2], v[1], -v[0]]
    }

    #[inline(always)]
    const fn rot_y180(v: [f32; 3]) -> [f32; 3] {
        [-v[0], v[1], -v[2]]
    }

    #[inline(always)]
    const fn rot_y270(v: [f32; 3]) -> [f32; 3] {
        [-v[2], v[1], v[0]]
    }

    #[inline(always)]
    fn rot_z45(v: [f32; 3]) -> [f32; 3] {
        const C: f32 = core::f32::consts::FRAC_1_SQRT_2;
        [C * (v[0] - v[1]), C * (v[0] + v[1]), v[2]]
    }

    #[inline(always)]
    const fn rot_z90(v: [f32; 3]) -> [f32; 3] {
        [-v[1], v[0], v[2]]
    }

    #[inline(always)]
    fn rot_z135(v: [f32; 3]) -> [f32; 3] {
        const C: f32 = core::f32::consts::FRAC_1_SQRT_2;
        [-C * (v[0] + v[1]), C * (v[0] - v[1]), v[2]]
    }

    #[inline(always)]
    const fn rot_z180(v: [f32; 3]) -> [f32; 3] {
        [-v[0], -v[1], v[2]]
    }

    #[inline(always)]
    fn rot_z225(v: [f32; 3]) -> [f32; 3] {
        const C: f32 = core::f32::consts::FRAC_1_SQRT_2;
        [-C * (v[0] - v[1]), -C * (v[0] + v[1]), v[2]]
    }

    #[inline(always)]
    const fn rot_z270(v: [f32; 3]) -> [f32; 3] {
        [v[1], -v[0], v[2]]
    }

    #[inline(always)]
    fn rot_z315(v: [f32; 3]) -> [f32; 3] {
        const C: f32 = core::f32::consts::FRAC_1_SQRT_2;
        [C * (v[0] + v[1]), -C * (v[0] - v[1]), v[2]]
    }

    /// 将传感器本地坐标 `[x, y, z]` 旋转至机体 FRD 坐标系
    #[inline]
    pub fn apply(self, v: [f32; 3]) -> [f32; 3] {
        match self {
            Self::None => v,
            Self::Yaw45 => Self::rot_z45(v),
            Self::Yaw90 => Self::rot_z90(v),
            Self::Yaw135 => Self::rot_z135(v),
            Self::Yaw180 => Self::rot_z180(v),
            Self::Yaw225 => Self::rot_z225(v),
            Self::Yaw270 => Self::rot_z270(v),
            Self::Yaw315 => Self::rot_z315(v),
            Self::Roll180 => Self::rot_x180(v),
            Self::Roll180Yaw45 => Self::rot_z45(Self::rot_x180(v)),
            Self::Roll180Yaw90 => Self::rot_z90(Self::rot_x180(v)),
            Self::Roll180Yaw135 => Self::rot_z135(Self::rot_x180(v)),
            Self::Pitch180 => Self::rot_y180(v),
            Self::Roll180Yaw225 => Self::rot_z225(Self::rot_x180(v)),
            Self::Roll180Yaw270 => Self::rot_z270(Self::rot_x180(v)),
            Self::Roll180Yaw315 => Self::rot_z315(Self::rot_x180(v)),
            Self::Roll90 => Self::rot_x90(v),
            Self::Roll90Yaw45 => Self::rot_z45(Self::rot_x90(v)),
            Self::Roll90Yaw90 => Self::rot_z90(Self::rot_x90(v)),
            Self::Roll90Yaw135 => Self::rot_z135(Self::rot_x90(v)),
            Self::Roll270 => Self::rot_x270(v),
            Self::Roll270Yaw45 => Self::rot_z45(Self::rot_x270(v)),
            Self::Roll270Yaw90 => Self::rot_z90(Self::rot_x270(v)),
            Self::Roll270Yaw135 => Self::rot_z135(Self::rot_x270(v)),
            Self::Pitch90 => Self::rot_y90(v),
            Self::Pitch270 => Self::rot_y270(v),
            Self::Pitch180Yaw90 => Self::rot_z90(Self::rot_y180(v)),
            Self::Pitch180Yaw270 => Self::rot_z270(Self::rot_y180(v)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensor_rotations_are_proper_so3_and_match_ardupilot() {
        let all = [
            SensorRotation::None,
            SensorRotation::Yaw45,
            SensorRotation::Yaw90,
            SensorRotation::Yaw135,
            SensorRotation::Yaw180,
            SensorRotation::Yaw225,
            SensorRotation::Yaw270,
            SensorRotation::Yaw315,
            SensorRotation::Roll180,
            SensorRotation::Roll180Yaw45,
            SensorRotation::Roll180Yaw90,
            SensorRotation::Roll180Yaw135,
            SensorRotation::Pitch180,
            SensorRotation::Roll180Yaw225,
            SensorRotation::Roll180Yaw270,
            SensorRotation::Roll180Yaw315,
            SensorRotation::Roll90,
            SensorRotation::Roll90Yaw45,
            SensorRotation::Roll90Yaw90,
            SensorRotation::Roll90Yaw135,
            SensorRotation::Roll270,
            SensorRotation::Roll270Yaw45,
            SensorRotation::Roll270Yaw90,
            SensorRotation::Roll270Yaw135,
            SensorRotation::Pitch90,
            SensorRotation::Pitch270,
            SensorRotation::Pitch180Yaw90,
            SensorRotation::Pitch180Yaw270,
        ];

        for rot in all {
            let ex = rot.apply([1.0, 0.0, 0.0]);
            let ey = rot.apply([0.0, 1.0, 0.0]);
            let ez = rot.apply([0.0, 0.0, 1.0]);
            // 验证正交且右手行列式 det = ex · (ey × ez) == +1
            let cross = [
                ey[1] * ez[2] - ey[2] * ez[1],
                ey[2] * ez[0] - ey[0] * ez[2],
                ey[0] * ez[1] - ey[1] * ez[0],
            ];
            let det = ex[0] * cross[0] + ex[1] * cross[1] + ex[2] * cross[2];
            assert!((det - 1.0).abs() < 1e-5, "{rot:?} det={det}");
            let v = [1.5, -2.25, 3.75];
            let rv = rot.apply(v);
            let norm_in = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
            let norm_out = rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2];
            assert!((norm_in - norm_out).abs() < 1e-4, "{rot:?} norm mismatch");
        }

        // 验证 CUAV X7+ ICM-42688-P 安装旋转：ROTATION_PITCH_180_YAW_270: (x, y, z) -> (y, x, -z)
        assert_eq!(
            SensorRotation::Pitch180Yaw270.apply([1.0, 2.0, 3.0]),
            [2.0, 1.0, -3.0]
        );
        // 验证 Yaw90: (x, y, z) -> (-y, x, z)
        assert_eq!(
            SensorRotation::Yaw90.apply([1.0, 2.0, 3.0]),
            [-2.0, 1.0, 3.0]
        );
    }
}
