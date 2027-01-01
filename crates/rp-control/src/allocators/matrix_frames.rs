//! 单一职责：`MatrixAllocator` 的 ArduPilot 标准机架工厂（混控因子与既有 `QuadX/HexaX/OctoXAllocator` 逐项一致）。
//!
//! 偏航因子约定：CCW = +1，CW = -1；滚转因子 -1 表示机体右侧电机，俯仰因子 +1 表示机头侧电机。

use super::matrix::{MatrixAllocator, MatrixFrame, MotorGeometry};

const SIN60: f32 = 0.866_025_4;
const S225: f32 = 0.382_683_43; // sin(22.5°)
const C225: f32 = 0.923_879_5; // cos(22.5°)
const CW: f32 = -1.0;
const CCW: f32 = 1.0;

const fn m(roll: f32, pitch: f32, yaw: f32) -> MotorGeometry {
    MotorGeometry::new(roll, pitch, yaw)
}

/// `FRAME_CLASS=1 / FRAME_TYPE=1`：M1=FR(CCW), M2=RL(CCW), M3=FL(CW), M4=RR(CW)
pub const QUAD_X: [MotorGeometry; 4] = [
    m(-1.0, 1.0, CCW),
    m(1.0, -1.0, CCW),
    m(1.0, 1.0, CW),
    m(-1.0, -1.0, CW),
];

/// `FRAME_CLASS=1 / FRAME_TYPE=0`：M1=右(CCW), M2=左(CCW), M3=前(CW), M4=后(CW)
pub const QUAD_PLUS: [MotorGeometry; 4] = [
    m(-1.0, 0.0, CCW),
    m(1.0, 0.0, CCW),
    m(0.0, 1.0, CW),
    m(0.0, -1.0, CW),
];

/// `FRAME_CLASS=2 / FRAME_TYPE=1`：90° CW, -90° CCW, -30° CW, 150° CCW, 30° CCW, -150° CW
pub const HEXA_X: [MotorGeometry; 6] = [
    m(-1.0, 0.0, CW),
    m(1.0, 0.0, CCW),
    m(0.5, SIN60, CW),
    m(-0.5, -SIN60, CCW),
    m(-0.5, SIN60, CCW),
    m(0.5, -SIN60, CW),
];

/// `FRAME_CLASS=3 / FRAME_TYPE=1`：22.5° CW, 202.5° CW, 67.5° CCW, 157.5° CCW,
/// 337.5° CCW, 247.5° CCW, 292.5° CW, 112.5° CW
pub const OCTO_X: [MotorGeometry; 8] = [
    m(-S225, C225, CW),
    m(S225, -C225, CW),
    m(-C225, S225, CCW),
    m(-S225, -C225, CCW),
    m(S225, C225, CCW),
    m(C225, -S225, CCW),
    m(C225, S225, CW),
    m(-C225, -S225, CW),
];

/// `FRAME_CLASS=5 / FRAME_TYPE=0`（Y6 默认）：上下共轴三臂，M4/M6 为尾臂
pub const Y6: [MotorGeometry; 6] = [
    m(-1.0, 0.666, CCW),
    m(1.0, 0.666, CW),
    m(1.0, 0.666, CCW),
    m(0.0, -1.333, CW),
    m(-1.0, 0.666, CW),
    m(0.0, -1.333, CCW),
];

/// `FRAME_CLASS=4 / FRAME_TYPE=1`（OctaQuad X 共轴八旋翼）：45°, -45°, -135°, 135° 各上下两桨
pub const COAX_OCTO_X: [MotorGeometry; 8] = [
    m(-1.0, 1.0, CCW),
    m(1.0, 1.0, CW),
    m(1.0, -1.0, CCW),
    m(-1.0, -1.0, CW),
    m(1.0, 1.0, CCW),
    m(-1.0, 1.0, CW),
    m(-1.0, -1.0, CCW),
    m(1.0, -1.0, CW),
];

impl<const N: usize> MatrixAllocator<N> {
    /// 四旋翼 X 型（需 `N >= 4`）
    pub fn quad_x() -> Self {
        const { assert!(N >= 4, "quad_x needs N >= 4") };
        Self::from_geometry(MatrixFrame::QuadX, &QUAD_X)
    }

    /// 四旋翼十字型（需 `N >= 4`）
    pub fn quad_plus() -> Self {
        const { assert!(N >= 4, "quad_plus needs N >= 4") };
        Self::from_geometry(MatrixFrame::QuadPlus, &QUAD_PLUS)
    }

    /// 六旋翼 X 型（需 `N >= 6`）
    pub fn hexa_x() -> Self {
        const { assert!(N >= 6, "hexa_x needs N >= 6") };
        Self::from_geometry(MatrixFrame::HexaX, &HEXA_X)
    }

    /// 八旋翼 X 型（需 `N >= 8`）
    pub fn octo_x() -> Self {
        const { assert!(N >= 8, "octo_x needs N >= 8") };
        Self::from_geometry(MatrixFrame::OctoX, &OCTO_X)
    }

    /// Y6 共轴六旋翼（需 `N >= 6`）
    pub fn y6() -> Self {
        const { assert!(N >= 6, "y6 needs N >= 6") };
        Self::from_geometry(MatrixFrame::Y6, &Y6)
    }

    /// OctaQuad X 共轴八旋翼（需 `N >= 8`）
    pub fn coax_octo() -> Self {
        const { assert!(N >= 8, "coax_octo needs N >= 8") };
        Self::from_geometry(MatrixFrame::CoaxOcto, &COAX_OCTO_X)
    }
}
