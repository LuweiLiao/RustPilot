#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 强类型坐标系、物理单位、全姿态 $SO(3)$ 四元数、$SE(3)$ 对偶四元数与信号滤波数学库。
//!
//! 设计原则：
//! 1. 零成本抽象：坐标系与量纲全部通过 `PhantomData` 在编译期强校验，运行期等价于裸 `[f32; 3]`。
//! 2. 全姿态无奇异：提供完整的 $SO(3)$ 指数/对数映射、SLERP、Tilt-Prioritized 姿态误差与 $SE(3)$ 对偶四元数，
//!    在 $\pm 90^\circ$ 俯仰及 $180^\circ$ 倒飞下完全避免万向节锁。
//! 3. 确定性与数值健壮性：提供 `is_finite` 校验与安全限幅，杜绝控制环 `NaN`/`Inf` 传播。

mod dcm;
pub mod dual_quat;
mod euler;
mod filter;
mod frames;
mod helpers;
mod quat;
mod so3;
mod vec3;

pub use dual_quat::DualQuat;
pub use euler::EulerRpy;
pub use filter::BiquadFilter;
pub use frames::{
    BodyFrd, Dimensionless, Meters, Mps, Mps2, NewtonMeters, Newtons, RadPerSec, Radians,
    WindFrame, WorldEnu, WorldNed,
};
pub use helpers::{clamp_f32, wrap_pi};
pub use quat::Quat;
pub use vec3::Vec3;

#[cfg(test)]
mod tests;
