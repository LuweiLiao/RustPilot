//! 全机型制导与外环导航控制器的对外门面（纯 `no_std`，零堆分配）：只声明子模块并重导出公共类型。

mod fixed_wing_l1;
mod fixed_wing_landing;
mod fixed_wing_tecs;
mod landing_detector;
mod multicopter;
mod vtol_transition;

pub use fixed_wing_l1::{L1Config, L1Controller};
pub use fixed_wing_landing::{
    FixedWingLandingConfig, FixedWingLandingController, FixedWingLandingOutput,
    FixedWingLandingPhase,
};
pub use fixed_wing_tecs::{TecsConfig, TecsController, TecsOutput};
pub use landing_detector::LandingDetector;
pub use multicopter::{MulticopterNavConfig, MulticopterNavController};
pub use vtol_transition::{VtolBlend, VtolPhase, VtolTransitionConfig, VtolTransitionManager};

/// 标准重力加速度（m/s^2），各子模块共用
const GRAVITY_MPS2: f32 = 9.80665;

#[cfg(test)]
mod tests;
