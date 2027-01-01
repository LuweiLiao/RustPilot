#![forbid(unsafe_code)]

//! RustPilot 确定性锁步 SITL 引擎（Bit-Exact Lockstep Simulation）。
//!
//! 直接复用与 STM32/i.MX RT/GD32 相同的 `no_std` 估计器、控制器、控制分配器、安全解锁门禁与日志编码器，
//! 在主机 PC / Linux CI 上实现千倍速确定性回归测试与 MAVLink v2 UDP 实时联调。

pub mod ardu_sitl;
pub mod fixed_wing;
pub mod json_backend;
mod plant;
pub mod scenarios;
mod sensors;
mod session;
#[cfg(test)]
mod tests;
mod types;

pub use session::SitlSession;
pub use types::RigidBodyPlant;
