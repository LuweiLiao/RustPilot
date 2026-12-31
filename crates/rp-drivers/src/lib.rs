#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 芯片无关纯传感器驱动编解码与契约层（基于 `rp-pal`，零堆分配）。
//!
//! 覆盖 CUAV X7+ 全传感器栈及主流飞控器件：
//! - [`icm42688p`]：TDK ICM-42688-P 高精度 6 轴 IMU
//! - [`icm20689`]：TDK ICM-20689 冗余 6 轴 IMU
//! - [`ms5611`]：TE Connectivity MS5611 气压计（官方二阶温度补偿 + ISA 气压高度）
//! - [`rm3100`]：PNI RM3100 工业级三轴地磁传感器
//! - [`mag`]：IST8310 / QMC5883L / RM3100 磁力计
//! - [`airspeed`]：MS4525DO 差压空速计
//! - [`esc`]：DShot / 双向 DShot 电调协议

pub mod airspeed;
pub mod esc;
pub mod ext_sensors;
pub mod icm20689;
pub mod icm42688p;
pub mod mag;
pub mod ms5611;
pub mod rm3100;

mod imu;
mod reg_init;
mod rotation;

pub use imu::{ImuChip, ImuDriver, GRAVITY_MSS};
pub use reg_init::RegInit;
pub use rotation::SensorRotation;
