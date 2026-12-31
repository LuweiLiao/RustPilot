//! 生产级多传感器标定套件（100% `#![no_std]`、`#![forbid(unsafe_code)]`、零堆分配）。
//!
//! 覆盖飞控实飞闭环必备的四大核心组件：
//! 1. [`SensorCalibrationData`]：紧凑、内联的陀螺仪/加速度计/磁力计前向补偿参数与热路径变换；
//! 2. [`GyroCalibrator`]：带静止检测（陀螺步进/偏离 + 加速度在线方差）的陀螺零偏标定器；
//! 3. [`AccelCalibrator`]：兼容 ArduPilot 6 面标定协议（`MAV_CMD_PREFLIGHT_CALIBRATION` / `42429`）的
//!    6 参数 Gauss-Newton / Levenberg-Marquardt 椭球精修求解器（抗每面 5°+ 摆放倾角）；
//! 4. [`MagCalibrator`]：固定 96 点空间均匀采样缓冲 + MAVLink `MAG_CAL_PROGRESS` 80-bit 覆盖掩码 +
//!    两阶段标定（阶段一：`f64` Kasa 代数球面拟合；阶段二：6 参数 LM 阻尼对角软铁/硬铁椭球精修）。

mod accel;
mod boot_gyro;
mod gyro;
mod linalg;
mod mag;
mod mag_solve;
mod types;

#[cfg(test)]
mod test_support;
#[cfg(test)]
mod tests;

pub use accel::AccelCalibrator;
pub use boot_gyro::BootGyroCalibrator;
pub use gyro::GyroCalibrator;
pub use mag::MagCalibrator;
pub use types::{
    AccelCalResult, AccelFace, BootGyroCalState, CalError, GyroCalStatus, ImuCalibration,
    MagCalProgress, MagCalResult, PerImuCalibration, SensorCalibrationData, MAG_CAL_MAX_SAMPLES,
    STANDARD_GRAVITY_MPS2,
};
