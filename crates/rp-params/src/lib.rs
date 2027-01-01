#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 双层参数系统：SI 强类型内核 + ArduPilot 兼容命名/单位映射层。
//!
//! - 地面站看到标准 ≤16 字节 ArduPilot 参数名及惯用单位（如 `WPNAV_SPEED` 为 cm/s）
//! - 飞控内核热路径直接读取强类型 SI 国际单位字段（零字符串查找、零堆分配）
//! - 内置 CRC32 校验帧格式，供内部 Flash A/B 双区与 FRAM 掉电安全持久化

mod core_params;
mod defaults;
pub mod devid;
mod dispatch;
mod extended;
pub mod extended_params;
mod groups;
pub mod journal;
mod meta;
mod param_table;
#[cfg(test)]
mod tests;

pub use core_params::{
    CoreParams, RC_OPTION_ARM_DISARM, RC_OPTION_ARM_DISARM_AIRMODE, RC_OPTION_DO_NOTHING,
    RC_OPTION_MOTOR_ESTOP, RC_OPTION_MOTOR_INTERLOCK,
};
pub use extended::ExtendedParams;
pub use extended_params::{EXTENDED_PARAM_COUNT, EXTENDED_PARAM_TABLE};
pub use groups::{ParamGenerations, ParamGroupId};
pub use meta::{crc32_ieee, crc32_ieee_update, ParamError, ParamMeta};
pub use param_table::PARAM_TABLE;
