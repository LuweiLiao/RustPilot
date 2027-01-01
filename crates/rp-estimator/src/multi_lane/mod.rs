//! 每 IMU 一条滤波通道的多通道估计器（15 态 [`MultiLaneEskf`] 与 24 态 [`MultiLaneEskf3`]）
//! 以及与滤波器无关的健康评分 / 主通道选择器。

mod eskf15;
mod eskf3;
mod selector;

#[cfg(test)]
mod tests;

pub use eskf15::MultiLaneEskf;
pub use eskf3::MultiLaneEskf3;
pub use selector::{LaneResetEvent, LaneSample, LaneScore, LaneSelector, LaneSwitchConfig};
