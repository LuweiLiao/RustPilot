//! 自主航点任务引擎（MissionStore）、电子围栏（GeoFence）与备降点（RallyStore）。
//!
//! 全程纯 `no_std`、`#![forbid(unsafe_code)]`、固定静态数组，零堆分配。

mod commands;
mod fence;
mod item;
mod rally;
mod store;

pub use commands::{
    MAV_CMD_DO_JUMP, MAV_CMD_DO_SET_SERVO, MAV_CMD_DO_VTOL_TRANSITION, MAV_CMD_NAV_LAND,
    MAV_CMD_NAV_LOITER_TIME, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_UNLIM,
    MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT, MAV_FRAME_GLOBAL,
    MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_LOCAL_NED,
};
pub use fence::{
    point_in_polygon, FenceBreach, GeoFenceChecker, GeoFenceConfig, MAX_FENCE_VERTICES,
};
pub use item::MissionItem;
pub use rally::{RallyPoint, RallyStore};
pub use store::MissionStore;

#[cfg(test)]
mod tests;
