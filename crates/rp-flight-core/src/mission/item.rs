//! 单条任务项及其到局部 NED 坐标的换算。

use core::f64::consts::PI;

use super::commands::{
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_LOITER_TIME, MAV_CMD_NAV_LOITER_TURNS, MAV_CMD_NAV_LOITER_UNLIM,
    MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT, MAV_FRAME_GLOBAL,
    MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_LOCAL_NED,
};

/// 单条 MAVLink 兼容航点/任务指令条目
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MissionItem {
    pub seq: u16,
    pub frame: u8,
    pub command: u16,
    pub current: bool,
    pub autocontinue: bool,
    pub params: [f32; 4],
    /// 纬度（deg * 1e7）或 `LOCAL_NED` 下的北向坐标（m * 1e4）
    pub x_lat_1e7: i32,
    /// 经度（deg * 1e7）或 `LOCAL_NED` 下的东向坐标（m * 1e4）
    pub y_lon_1e7: i32,
    /// 高度（米；相对高度帧下为相对 Home 高度，全局帧下为海拔高度，LOCAL_NED 下为正高度/上向米数）
    pub z_alt_m: f32,
}

impl Default for MissionItem {
    fn default() -> Self {
        Self {
            seq: 0,
            frame: MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command: MAV_CMD_NAV_WAYPOINT,
            current: false,
            autocontinue: true,
            params: [0.0; 4],
            x_lat_1e7: 0,
            y_lon_1e7: 0,
            z_alt_m: 0.0,
        }
    }
}

impl MissionItem {
    /// 便捷构造局部 NED 航点（`north_m`, `east_m`, 相对地面高度 `alt_m > 0`）
    pub const fn local_ned_waypoint(seq: u16, north_m: f32, east_m: f32, alt_m: f32) -> Self {
        Self {
            seq,
            frame: MAV_FRAME_LOCAL_NED,
            command: MAV_CMD_NAV_WAYPOINT,
            current: seq == 0,
            autocontinue: true,
            params: [0.0; 4],
            x_lat_1e7: (north_m * 10_000.0) as i32,
            y_lon_1e7: (east_m * 10_000.0) as i32,
            z_alt_m: alt_m,
        }
    }

    /// 判断是否为导航类指令（具有目标位置或机动行为）
    pub const fn is_nav_command(&self) -> bool {
        matches!(
            self.command,
            MAV_CMD_NAV_WAYPOINT
                | MAV_CMD_NAV_LOITER_UNLIM
                | MAV_CMD_NAV_LOITER_TURNS
                | MAV_CMD_NAV_LOITER_TIME
                | MAV_CMD_NAV_RETURN_TO_LAUNCH
                | MAV_CMD_NAV_LAND
                | MAV_CMD_NAV_TAKEOFF
        )
    }

    /// 将航点坐标转换为局部 NED `[north_m, east_m, down_m]`（相对 Home 原点）
    pub fn to_local_ned(&self, home_lat_1e7: i32, home_lon_1e7: i32, home_alt_m: f32) -> [f32; 3] {
        if self.frame == MAV_FRAME_LOCAL_NED {
            let n = (self.x_lat_1e7 as f32) * 1e-4;
            let e = (self.y_lon_1e7 as f32) * 1e-4;
            let d = -self.z_alt_m;
            return [n, e, d];
        }

        const EARTH_RADIUS_M: f64 = 6_378_137.0;
        const DEG2RAD: f64 = PI / 180.0;

        let d_lat_rad = ((self.x_lat_1e7 as i64 - home_lat_1e7 as i64) as f64) * 1e-7 * DEG2RAD;
        let d_lon_rad = ((self.y_lon_1e7 as i64 - home_lon_1e7 as i64) as f64) * 1e-7 * DEG2RAD;
        let home_lat_rad = (home_lat_1e7 as f64) * 1e-7 * DEG2RAD;

        let north = (d_lat_rad * EARTH_RADIUS_M) as f32;
        let east = (d_lon_rad * EARTH_RADIUS_M * libm::cos(home_lat_rad)) as f32;
        let rel_alt = if self.frame == MAV_FRAME_GLOBAL {
            self.z_alt_m - home_alt_m
        } else {
            self.z_alt_m
        };
        [north, east, -rel_alt]
    }
}
