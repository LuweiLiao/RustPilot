//! 自主航点任务引擎（MissionStore）、电子围栏（GeoFence）与备降点（RallyStore）。
//!
//! 全程纯 `no_std`、`#![forbid(unsafe_code)]`、固定静态数组，零堆分配。

use core::f64::consts::PI;

use crate::FailsafeAction;

// --- MAVLink 坐标系常量 ---
pub const MAV_FRAME_GLOBAL: u8 = 0;
pub const MAV_FRAME_LOCAL_NED: u8 = 1;
pub const MAV_FRAME_GLOBAL_RELATIVE_ALT: u8 = 3;

// --- MAVLink 任务指令常量（对齐 ArduPilot Mission Planner / QGC） ---
pub const MAV_CMD_NAV_WAYPOINT: u16 = 16;
pub const MAV_CMD_NAV_LOITER_UNLIM: u16 = 17;
pub const MAV_CMD_NAV_LOITER_TURNS: u16 = 18;
pub const MAV_CMD_NAV_LOITER_TIME: u16 = 19;
pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;
pub const MAV_CMD_NAV_LAND: u16 = 21;
pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;
pub const MAV_CMD_DO_JUMP: u16 = 177;
pub const MAV_CMD_DO_SET_SERVO: u16 = 183;
pub const MAV_CMD_DO_VTOL_TRANSITION: u16 = 3000;

/// 电子围栏多边形最大顶点数（零堆分配）
pub const MAX_FENCE_VERTICES: usize = 16;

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

/// 静态固定容量航点任务存储引擎（默认容量 `N = 64`，支持 MAVLink 上传协议与 `DO_JUMP` 循环执行）
#[derive(Clone, Debug)]
pub struct MissionStore<const N: usize = 64> {
    items: [MissionItem; N],
    present: [bool; N],
    jump_remaining: [i16; N],
    expected_count: u16,
    count: usize,
    current_idx: usize,
}

impl<const N: usize> Default for MissionStore<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> MissionStore<N> {
    pub fn new() -> Self {
        Self {
            items: [MissionItem::default(); N],
            present: [false; N],
            jump_remaining: [-1; N],
            expected_count: 0,
            count: 0,
            current_idx: 0,
        }
    }

    /// 清空全部任务条目并重置游标
    pub fn clear(&mut self) {
        self.present = [false; N];
        self.jump_remaining = [-1; N];
        self.expected_count = 0;
        self.count = 0;
        self.current_idx = 0;
    }

    /// 宣告任务总条数（对应 MAVLink `MISSION_COUNT`）；超出静态容量时返回 `false`
    pub fn set_expected_count(&mut self, count: u16) -> bool {
        if (count as usize) > N {
            return false;
        }
        self.clear();
        self.expected_count = count;
        true
    }

    /// 写入单条任务项（按 `item.seq` 索引存放）；若 `seq >= N` 返回 `false`
    pub fn set_item(&mut self, item: MissionItem) -> bool {
        let idx = item.seq as usize;
        if idx >= N {
            return false;
        }
        self.items[idx] = item;
        self.present[idx] = true;
        self.jump_remaining[idx] = if item.command == MAV_CMD_DO_JUMP {
            item.params[1] as i16
        } else {
            -1
        };
        if idx + 1 > self.count {
            self.count = idx + 1;
        }
        if self.expected_count < self.count as u16 {
            self.expected_count = self.count as u16;
        }
        if item.current {
            self.current_idx = idx;
        }
        true
    }

    /// 读取指定序号任务项
    pub fn get_item(&self, index: usize) -> Option<&MissionItem> {
        if index < self.count && self.present[index] {
            Some(&self.items[index])
        } else {
            None
        }
    }

    /// 读取当前正在执行的任务项
    pub fn current_item(&self) -> Option<&MissionItem> {
        self.get_item(self.current_idx)
    }

    /// 返回当前已存储的任务条数
    #[inline(always)]
    pub const fn len(&self) -> usize {
        self.count
    }

    #[inline(always)]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// 检查 `0..expected_count` 全部航点是否接收完整
    pub fn is_complete(&self) -> bool {
        let exp = self.expected_count as usize;
        if exp == 0 || exp > N {
            return false;
        }
        self.present[..exp].iter().all(|&p| p)
    }

    #[inline(always)]
    pub const fn current_index(&self) -> usize {
        self.current_idx
    }

    /// 显式切换当前任务索引（如收到 `MISSION_SET_CURRENT`）
    pub fn set_current_index(&mut self, index: usize) -> bool {
        if index < self.count && self.present[index] {
            self.current_idx = index;
            true
        } else {
            false
        }
    }

    /// 重置任务执行游标至第 0 项，并恢复所有 `DO_JUMP` 重复计数器
    pub fn reset_to_start(&mut self) {
        self.current_idx = 0;
        for i in 0..self.count {
            if self.present[i] && self.items[i].command == MAV_CMD_DO_JUMP {
                self.jump_remaining[i] = self.items[i].params[1] as i16;
            }
        }
    }

    /// 推进到下一条可执行任务项（自动解析 `DO_JUMP` 循环跳转，防死循环）
    pub fn advance(&mut self) -> Option<&MissionItem> {
        if self.count == 0 || self.current_idx >= self.count {
            return None;
        }
        let mut next = self.current_idx + 1;
        let mut hops = 0usize;

        while next < self.count && hops < 8 {
            if !self.present[next] {
                next += 1;
                hops += 1;
                continue;
            }
            if self.items[next].command == MAV_CMD_DO_JUMP {
                let target_seq = self.items[next].params[0] as usize;
                let rem = self.jump_remaining[next];
                if target_seq < self.count && self.present[target_seq] && (rem > 0 || rem == -1) {
                    if rem > 0 {
                        self.jump_remaining[next] = rem - 1;
                    }
                    next = target_seq;
                    hops += 1;
                    continue;
                } else {
                    next += 1;
                    hops += 1;
                    continue;
                }
            }
            self.current_idx = next;
            return Some(&self.items[next]);
        }

        self.current_idx = self.count;
        None
    }
}

/// 电子围栏越界标志位
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct FenceBreach {
    pub max_radius: bool,
    pub max_alt: bool,
    pub min_alt: bool,
    pub polygon: bool,
}

impl FenceBreach {
    #[inline(always)]
    pub const fn any(&self) -> bool {
        self.max_radius || self.max_alt || self.min_alt || self.polygon
    }
}

/// 电子围栏配置（圆柱半径 + 最小/最大高度 + 最多 16 顶点局部 NED 包含多边形）
#[derive(Copy, Clone, Debug)]
pub struct GeoFenceConfig {
    pub enabled: bool,
    /// 最大水平半径（米，`<= 0.0` 表示关闭）
    pub max_radius_m: f32,
    /// 最大相对高度（米，`<= 0.0` 表示关闭）
    pub max_alt_m: f32,
    /// 是否启用最低高度保护
    pub min_alt_enabled: bool,
    /// 最低相对高度（米）
    pub min_alt_m: f32,
    /// 包含多边形顶点（局部 NED `[north_m, east_m]`）
    pub polygon_vertices: [[f32; 2]; MAX_FENCE_VERTICES],
    /// 有效顶点数（`< 3` 表示不启用多边形围栏）
    pub polygon_len: usize,
    /// 触发越界后的建议 Failsafe 动作
    pub breach_action: FailsafeAction,
}

impl Default for GeoFenceConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            max_radius_m: 300.0,
            max_alt_m: 120.0,
            min_alt_enabled: false,
            min_alt_m: 0.0,
            polygon_vertices: [[0.0; 2]; MAX_FENCE_VERTICES],
            polygon_len: 0,
            breach_action: FailsafeAction::ReturnToLaunch,
        }
    }
}

/// 电子围栏实时检测器
#[derive(Copy, Clone, Debug, Default)]
pub struct GeoFenceChecker {
    pub config: GeoFenceConfig,
}

impl GeoFenceChecker {
    pub const fn new(config: GeoFenceConfig) -> Self {
        Self { config }
    }

    /// 设置包含多边形顶点（最多 16 个局部 NED `[north_m, east_m]` 顶点）
    pub fn set_polygon(&mut self, vertices: &[[f32; 2]]) -> bool {
        if vertices.len() > MAX_FENCE_VERTICES {
            return false;
        }
        self.config.polygon_vertices = [[0.0; 2]; MAX_FENCE_VERTICES];
        for (i, &v) in vertices.iter().enumerate() {
            self.config.polygon_vertices[i] = v;
        }
        self.config.polygon_len = vertices.len();
        true
    }

    /// 检查载具当前局部 NED 位置是否越过电子围栏，返回 `(FenceBreach, 推荐 FailsafeAction)`
    pub fn check(&self, pos_ned: [f32; 3], home_ned: [f32; 3]) -> (FenceBreach, FailsafeAction) {
        if !self.config.enabled {
            return (FenceBreach::default(), FailsafeAction::None);
        }

        let dn = pos_ned[0] - home_ned[0];
        let de = pos_ned[1] - home_ned[1];
        let alt_above_home = -(pos_ned[2] - home_ned[2]);

        let max_radius = self.config.max_radius_m > 0.0
            && (dn * dn + de * de) > self.config.max_radius_m * self.config.max_radius_m;
        let max_alt = self.config.max_alt_m > 0.0 && alt_above_home > self.config.max_alt_m;
        let min_alt = self.config.min_alt_enabled && alt_above_home < self.config.min_alt_m;

        let poly_len = self.config.polygon_len.min(MAX_FENCE_VERTICES);
        let polygon = if poly_len >= 3 {
            !point_in_polygon(
                [pos_ned[0], pos_ned[1]],
                &self.config.polygon_vertices[..poly_len],
            )
        } else {
            false
        };

        let breach = FenceBreach {
            max_radius,
            max_alt,
            min_alt,
            polygon,
        };
        let action = if breach.any() {
            self.config.breach_action
        } else {
            FailsafeAction::None
        };
        (breach, action)
    }
}

/// 二维射线法（Ray-Casting）判断点是否位于包含多边形内部（零除零风险）
pub fn point_in_polygon(pt: [f32; 2], verts: &[[f32; 2]]) -> bool {
    let n = verts.len();
    if n < 3 {
        return true;
    }
    let (px, py) = (pt[0], pt[1]);
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (verts[i][0], verts[i][1]);
        let (xj, yj) = (verts[j][0], verts[j][1]);
        if ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// 备降集结点（Rally Point，局部 NED 坐标）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct RallyPoint {
    pub pos_ned: [f32; 3],
    pub break_alt_m: f32,
    pub land_dir_rad: f32,
}

impl RallyPoint {
    pub const fn from_ned(north_m: f32, east_m: f32, down_m: f32) -> Self {
        Self {
            pos_ned: [north_m, east_m, down_m],
            break_alt_m: 15.0,
            land_dir_rad: 0.0,
        }
    }
}

/// 备降点存储表（默认最多 8 个备降点），RTL 时自动选取距当前位置最近的备降点或 Home
#[derive(Clone, Debug)]
pub struct RallyStore<const N: usize = 8> {
    points: [RallyPoint; N],
    len: usize,
}

impl<const N: usize> Default for RallyStore<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> RallyStore<N> {
    pub const fn new() -> Self {
        Self {
            points: [RallyPoint {
                pos_ned: [0.0; 3],
                break_alt_m: 15.0,
                land_dir_rad: 0.0,
            }; N],
            len: 0,
        }
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }

    pub fn add(&mut self, point: RallyPoint) -> bool {
        if self.len >= N {
            return false;
        }
        self.points[self.len] = point;
        self.len += 1;
        true
    }

    pub fn set(&mut self, idx: usize, point: RallyPoint) -> bool {
        if idx >= N {
            return false;
        }
        self.points[idx] = point;
        if idx + 1 > self.len {
            self.len = idx + 1;
        }
        true
    }

    pub fn get(&self, idx: usize) -> Option<&RallyPoint> {
        if idx < self.len {
            Some(&self.points[idx])
        } else {
            None
        }
    }

    #[inline(always)]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline(always)]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// 在 `home_ned` 与所有已注册备降点中，选择水平距离当前位置 `pos_ned` 最近的目标 `[N, E, D]`
    pub fn nearest_rtl_target(&self, pos_ned: [f32; 3], home_ned: [f32; 3]) -> [f32; 3] {
        let mut best = home_ned;
        let dn0 = pos_ned[0] - home_ned[0];
        let de0 = pos_ned[1] - home_ned[1];
        let mut best_dist_sq = dn0 * dn0 + de0 * de0;

        for i in 0..self.len {
            let p = self.points[i].pos_ned;
            let dn = pos_ned[0] - p[0];
            let de = pos_ned[1] - p[1];
            let d2 = dn * dn + de * de;
            if d2 < best_dist_sq {
                best_dist_sq = d2;
                best = p;
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mission_store_crud_advance_and_do_jump() {
        let mut store: MissionStore<64> = MissionStore::new();
        assert!(store.set_expected_count(4));
        assert!(!store.is_complete());

        assert!(store.set_item(MissionItem::local_ned_waypoint(0, 10.0, 0.0, 15.0)));
        assert!(store.set_item(MissionItem::local_ned_waypoint(1, 30.0, 20.0, 20.0)));
        assert!(store.set_item(MissionItem {
            seq: 2,
            command: MAV_CMD_DO_JUMP,
            params: [1.0, 1.0, 0.0, 0.0], // 跳回 WP1 重复 1 次
            ..Default::default()
        }));
        assert!(store.set_item(MissionItem {
            seq: 3,
            command: MAV_CMD_NAV_RETURN_TO_LAUNCH,
            ..Default::default()
        }));

        assert!(store.is_complete());
        assert_eq!(store.len(), 4);
        assert_eq!(store.current_index(), 0);
        assert_eq!(store.get_item(1).unwrap().command, MAV_CMD_NAV_WAYPOINT);

        // 0 -> 1
        assert_eq!(store.advance().unwrap().seq, 1);
        // 1 -> 遇 DO_JUMP(seq=2, repeat=1) 跳回 1
        assert_eq!(store.advance().unwrap().seq, 1);
        // 再次推进：DO_JUMP 次数耗尽 -> 进入 RTL (seq=3)
        assert_eq!(store.advance().unwrap().seq, 3);
        // 结束
        assert!(store.advance().is_none());

        store.reset_to_start();
        assert_eq!(store.current_index(), 0);
    }

    #[test]
    fn geofence_checks_cylinder_altitude_and_polygon() {
        let mut checker = GeoFenceChecker::new(GeoFenceConfig {
            enabled: true,
            max_radius_m: 100.0,
            max_alt_m: 50.0,
            min_alt_enabled: true,
            min_alt_m: 2.0,
            breach_action: FailsafeAction::ReturnToLaunch,
            ..Default::default()
        });
        // 设置 100m x 100m 正方形包含围栏（N in [-50, 50], E in [-50, 50]）
        assert!(checker.set_polygon(&[
            [-50.0, -50.0],
            [50.0, -50.0],
            [50.0, 50.0],
            [-50.0, 50.0],
        ]));

        // 安全点（内部、半径内、高度 20m）
        let (b_ok, act_ok) = checker.check([10.0, -15.0, -20.0], [0.0, 0.0, 0.0]);
        assert!(!b_ok.any());
        assert_eq!(act_ok, FailsafeAction::None);

        // 越出多边形但未超圆柱半径（N=60, E=0）
        let (b_poly, act_poly) = checker.check([60.0, 0.0, -20.0], [0.0, 0.0, 0.0]);
        assert!(b_poly.polygon && !b_poly.max_radius);
        assert_eq!(act_poly, FailsafeAction::ReturnToLaunch);

        // 同时超圆柱半径与最大高度（N=120, E=30, alt=65m）
        let (b_both, act_both) = checker.check([120.0, 30.0, -65.0], [0.0, 0.0, 0.0]);
        assert!(b_both.max_radius && b_both.max_alt && b_both.polygon);
        assert_eq!(act_both, FailsafeAction::ReturnToLaunch);

        // 低于最小高度保护（alt=1.0m < 2.0m）
        let (b_min, _) = checker.check([0.0, 0.0, -1.0], [0.0, 0.0, 0.0]);
        assert!(b_min.min_alt);
    }

    #[test]
    fn rally_store_selects_nearest_target_to_vehicle() {
        let mut rally: RallyStore<8> = RallyStore::new();
        assert!(rally.add(RallyPoint::from_ned(200.0, 0.0, -15.0)));
        assert!(rally.add(RallyPoint::from_ned(0.0, 300.0, -20.0)));

        // 位于 (180, 10) 时，第一备降点 (200, 0) 比 Home (0, 0) 近得多
        let near_rally = rally.nearest_rtl_target([180.0, 10.0, -30.0], [0.0, 0.0, 0.0]);
        assert!((near_rally[0] - 200.0).abs() < 1e-4);

        // 位于 (15, 10) 时，Home 最近
        let near_home = rally.nearest_rtl_target([15.0, 10.0, -30.0], [0.0, 0.0, 0.0]);
        assert!(near_home[0].abs() < 1e-4 && near_home[1].abs() < 1e-4);
    }

    #[test]
    fn mission_item_converts_global_wgs84_to_local_ned() {
        let home_lat = 300_000_000; // 30.0 deg N
        let home_lon = 1_200_000_000; // 120.0 deg E
        // 北移 0.001 deg (~111.3 m), 高度 25 m
        let wp = MissionItem {
            seq: 0,
            frame: MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command: MAV_CMD_NAV_WAYPOINT,
            x_lat_1e7: home_lat + 10_000,
            y_lon_1e7: home_lon,
            z_alt_m: 25.0,
            ..Default::default()
        };
        let ned = wp.to_local_ned(home_lat, home_lon, 50.0);
        assert!((ned[0] - 111.32).abs() < 0.5, "expected ~111.3m north, got {}", ned[0]);
        assert!(ned[1].abs() < 1e-3);
        assert!((ned[2] - (-25.0)).abs() < 1e-3);
    }
}
