//! Terrain 数据和地形跟随服务。
//!
//! ArduPilot 的地形服务包含下载、缓存、插值和高度保护。这里先提供一个固定
//! 容量的本地高程网格，控制环只读取已经缓存的结果，不在热路径分配内存。

use libm::floorf;
use rp_math::clamp_f32;

pub const TERRAIN_GRID_CELLS: usize = 32;
pub const TERRAIN_GRID_STORAGE: usize = TERRAIN_GRID_CELLS * TERRAIN_GRID_CELLS;

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct TerrainQuery {
    pub altitude_m: f32,
    pub slope_mps: [f32; 2],
    pub clearance_m: f32,
    pub age_s: f32,
    pub valid: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TerrainGrid {
    origin_ne_m: [f32; 2],
    cell_size_m: f32,
    width: u8,
    height: u8,
    heights_m: [f32; TERRAIN_GRID_STORAGE],
    valid: [bool; TERRAIN_GRID_STORAGE],
    age_s: f32,
}

impl Default for TerrainGrid {
    fn default() -> Self {
        Self::new()
    }
}

impl TerrainGrid {
    pub const fn new() -> Self {
        Self {
            origin_ne_m: [0.0; 2],
            cell_size_m: 10.0,
            width: TERRAIN_GRID_CELLS as u8,
            height: TERRAIN_GRID_CELLS as u8,
            heights_m: [0.0; TERRAIN_GRID_STORAGE],
            valid: [false; TERRAIN_GRID_STORAGE],
            age_s: 1.0e9,
        }
    }

    pub fn configure(&mut self, origin_ne_m: [f32; 2], cell_size_m: f32) {
        self.origin_ne_m = origin_ne_m;
        self.cell_size_m = cell_size_m.max(0.1);
        self.clear();
    }

    pub fn clear(&mut self) {
        self.valid.fill(false);
        self.age_s = 1.0e9;
    }

    pub fn advance_time(&mut self, dt_s: f32) {
        self.age_s = (self.age_s + clamp_f32(dt_s, 0.0, 5.0)).min(1.0e9);
    }

    pub fn set_cell(&mut self, x: usize, y: usize, altitude_m: f32) -> bool {
        if x >= self.width as usize || y >= self.height as usize || !altitude_m.is_finite() {
            return false;
        }
        let idx = y * TERRAIN_GRID_CELLS + x;
        self.heights_m[idx] = altitude_m;
        self.valid[idx] = true;
        self.age_s = 0.0;
        true
    }

    pub fn query(&self, position_ne_m: [f32; 2], vehicle_altitude_m: f32) -> TerrainQuery {
        if !vehicle_altitude_m.is_finite()
            || !position_ne_m[0].is_finite()
            || !position_ne_m[1].is_finite()
        {
            return TerrainQuery::default();
        }
        let fx = (position_ne_m[0] - self.origin_ne_m[0]) / self.cell_size_m;
        let fy = (position_ne_m[1] - self.origin_ne_m[1]) / self.cell_size_m;
        if fx < 0.0 || fy < 0.0 || fx >= (self.width - 1) as f32 || fy >= (self.height - 1) as f32 {
            return TerrainQuery::default();
        }
        let x = floorf(fx) as usize;
        let y = floorf(fy) as usize;
        let tx = fx - x as f32;
        let ty = fy - y as f32;
        let i00 = y * TERRAIN_GRID_CELLS + x;
        let i10 = i00 + 1;
        let i01 = i00 + TERRAIN_GRID_CELLS;
        let i11 = i01 + 1;
        if !(self.valid[i00] && self.valid[i10] && self.valid[i01] && self.valid[i11]) {
            return TerrainQuery::default();
        }
        let h0 = self.heights_m[i00] * (1.0 - tx) + self.heights_m[i10] * tx;
        let h1 = self.heights_m[i01] * (1.0 - tx) + self.heights_m[i11] * tx;
        let altitude = h0 * (1.0 - ty) + h1 * ty;
        let slope_n = (self.heights_m[i10] - self.heights_m[i00]) / self.cell_size_m;
        let slope_e = (self.heights_m[i01] - self.heights_m[i00]) / self.cell_size_m;
        TerrainQuery {
            altitude_m: altitude,
            slope_mps: [slope_n, slope_e],
            clearance_m: vehicle_altitude_m - altitude,
            age_s: self.age_s,
            valid: self.age_s < 10.0,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TerrainFollower {
    pub enabled: bool,
    pub target_clearance_m: f32,
    pub min_clearance_m: f32,
    pub max_climb_mps: f32,
    pub max_descent_mps: f32,
}

impl Default for TerrainFollower {
    fn default() -> Self {
        Self {
            enabled: false,
            target_clearance_m: 30.0,
            min_clearance_m: 8.0,
            max_climb_mps: 3.0,
            max_descent_mps: 2.0,
        }
    }
}

impl TerrainFollower {
    pub fn target_altitude(&self, query: TerrainQuery, current_altitude_m: f32) -> Option<f32> {
        if !self.enabled || !query.valid || !current_altitude_m.is_finite() {
            return None;
        }
        let desired = query.altitude_m + self.target_clearance_m.max(self.min_clearance_m);
        let delta = desired - current_altitude_m;
        let limited = clamp_f32(delta, -self.max_descent_mps, self.max_climb_mps);
        Some(current_altitude_m + limited)
    }

    pub fn clearance_warning(&self, query: TerrainQuery) -> bool {
        query.valid && query.clearance_m < self.min_clearance_m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bilinear_query_and_terrain_follow_target_are_stable() {
        let mut grid = TerrainGrid::new();
        grid.configure([0.0, 0.0], 10.0);
        for y in 0..3 {
            for x in 0..3 {
                assert!(grid.set_cell(x, y, (x + y) as f32));
            }
        }
        let q = grid.query([5.0, 5.0], 20.0);
        assert!(q.valid);
        assert!((q.altitude_m - 1.0).abs() < 1e-5);
        assert!((q.clearance_m - 19.0).abs() < 1e-5);
        let follower = TerrainFollower {
            enabled: true,
            target_clearance_m: 10.0,
            ..TerrainFollower::default()
        };
        assert_eq!(follower.target_altitude(q, 5.0), Some(8.0));
        assert!(!follower.clearance_warning(q));
    }
}
