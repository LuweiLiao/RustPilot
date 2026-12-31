//! 电子围栏配置、越界检测与多边形包含判断。

use crate::FailsafeAction;

/// 电子围栏多边形最大顶点数（零堆分配）
pub const MAX_FENCE_VERTICES: usize = 16;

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
