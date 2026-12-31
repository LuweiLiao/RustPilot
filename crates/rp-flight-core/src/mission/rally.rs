//! 备降集结点与最近返航目标选择。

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
