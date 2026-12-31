//! WGS-84 经纬高到本地切平面 NED 的投影。

use super::GnssFix;

/// WGS-84 地球赤道半径（米）
pub const WGS84_RADIUS_M: f64 = 6_378_137.0;

/// 纯安全 `no_std` 双精度余弦（在 `[-π/2, π/2]` 全纬度域误差 `< 1e-15`）
pub(super) fn cos_f64(rad: f64) -> f64 {
    const PI: f64 = core::f64::consts::PI;
    const TWO_PI: f64 = core::f64::consts::TAU;
    const HALF_PI: f64 = core::f64::consts::FRAC_PI_2;

    if !rad.is_finite() {
        return 1.0;
    }
    let mut x = rad % TWO_PI;
    if x > PI {
        x -= TWO_PI;
    } else if x < -PI {
        x += TWO_PI;
    }
    let sign = if x > HALF_PI {
        x = PI - x;
        -1.0
    } else if x < -HALF_PI {
        x = -PI - x;
        -1.0
    } else {
        1.0
    };

    let x2 = x * x;
    // 1 - x^2/2! + x^4/4! - ... - x^18/18! (Horner 形式，精度 < 1e-15)
    let mut term = 1.0;
    let mut sum = 1.0;
    let mut k = 1u32;
    while k <= 9 {
        let denom = ((2 * k - 1) * (2 * k)) as f64;
        term = -term * x2 / denom;
        sum += term;
        k += 1;
    }
    sign * sum
}

/// 本地导航坐标系原点（WGS-84 经纬高 -> 本地切平面 NED）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GeoOrigin {
    pub lat0_1e7: i32,
    pub lon0_1e7: i32,
    pub alt0_mm: i32,
}

impl GeoOrigin {
    pub const fn new(lat0_1e7: i32, lon0_1e7: i32, alt0_mm: i32) -> Self {
        Self {
            lat0_1e7,
            lon0_1e7,
            alt0_mm,
        }
    }

    pub const fn from_fix(fix: &GnssFix) -> Self {
        Self {
            lat0_1e7: fix.lat_deg_1e7,
            lon0_1e7: fix.lon_deg_1e7,
            alt0_mm: fix.alt_msl_mm,
        }
    }

    /// 将 GNSS 定位点投影至本地 NED 切平面坐标 `[north_m, east_m, down_m]`（单位：米）
    pub fn gnss_to_local_ned(&self, fix: &GnssFix) -> [f32; 3] {
        const DEG_1E7_TO_RAD: f64 = (core::f64::consts::PI / 180.0) * 1e-7;

        let dlat_rad = ((fix.lat_deg_1e7 as i64) - (self.lat0_1e7 as i64)) as f64 * DEG_1E7_TO_RAD;
        let dlon_rad = ((fix.lon_deg_1e7 as i64) - (self.lon0_1e7 as i64)) as f64 * DEG_1E7_TO_RAD;
        let lat0_rad = (self.lat0_1e7 as f64) * DEG_1E7_TO_RAD;

        let north_m = dlat_rad * WGS84_RADIUS_M;
        let east_m = dlon_rad * WGS84_RADIUS_M * cos_f64(lat0_rad);
        let down_m = -(((fix.alt_msl_mm as i64) - (self.alt0_mm as i64)) as f64) * 1e-3;

        [north_m as f32, east_m as f32, down_m as f32]
    }
}
