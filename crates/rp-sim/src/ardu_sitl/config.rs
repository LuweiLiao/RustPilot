//! SITL 启动配置：Home 地理原点与可插拔物理后端选择。

use crate::json_backend::JsonPhysicsClient;
use crate::RigidBodyPlant;

const EARTH_RADIUS_M: f64 = 6_378_137.0;

/// Home 地理坐标原点（与 ArduPilot `--home lat,lon,alt,hdg` 完全一致）
#[derive(Copy, Clone, Debug)]
pub struct SitlHome {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f32,
    pub heading_deg: f32,
}

impl Default for SitlHome {
    fn default() -> Self {
        Self {
            lat_deg: 31.2304,
            lon_deg: 121.4737,
            alt_m: 10.0,
            heading_deg: 0.0,
        }
    }
}

impl SitlHome {
    /// 解析 `lat,lon,alt,hdg` 字符串
    pub fn parse(spec: &str) -> Option<Self> {
        let mut it = spec.split(',');
        let lat_deg: f64 = it.next()?.trim().parse().ok()?;
        let lon_deg: f64 = it.next()?.trim().parse().ok()?;
        let alt_m: f32 = it.next()?.trim().parse().ok()?;
        let heading_deg: f32 = it.next().and_then(|s| s.trim().parse().ok()).unwrap_or(0.0);
        if lat_deg.is_finite()
            && lon_deg.is_finite()
            && alt_m.is_finite()
            && heading_deg.is_finite()
        {
            Some(Self {
                lat_deg,
                lon_deg,
                alt_m,
                heading_deg,
            })
        } else {
            None
        }
    }

    pub fn lat_e7(&self) -> i32 {
        (self.lat_deg * 1e7).round() as i32
    }

    pub fn lon_e7(&self) -> i32 {
        (self.lon_deg * 1e7).round() as i32
    }

    pub fn alt_mm(&self) -> i32 {
        (self.alt_m * 1000.0).round() as i32
    }

    /// 局部 NED（米）转 WGS84 `(lat_e7, lon_e7, alt_amsl_mm)`
    pub fn ned_to_geo(&self, pos_ned: [f32; 3]) -> (i32, i32, i32) {
        let lat_rad = self.lat_deg.to_radians();
        let d_lat_deg = (pos_ned[0] as f64 / EARTH_RADIUS_M).to_degrees();
        let cos_lat = lat_rad.cos().abs().max(1e-4);
        let d_lon_deg = (pos_ned[1] as f64 / (EARTH_RADIUS_M * cos_lat)).to_degrees();
        let lat_e7 = ((self.lat_deg + d_lat_deg) * 1e7).round() as i32;
        let lon_e7 = ((self.lon_deg + d_lon_deg) * 1e7).round() as i32;
        let alt_amsl_mm = ((self.alt_m - pos_ned[2]) * 1000.0).round() as i32;
        (lat_e7, lon_e7, alt_amsl_mm)
    }

    /// WGS84 `(lat_deg, lon_deg, rel_alt_m)` 转局部 NED（米）
    pub fn geo_to_ned(&self, lat_deg: f64, lon_deg: f64, rel_alt_m: f32) -> [f32; 3] {
        let lat_rad = self.lat_deg.to_radians();
        let north = ((lat_deg - self.lat_deg).to_radians() * EARTH_RADIUS_M) as f32;
        let east = ((lon_deg - self.lon_deg).to_radians() * EARTH_RADIUS_M * lat_rad.cos()) as f32;
        [north, east, -rel_alt_m]
    }
}

/// 可插拔 6-DOF 物理后端（内置确定性刚体 或 外部 ArduPilot JSON UDP `9002`）
#[derive(Debug)]
pub enum PhysicsBackend {
    Internal(RigidBodyPlant),
    ExternalJson(Box<JsonPhysicsClient>),
}

impl PhysicsBackend {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Internal(_) => "internal-6dof",
            Self::ExternalJson(_) => "ardupilot-json-9002",
        }
    }
}
