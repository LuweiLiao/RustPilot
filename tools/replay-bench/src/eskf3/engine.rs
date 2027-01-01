//! 单通道 `Eskf3Core` / 三通道 `MultiLaneEskf3` 的统一驱动。

use rp_ap_compat::{DfRpki, DfRpko, DF_RPKI_BARO, DF_RPKI_GNSS, DF_RPKI_INIT_EULER, DF_RPKI_MAG};
use rp_bus::{ImuFiltered, TimestampUs};
use rp_estimator::{Eskf3Core, EskfConfig, MultiLaneEskf3};
use rp_math::{EulerRpy, Vec3};

pub(crate) const LANES: usize = 3;

pub(crate) enum Engine {
    Single(Box<Eskf3Core>),
    Multi(Box<MultiLaneEskf3<LANES>>),
}

/// 由 `RPKI` IMU 记录还原内核输入
pub(crate) fn imu_from(rec: &DfRpki) -> ImuFiltered {
    let [gx, gy, gz, ax, ay, az] = rec.v;
    let dt = rec.r[0];
    ImuFiltered {
        sample_time: TimestampUs(rec.time_us),
        gyro: Vec3::new(gx, gy, gz),
        accel: Vec3::new(ax, ay, az),
        delta_angle_rad: [gx * dt, gy * dt, gz * dt],
        delta_vel_mps: [ax * dt, ay * dt, az * dt],
        delta_dt_s: dt,
        healthy: rec.r[1] != 0.0,
    }
}

impl Engine {
    pub(crate) fn new(multi_lane: bool) -> Self {
        if multi_lane {
            Self::Multi(Box::new(MultiLaneEskf3::new(EskfConfig::default())))
        } else {
            Self::Single(Box::new(Eskf3Core::new(EskfConfig::default())))
        }
    }

    /// 应用一条非 IMU 输入；类型未知返回 `false`
    pub(crate) fn apply_observation(&mut self, rec: &DfRpki) -> bool {
        let v = rec.v;
        let obs = TimestampUs(rec.obs_us);
        match rec.kind {
            DF_RPKI_BARO => {
                let _ = match self {
                    Self::Single(e) => e.fuse_baro_at(obs, v[0], rec.r[0]),
                    Self::Multi(e) => e.fuse_baro_at(obs, v[0], rec.r[0]),
                };
            }
            DF_RPKI_GNSS => {
                let pos = Vec3::new(v[0], v[1], v[2]);
                let vel = Vec3::new(v[3], v[4], v[5]);
                let [pv, vv] = rec.r;
                let _ = match self {
                    Self::Single(e) => e.fuse_gnss_pos_vel_at(obs, pos, vel, pv, vv),
                    Self::Multi(e) => e.fuse_gnss_pos_vel_at(obs, pos, vel, pv, vv),
                };
            }
            DF_RPKI_MAG => {
                let mag = [v[0], v[1], v[2]];
                let _ = match self {
                    Self::Single(e) => e.fuse_mag_at(obs, mag, v[3], rec.r[0]),
                    Self::Multi(e) => e.fuse_mag_at(obs, mag, v[3], rec.r[0]),
                };
            }
            DF_RPKI_INIT_EULER => {
                let rpy = EulerRpy {
                    roll: v[0],
                    pitch: v[1],
                    yaw: v[2],
                };
                match self {
                    Self::Single(e) => e.set_initial_euler(rpy),
                    Self::Multi(e) => e.set_initial_euler(rpy),
                }
            }
            _ => return false,
        }
        true
    }

    /// 主通道当前状态
    pub(crate) fn output(&self, time_us: u64) -> DfRpko {
        let (lane, core) = match self {
            Self::Single(e) => (0, Some(&**e)),
            Self::Multi(e) => (e.active_lane(), e.lane(usize::from(e.active_lane()))),
        };
        core.map_or_else(DfRpko::default, |c| snapshot(c, time_us, lane))
    }
}

/// 单条通道的输出快照（即 `RPKO` 记录内容）
pub(crate) fn snapshot(core: &Eskf3Core, time_us: u64, lane: u8) -> DfRpko {
    let e = core.euler();
    let ext = core.extended_state();
    DfRpko {
        time_us,
        lane,
        rpy_rad: [e.roll, e.pitch, e.yaw],
        vel_ned: core.velocity_ned().raw,
        pos_ned: core.position_ned().raw,
        wind_ne: ext.wind_ne_mps,
        terrain_m: ext.terrain_height_m,
    }
}
