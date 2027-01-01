//! EKF3 风格 24 态全耦合误差状态卡尔曼滤波器。
//!
//! 误差状态 $\delta\mathbf x \in \mathbb R^{24}$：
//! `[θ(3), v_ned(3), p_ned(3), b_g(3), b_a(3), wind_ne(2), mag_earth(3), mag_body(3), terrain(1)]`。
//! 与旧版"15 态核心 + 独立对角扩展态"不同，本实现维护单一的 24×24 协方差 $P$：
//! 空速 / 侧滑观测通过 $\partial h/\partial(\mathbf v, \mathbf w, \boldsymbol\theta)$ 同时修正速度、风速与姿态；
//! 测距通过 $\partial h/\partial(p_z, h_t, \boldsymbol\theta)$ 同时修正高度与地形；
//! 三轴磁场矢量通过 $\partial h/\partial(\boldsymbol\theta, \mathbf m_e, \mathbf m_b)$ 同时修正航向与地磁状态。
//! 所有观测采用对称标量 Joseph 更新 + NIS 门限，并经延迟环做时间对齐（`*_at`）。

mod accessors;
mod config;
mod covariance;
mod fuse_air;
mod fuse_core;
mod fuse_mag;
mod fuse_terrain;
mod predict;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_aux;

pub use crate::multi_lane::MultiLaneEskf3;
pub use config::Ekf3ExtConfig;

use rp_bus::TimestampUs;
use rp_math::{BodyFrd, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

use crate::eskf::{DelayBuffer, OutputPredictor, DEFAULT_DELAY_SLOTS};
use crate::{EskfConfig, EskfFusionStats, LaneHealth};

pub const EKF3_STATE_DIM: usize = 24;
pub const EKF3_COV_LEN: usize = EKF3_STATE_DIM * EKF3_STATE_DIM;
pub const EKF3_IDX_THETA: usize = 0;
pub const EKF3_IDX_VEL: usize = 3;
pub const EKF3_IDX_POS: usize = 6;
pub const EKF3_IDX_GYRO_BIAS: usize = 9;
pub const EKF3_IDX_ACCEL_BIAS: usize = 12;
pub const EKF3_IDX_WIND_NE: usize = 15;
pub const EKF3_IDX_MAG_EARTH: usize = 17;
pub const EKF3_IDX_MAG_BODY: usize = 20;
pub const EKF3_IDX_TERRAIN: usize = 23;

/// 扩展状态名义值（`terrain_height_m` 为地形相对导航原点的高度，向上为正）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Ekf3ExtendedState {
    pub wind_ne_mps: [f32; 2],
    pub mag_earth_ut: [f32; 3],
    pub mag_body_ut: [f32; 3],
    pub terrain_height_m: f32,
}

/// 辅助传感器融合计数
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Ekf3AuxStats {
    pub airspeed_accepted: u32,
    pub airspeed_rejected: u32,
    pub sideslip_accepted: u32,
    pub range_accepted: u32,
    pub range_rejected: u32,
    pub flow_accepted: u32,
    pub flow_rejected: u32,
    pub mag_vector_accepted: u32,
}

#[derive(Copy, Clone, Debug, Default)]
struct BaroAux {
    offset_m: f32,
    initialized: bool,
    reject_streak: u8,
    pending_alt_m: f32,
}

#[derive(Copy, Clone, Debug, Default)]
struct MagAux {
    declination_rad: f32,
    norm_ema_ut: f32,
    initialized: bool,
    /// 地磁地球场 / 机体场已由测量初始化，可做三轴矢量融合
    field_initialized: bool,
    /// 低通机体角速率模长（rad/s），用于判断是否处于机动（硬铁可观）
    rate_lpf_rad_s: f32,
}

#[derive(Copy, Clone, Debug, Default)]
struct GnssAux {
    active: bool,
    last_fuse_us: TimestampUs,
    reject_streak: u8,
}

/// 24 态全耦合 EKF3 单通道
#[derive(Clone, Debug)]
pub struct Eskf3Core {
    config: EskfConfig,
    ext_cfg: Ekf3ExtConfig,
    timestamp: TimestampUs,
    att_b2n: Quat<BodyFrd, WorldNed>,
    vel_ned: Vec3<WorldNed, Mps>,
    pos_ned: Vec3<WorldNed, Meters>,
    gyro_bias: Vec3<BodyFrd, RadPerSec>,
    accel_bias: Vec3<BodyFrd, Mps2>,
    last_gyro_corr: Vec3<BodyFrd, RadPerSec>,
    last_accel_corr: Vec3<BodyFrd, Mps2>,
    extended: Ekf3ExtendedState,
    covariance: [f32; EKF3_COV_LEN],
    baro: BaroAux,
    mag: MagAux,
    gnss: GnssAux,
    terrain_initialized: bool,
    wind_initialized: bool,
    delay_buf: DelayBuffer<DEFAULT_DELAY_SLOTS>,
    last_snapshot_us: TimestampUs,
    output: OutputPredictor,
    lane: LaneHealth,
    stats: EskfFusionStats,
    aux_stats: Ekf3AuxStats,
    extended_enabled: bool,
    last_airspeed_mps: Option<f32>,
}

impl Eskf3Core {
    pub fn new(config: EskfConfig) -> Self {
        Self::with_ext_config(config, Ekf3ExtConfig::default())
    }

    pub fn with_ext_config(config: EskfConfig, ext_cfg: Ekf3ExtConfig) -> Self {
        let mut core = Self {
            config,
            ext_cfg,
            timestamp: TimestampUs(0),
            att_b2n: Quat::identity(),
            vel_ned: Vec3::zero(),
            pos_ned: Vec3::zero(),
            gyro_bias: Vec3::zero(),
            accel_bias: Vec3::zero(),
            last_gyro_corr: Vec3::zero(),
            last_accel_corr: Vec3::zero(),
            extended: Ekf3ExtendedState {
                mag_earth_ut: [25.0, 0.0, 40.0],
                ..Ekf3ExtendedState::default()
            },
            covariance: [0.0; EKF3_COV_LEN],
            baro: BaroAux::default(),
            mag: MagAux::default(),
            gnss: GnssAux::default(),
            terrain_initialized: false,
            wind_initialized: false,
            delay_buf: DelayBuffer::new(),
            last_snapshot_us: TimestampUs(0),
            output: OutputPredictor::new(ext_cfg.output_tau_att_s, ext_cfg.output_tau_vel_pos_s),
            lane: LaneHealth {
                healthy: true,
                ..LaneHealth::default()
            },
            stats: EskfFusionStats::default(),
            aux_stats: Ekf3AuxStats::default(),
            extended_enabled: true,
            last_airspeed_mps: None,
        };
        core.init_covariance();
        core
    }

    pub fn set_lane_id(&mut self, lane_id: u8) {
        self.lane.lane_id = lane_id;
    }

    /// 启用 / 停用扩展状态。停用时扩展状态冻结，且与核心状态的互协方差清零（退化为 15 态滤波器）。
    pub fn set_extended_enabled(&mut self, enabled: bool) {
        if !enabled && self.extended_enabled {
            covariance::decouple_extended(&mut self.covariance);
        }
        self.extended_enabled = enabled;
    }

    pub const fn extended_enabled(&self) -> bool {
        self.extended_enabled
    }

    /// 复位到初始状态（保留噪声配置、通道号与扩展态开关）
    pub fn reset(&mut self) {
        let lane = self.lane.lane_id;
        let extended_enabled = self.extended_enabled;
        *self = Self::with_ext_config(self.config, self.ext_cfg);
        self.set_lane_id(lane);
        self.set_extended_enabled(extended_enabled);
    }

    fn init_covariance(&mut self) {
        let c = &self.config;
        let e = &self.ext_cfg;
        let sq = |v: f32| v * v;
        let diag: [(usize, usize, f32); 9] = [
            (EKF3_IDX_THETA, 3, sq(c.init_att_std_rad)),
            (EKF3_IDX_VEL, 3, sq(c.init_vel_std_mps)),
            (EKF3_IDX_POS, 3, sq(c.init_pos_std_m)),
            (EKF3_IDX_GYRO_BIAS, 3, sq(c.init_gyro_bias_std)),
            (EKF3_IDX_ACCEL_BIAS, 3, sq(c.init_accel_bias_std)),
            (EKF3_IDX_WIND_NE, 2, sq(e.wind_init_std_mps)),
            (EKF3_IDX_MAG_EARTH, 3, sq(e.mag_earth_init_std_ut)),
            (EKF3_IDX_MAG_BODY, 3, sq(e.mag_body_init_std_ut)),
            (EKF3_IDX_TERRAIN, 1, sq(e.terrain_init_std_m)),
        ];
        self.covariance.fill(0.0);
        for (start, len, var) in diag {
            for i in start..start + len {
                self.covariance[i * EKF3_STATE_DIM + i] = var;
            }
        }
    }
}
