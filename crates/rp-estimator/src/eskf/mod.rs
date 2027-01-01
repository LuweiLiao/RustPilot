//! 纯 `no_std` 零堆分配 15 态误差状态卡尔曼滤波器（ESKF）与延迟观测环。
//!
//! 状态向量定义（核心 15 态误差状态 $\delta\mathbf{x} \in \mathbb{R}^{15}$）：
//! - `0..3`：$\delta\boldsymbol{\theta}$ — 机体 FRD 局部右扰动姿态误差（$R_{\text{true}} = R \exp([\delta\boldsymbol{\theta}]_\times)$）
//! - `3..6`：$\delta\mathbf{v}$ — 导航 NED 速度误差（m/s）
//! - `6..9`：$\delta\mathbf{p}$ — 导航 NED 位置误差（m，`alt_m = -p_z`）
//! - `9..12`：$\delta\mathbf{b}_g$ — 机体陀螺仪零偏误差（rad/s）
//! - `12..15`：$\delta\mathbf{b}_a$ — 机体加速度计零偏误差（m/s²）
//!
//! 附加辅助状态：
//! - 独立磁偏角 `mag_declination_rad`、地磁水平参考场 `mag_earth_ned_ut` 与磁场模长 EMA（磁干扰检测）
//! - 独立气压高度偏置 `baro_alt_offset_m`（GNSS 在线时慢速跟踪气压零点漂移）
//! - 固定容量延迟观测环 `DelayBuffer<N>`（零堆分配，`fuse_*_at` 以观测时刻插值历史状态计算新息）
//! - 互补输出预测器 [`OutputPredictor`]（从融合时间域高频外推到当前时刻的平滑输出）
//!
//! 数值稳定性保障：
//! - 协方差矩阵 `P` 采用定长数组 `[f32; 225]`，所有观测更新均采用 $O(N^2)$ **Joseph 稳定型更新**
//! - 每步显式强制对称化、对角线上下界保护与 Cauchy-Schwarz 非对角线限幅
//! - 全传感器通道均配备马氏距离新息门限（Innovation Gate）与连续拒收恢复策略

mod config;
mod delay_buffer;
mod delayed;
mod fuse_aux;
mod fuse_baro;
mod fuse_gnss;
mod fuse_mag;
mod joseph;
pub(crate) mod math;
mod output_predictor;
mod predict;
mod types;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_delayed;

pub use config::EskfConfig;
pub use delay_buffer::{DelayBuffer, DelayedStateSnapshot, StateCorrection};
pub use output_predictor::{OutputPredictor, OUTPUT_HISTORY_SLOTS};
pub use types::{EskfFusionStats, FusionStatus};

use rp_bus::{TimestampUs, VehicleState};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

use crate::LaneHealth;

/// 核心误差状态维度：δθ(3) + δv(3) + δp(3) + δbg(3) + δba(3) = 15
pub const STATE_DIM: usize = 15;
pub const COV_LEN: usize = STATE_DIM * STATE_DIM;

pub const IDX_THETA: usize = 0;
pub const IDX_VEL: usize = 3;
pub const IDX_POS: usize = 6;
pub const IDX_BG: usize = 9;
pub const IDX_BA: usize = 12;

/// 标准重力加速度（m/s²）
pub const GRAVITY_MSS: f32 = 9.80665;

/// 默认延迟观测环深度（50 Hz 存盘时覆盖 640 ms 历史状态）
pub const DEFAULT_DELAY_SLOTS: usize = 32;

/// 纯 `no_std` 零堆分配 15 态误差状态卡尔曼滤波器核心
#[derive(Clone, Debug)]
pub struct EskfCore {
    config: EskfConfig,

    // 名义状态
    timestamp: TimestampUs,
    att_b2n: Quat<BodyFrd, WorldNed>,
    vel_ned: Vec3<WorldNed, Mps>,
    pos_ned: Vec3<WorldNed, Meters>,
    gyro_bias: Vec3<BodyFrd, RadPerSec>,
    accel_bias: Vec3<BodyFrd, Mps2>,
    last_gyro_corr: Vec3<BodyFrd, RadPerSec>,

    // 15×15 对称协方差矩阵（行主序）
    p: [f32; COV_LEN],

    // 独立气压偏置状态
    baro_alt_offset_m: f32,
    baro_initialized: bool,
    last_baro_alt_m: f32,
    baro_reject_streak: u8,
    baro_pending_alt_m: f32,

    // 独立地磁偏角与水平磁场状态
    mag_declination_rad: f32,
    mag_earth_ned_ut: [f32; 3],
    mag_norm_ema_ut: f32,
    mag_initialized: bool,

    // GNSS 辅助活跃状态
    gnss_active: bool,
    gnss_last_fuse_us: TimestampUs,
    gnss_reject_streak: u8,

    // 延迟状态回溯环
    delay_buf: DelayBuffer<DEFAULT_DELAY_SLOTS>,
    last_snapshot_us: TimestampUs,

    // 高频互补输出预测器
    output: OutputPredictor,

    // 通道健康度与统计
    lane: LaneHealth,
    stats: EskfFusionStats,
}

impl EskfCore {
    pub fn new(config: EskfConfig) -> Self {
        let mut core = Self {
            config,
            timestamp: TimestampUs(0),
            att_b2n: Quat::identity(),
            vel_ned: Vec3::zero(),
            pos_ned: Vec3::zero(),
            gyro_bias: Vec3::zero(),
            accel_bias: Vec3::zero(),
            last_gyro_corr: Vec3::zero(),
            p: [0.0; COV_LEN],
            baro_alt_offset_m: 0.0,
            baro_initialized: false,
            last_baro_alt_m: 0.0,
            baro_reject_streak: 0,
            baro_pending_alt_m: 0.0,
            mag_declination_rad: 0.0,
            mag_earth_ned_ut: [25.0, 0.0, 40.0],
            mag_norm_ema_ut: 0.0,
            mag_initialized: false,
            gnss_active: false,
            gnss_last_fuse_us: TimestampUs(0),
            gnss_reject_streak: 0,
            delay_buf: DelayBuffer::new(),
            last_snapshot_us: TimestampUs(0),
            output: OutputPredictor::default(),
            lane: LaneHealth {
                lane_id: 0,
                innovation_ratio: 0.0,
                accel_clipped_count: 0,
                healthy: true,
            },
            stats: EskfFusionStats::default(),
        };
        core.init_covariance();
        core
    }

    pub fn reset(&mut self) {
        let cfg = self.config;
        let lane_id = self.lane.lane_id;
        *self = Self::new(cfg);
        self.lane.lane_id = lane_id;
    }

    pub fn set_lane_id(&mut self, lane_id: u8) {
        self.lane.lane_id = lane_id;
    }

    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        self.att_b2n = Quat::from_euler(rpy);
    }

    pub fn set_initial_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
    ) {
        self.pos_ned = pos_ned;
        self.vel_ned = vel_ned;
    }

    /// 设定地面气压基准偏置（例如起飞前将地面气压高度标定为 0 m）
    pub fn set_baro_alt_offset(&mut self, offset_m: f32) {
        if offset_m.is_finite() {
            self.baro_alt_offset_m = offset_m;
        }
    }

    pub fn baro_alt_offset_m(&self) -> f32 {
        self.baro_alt_offset_m
    }

    pub fn mag_declination_rad(&self) -> f32 {
        self.mag_declination_rad
    }

    pub fn mag_earth_ned_ut(&self) -> [f32; 3] {
        self.mag_earth_ned_ut
    }

    pub fn attitude(&self) -> Quat<BodyFrd, WorldNed> {
        self.att_b2n
    }

    pub fn euler(&self) -> EulerRpy {
        self.att_b2n.to_euler()
    }

    pub fn velocity_ned(&self) -> Vec3<WorldNed, Mps> {
        self.vel_ned
    }

    pub fn position_ned(&self) -> Vec3<WorldNed, Meters> {
        self.pos_ned
    }

    /// 导航高度（向上为正，等于 `-pos_ned.z()`）
    #[inline]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned.z()
    }

    pub fn gyro_bias(&self) -> Vec3<BodyFrd, RadPerSec> {
        self.gyro_bias
    }

    pub fn accel_bias(&self) -> Vec3<BodyFrd, Mps2> {
        self.accel_bias
    }

    pub fn covariance(&self) -> &[f32; COV_LEN] {
        &self.p
    }

    /// 返回真实的气压、GNSS、磁力计状态，供飞行状态报告使用。
    pub const fn baro_initialized(&self) -> bool {
        self.baro_initialized
    }

    pub const fn gnss_active(&self) -> bool {
        self.gnss_active
    }

    pub const fn mag_initialized(&self) -> bool {
        self.mag_initialized
    }

    /// 返回由协方差对角线归一化得到的速度、水平位置、垂直位置、航向和地形比值。
    pub fn ekf_variances(&self) -> [f32; 5] {
        let d = self.covariance_diag();
        let vel = (d[IDX_VEL] + d[IDX_VEL + 1] + d[IDX_VEL + 2]) / 3.0;
        let pos_h = (d[IDX_POS] + d[IDX_POS + 1]) / 2.0;
        let pos_v = d[IDX_POS + 2];
        let compass = d[IDX_THETA + 2];
        let pos_norm = self.config.init_pos_std_m * self.config.init_pos_std_m;
        [
            vel / (self.config.init_vel_std_mps * self.config.init_vel_std_mps),
            pos_h / pos_norm,
            pos_v / pos_norm,
            compass / (self.config.init_att_std_rad * self.config.init_att_std_rad),
            pos_v / pos_norm,
        ]
    }

    pub fn covariance_diag(&self) -> [f32; STATE_DIM] {
        let mut d = [0.0f32; STATE_DIM];
        for (i, slot) in d.iter_mut().enumerate() {
            *slot = self.p[i * STATE_DIM + i];
        }
        d
    }

    pub fn stats(&self) -> EskfFusionStats {
        self.stats
    }

    pub fn delay_buffer(&self) -> &DelayBuffer<DEFAULT_DELAY_SLOTS> {
        &self.delay_buf
    }

    /// 按观测时间戳查询延迟环中最接近的历史名义状态
    pub fn lookup_delayed_state(&self, sample_time: TimestampUs) -> Option<DelayedStateSnapshot> {
        self.delay_buf.find_closest(sample_time)
    }

    /// 导出统一 `VehicleState` 快照
    pub fn vehicle_state(&self) -> VehicleState {
        VehicleState {
            timestamp: self.timestamp,
            att_b2n: self.att_b2n,
            gyro_body: self.last_gyro_corr,
            pos_ned: self.pos_ned,
            vel_ned: self.vel_ned,
            airspeed_mps: None,
            active_ekf_lane: self.lane.lane_id,
            attitude_healthy: self.lane.healthy,
            position_healthy: self.gnss_active && self.lane.healthy,
        }
    }

    fn init_covariance(&mut self) {
        self.p.fill(0.0);
        let s_th = self.config.init_att_std_rad * self.config.init_att_std_rad;
        let s_v = self.config.init_vel_std_mps * self.config.init_vel_std_mps;
        let s_p = self.config.init_pos_std_m * self.config.init_pos_std_m;
        let s_bg = self.config.init_gyro_bias_std * self.config.init_gyro_bias_std;
        let s_ba = self.config.init_accel_bias_std * self.config.init_accel_bias_std;

        for i in 0..3 {
            self.p[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + i)] = s_th;
            self.p[(IDX_VEL + i) * STATE_DIM + (IDX_VEL + i)] = s_v;
            self.p[(IDX_POS + i) * STATE_DIM + (IDX_POS + i)] = s_p;
            self.p[(IDX_BG + i) * STATE_DIM + (IDX_BG + i)] = s_bg;
            self.p[(IDX_BA + i) * STATE_DIM + (IDX_BA + i)] = s_ba;
        }
    }
}

impl Default for EskfCore {
    fn default() -> Self {
        Self::new(EskfConfig::default())
    }
}
