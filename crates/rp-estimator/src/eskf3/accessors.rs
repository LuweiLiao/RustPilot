//! 24 态 EKF3 只读访问器、时间对齐查询、输出预测器与 `VehicleState` 导出。

use rp_bus::{TimestampUs, VehicleState};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

use super::{
    Ekf3AuxStats, Ekf3ExtendedState, Eskf3Core, EKF3_COV_LEN, EKF3_IDX_MAG_EARTH, EKF3_IDX_TERRAIN,
    EKF3_IDX_THETA, EKF3_STATE_DIM as N,
};
use crate::eskf::{DelayedStateSnapshot, OutputPredictor};
use crate::{EskfFusionStats, LaneHealth};

impl Eskf3Core {
    /// 设置开机姿态和局部位置初值。P2 在获得 GNSS 原点前仍使用这个局部坐标系。
    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        self.att_b2n = Quat::from_euler(rpy);
        self.delay_buf.clear();
        self.output.reset_to(&self.current_snapshot());
    }

    pub fn set_initial_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
    ) {
        self.pos_ned = pos_ned;
        self.vel_ned = vel_ned;
        self.delay_buf.clear();
        self.output.reset_to(&self.current_snapshot());
    }

    /// 设置初始风速（例如由地面站或上次飞行记录）
    pub fn set_initial_wind(&mut self, wind_ne_mps: [f32; 2]) {
        if wind_ne_mps.iter().all(|v| v.is_finite()) {
            self.extended.wind_ne_mps = wind_ne_mps;
            self.wind_initialized = true;
        }
    }

    /// 当前名义状态快照
    pub fn current_snapshot(&self) -> DelayedStateSnapshot {
        DelayedStateSnapshot {
            timestamp: self.timestamp,
            att_b2n: self.att_b2n,
            vel_ned: self.vel_ned,
            pos_ned: self.pos_ned,
            gyro_bias: self.gyro_bias,
            accel_bias: self.accel_bias,
        }
    }

    /// 观测时刻插值历史名义状态（环为空或观测不早于当前时刻时回退到当前状态）
    pub fn state_at(&self, obs_time: TimestampUs) -> DelayedStateSnapshot {
        self.delay_buf
            .interpolate_to(obs_time, self.current_snapshot())
    }

    pub const fn timestamp(&self) -> TimestampUs {
        self.timestamp
    }

    pub fn extended_state(&self) -> Ekf3ExtendedState {
        self.extended
    }

    pub const fn baro_initialized(&self) -> bool {
        self.baro.initialized
    }

    pub const fn gnss_active(&self) -> bool {
        self.gnss.active
    }

    pub const fn mag_initialized(&self) -> bool {
        self.mag.initialized
    }

    /// 三轴矢量磁场融合是否已启用（地磁地球场已初始化）
    pub const fn mag_field_initialized(&self) -> bool {
        self.mag.field_initialized
    }

    pub const fn terrain_initialized(&self) -> bool {
        self.terrain_initialized
    }

    pub const fn baro_alt_offset_m(&self) -> f32 {
        self.baro.offset_m
    }

    pub fn set_baro_alt_offset(&mut self, offset_m: f32) {
        if offset_m.is_finite() {
            self.baro.offset_m = offset_m;
        }
    }

    pub const fn mag_declination_rad(&self) -> f32 {
        self.mag.declination_rad
    }

    /// 返回速度、水平位置、垂直位置、航向和地形的归一化方差比（MAVLink `EKF_STATUS_REPORT`）
    pub fn ekf_variances(&self) -> [f32; 5] {
        let d = self.covariance_diag();
        let c = &self.config;
        let pos_norm = c.init_pos_std_m * c.init_pos_std_m;
        let terrain_norm = self.ext_cfg.terrain_init_std_m * self.ext_cfg.terrain_init_std_m;
        [
            (d[3] + d[4] + d[5]) / 3.0 / (c.init_vel_std_mps * c.init_vel_std_mps),
            (d[6] + d[7]) / 2.0 / pos_norm,
            d[8] / pos_norm,
            self.yaw_variance() / (c.init_att_std_rad * c.init_att_std_rad),
            d[EKF3_IDX_TERRAIN] / terrain_norm,
        ]
    }

    pub fn attitude(&self) -> Quat<BodyFrd, WorldNed> {
        self.att_b2n
    }

    pub fn euler(&self) -> EulerRpy {
        self.att_b2n.to_euler()
    }

    pub fn gyro_bias(&self) -> Vec3<BodyFrd, RadPerSec> {
        self.gyro_bias
    }

    pub fn accel_bias(&self) -> Vec3<BodyFrd, Mps2> {
        self.accel_bias
    }

    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned.z()
    }

    pub fn position_ned(&self) -> Vec3<WorldNed, Meters> {
        self.pos_ned
    }

    pub fn velocity_ned(&self) -> Vec3<WorldNed, Mps> {
        self.vel_ned
    }

    /// 24 维名义状态向量（姿态误差分量恒为 0，姿态本体见 [`Self::attitude`]）
    pub fn state_vector(&self) -> [f32; N] {
        let mut s = [0.0; N];
        s[3..6].copy_from_slice(&self.vel_ned.raw);
        s[6..9].copy_from_slice(&self.pos_ned.raw);
        s[9..12].copy_from_slice(&self.gyro_bias.raw);
        s[12..15].copy_from_slice(&self.accel_bias.raw);
        s[15..17].copy_from_slice(&self.extended.wind_ne_mps);
        s[EKF3_IDX_MAG_EARTH..20].copy_from_slice(&self.extended.mag_earth_ut);
        s[20..23].copy_from_slice(&self.extended.mag_body_ut);
        s[EKF3_IDX_TERRAIN] = self.extended.terrain_height_m;
        s
    }

    pub fn covariance(&self) -> &[f32; EKF3_COV_LEN] {
        &self.covariance
    }

    pub fn covariance_diag(&self) -> [f32; N] {
        let mut d = [0.0; N];
        for (i, slot) in d.iter_mut().enumerate() {
            *slot = self.covariance[i * N + i];
        }
        d
    }

    /// 两状态间相关系数 $\rho_{ij} = P_{ij}/\sqrt{P_{ii}P_{jj}}$
    pub fn correlation(&self, i: usize, j: usize) -> f32 {
        if i >= N || j >= N {
            return 0.0;
        }
        let den = libm::sqrtf(self.covariance[i * N + i] * self.covariance[j * N + j]);
        if den > 0.0 {
            self.covariance[i * N + j] / den
        } else {
            0.0
        }
    }

    /// 姿态误差三轴标准差范数（rad）
    pub fn attitude_std_rad(&self) -> f32 {
        let d = self.covariance_diag();
        libm::sqrtf(d[EKF3_IDX_THETA] + d[EKF3_IDX_THETA + 1] + d[EKF3_IDX_THETA + 2])
    }

    pub fn stats(&self) -> EskfFusionStats {
        self.stats
    }

    pub fn aux_stats(&self) -> Ekf3AuxStats {
        self.aux_stats
    }

    pub fn lane_health_snapshot(&self) -> LaneHealth {
        self.lane
    }

    /// 最近一帧扣零偏后的机体比力（m/s²）
    pub fn last_specific_force(&self) -> Vec3<BodyFrd, Mps2> {
        self.last_accel_corr
    }

    pub fn output_predictor(&self) -> &OutputPredictor {
        &self.output
    }

    pub fn vehicle_state(&self) -> VehicleState {
        VehicleState {
            timestamp: self.timestamp,
            att_b2n: self.att_b2n,
            gyro_body: self.last_gyro_corr,
            pos_ned: self.pos_ned,
            vel_ned: self.vel_ned,
            airspeed_mps: if self.extended_enabled {
                self.last_airspeed_mps
            } else {
                None
            },
            active_ekf_lane: self.lane.lane_id,
            attitude_healthy: self.lane.healthy,
            position_healthy: self.gnss.active && self.lane.healthy,
        }
    }

    /// 由输出预测器提供平滑零滞后姿态/速度/位置的 `VehicleState`
    pub fn output_vehicle_state(&self) -> VehicleState {
        let mut s = self.vehicle_state();
        if self.output.is_initialized() {
            s.att_b2n = self.output.attitude();
            s.vel_ned = self.output.velocity_ned();
            s.pos_ned = self.output.position_ned();
        }
        s
    }
}
