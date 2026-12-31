//! EKF3 风格 24 状态扩展。
//!
//! 前 15 个状态沿用已经验证的姿态、速度、位置、陀螺零偏和加计零偏。
//! 扩展状态为风速 N/E、地磁地球场 3 轴、机体磁场 3 轴和地形高度偏置。
//! `EskfCore` 继续负责数值稳定的名义状态和观测门限，扩展状态拥有独立的
//! 固定大小协方差，便于逐步接入真实的空速、光流、地形和磁场观测。

use libm::sqrtf;
use rp_bus::{ImuFiltered, VehicleState};
use rp_math::{clamp_f32, BodyFrd, EulerRpy, Meters, Mps, Mps2, RadPerSec, Vec3, WorldNed};

use crate::{EskfConfig, EskfCore, FusionStatus, LaneHealth, StateEstimator};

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

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Ekf3ExtendedState {
    pub wind_ne_mps: [f32; 2],
    pub mag_earth_ut: [f32; 3],
    pub mag_body_ut: [f32; 3],
    pub terrain_height_m: f32,
}

#[derive(Clone, Debug)]
pub struct Eskf3Core {
    base: EskfCore,
    extended: Ekf3ExtendedState,
    covariance: [f32; EKF3_COV_LEN],
    lane: LaneHealth,
    extended_enabled: bool,
    last_airspeed_mps: Option<f32>,
}

impl Eskf3Core {
    pub fn new(config: EskfConfig) -> Self {
        let base = EskfCore::new(config);
        let mut covariance = [0.0; EKF3_COV_LEN];
        for i in 0..EKF3_STATE_DIM {
            covariance[i * EKF3_STATE_DIM + i] = if i < 15 { 1.0 } else { 4.0 };
        }
        Self {
            base,
            extended: Ekf3ExtendedState {
                mag_earth_ut: [25.0, 0.0, 40.0],
                ..Ekf3ExtendedState::default()
            },
            covariance,
            lane: LaneHealth {
                healthy: true,
                ..LaneHealth::default()
            },
            extended_enabled: true,
            last_airspeed_mps: None,
        }
    }

    pub fn set_lane_id(&mut self, lane_id: u8) {
        self.lane.lane_id = lane_id;
        self.base.set_lane_id(lane_id);
    }

    pub fn set_extended_enabled(&mut self, enabled: bool) {
        self.extended_enabled = enabled;
    }

    pub const fn extended_enabled(&self) -> bool {
        self.extended_enabled
    }

    pub fn reset(&mut self) {
        let cfg = EskfConfig::default();
        let lane = self.lane.lane_id;
        let extended_enabled = self.extended_enabled;
        *self = Self::new(cfg);
        self.set_lane_id(lane);
        self.set_extended_enabled(extended_enabled);
    }

    /// 设置开机姿态和局部位置初值。P2 在获得 GNSS 原点前仍使用这个局部坐标系。
    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        self.base.set_initial_euler(rpy);
    }

    pub fn set_initial_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
    ) {
        self.base.set_initial_pos_vel(pos_ned, vel_ned);
    }

    pub fn predict_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        self.base.update_imu(imu, dt_s);
        if !self.extended_enabled {
            let mut state = self.base.vehicle_state();
            state.active_ekf_lane = self.lane.lane_id;
            return state;
        }
        let dt = clamp_f32(dt_s, 0.0, 0.2);
        let decay = (1.0 - 0.02 * dt).max(0.0);
        self.extended.wind_ne_mps[0] *= decay;
        self.extended.wind_ne_mps[1] *= decay;
        for i in EKF3_IDX_WIND_NE..EKF3_STATE_DIM {
            self.covariance[i * EKF3_STATE_DIM + i] += dt * 0.01;
        }
        let mut state = self.base.vehicle_state();
        state.active_ekf_lane = self.lane.lane_id;
        state
    }

    pub fn fuse_baro(&mut self, altitude_m: f32, variance: f32) -> FusionStatus {
        self.base.fuse_baro(altitude_m, variance)
    }

    pub fn fuse_mag(
        &mut self,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        variance: f32,
    ) -> FusionStatus {
        let status = self.base.fuse_mag(mag_body_ut, declination_rad, variance);
        if status.is_accepted() && self.extended_enabled {
            self.extended.mag_body_ut = mag_body_ut;
            let earth = self.base.mag_earth_ned_ut();
            self.extended.mag_earth_ut = earth;
            for i in 0..3 {
                self.covariance
                    [(EKF3_IDX_MAG_BODY + i) * EKF3_STATE_DIM + (EKF3_IDX_MAG_BODY + i)] *= 0.98;
                self.covariance
                    [(EKF3_IDX_MAG_EARTH + i) * EKF3_STATE_DIM + (EKF3_IDX_MAG_EARTH + i)] *= 0.98;
            }
        }
        status
    }

    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        self.base
            .fuse_gnss_pos_vel(pos_ned, vel_ned, pos_var, vel_var)
    }

    /// 用空速和机体航向的水平投影估计风速 N/E。
    pub fn fuse_airspeed(
        &mut self,
        airspeed_mps: f32,
        heading_ne: [f32; 2],
        variance: f32,
    ) -> FusionStatus {
        if !self.extended_enabled {
            return FusionStatus::RejectedInvalid;
        }
        if !airspeed_mps.is_finite() || airspeed_mps <= 0.0 || !heading_ne[0].is_finite() {
            return FusionStatus::RejectedInvalid;
        }
        let measured_air_n = heading_ne[0] * airspeed_mps;
        let measured_air_e = heading_ne[1] * airspeed_mps;
        let ground = self.base.velocity_ned();
        let innov_n = ground.x() - self.extended.wind_ne_mps[0] - measured_air_n;
        let innov_e = ground.y() - self.extended.wind_ne_mps[1] - measured_air_e;
        let gain = 1.0 / (1.0 + variance.max(0.01));
        self.extended.wind_ne_mps[0] += gain * innov_n;
        self.extended.wind_ne_mps[1] += gain * innov_e;
        self.covariance[EKF3_IDX_WIND_NE * EKF3_STATE_DIM + EKF3_IDX_WIND_NE] *= 0.98;
        self.covariance[(EKF3_IDX_WIND_NE + 1) * EKF3_STATE_DIM + EKF3_IDX_WIND_NE + 1] *= 0.98;
        self.lane.innovation_ratio = sqrtf(innov_n * innov_n + innov_e * innov_e);
        if self.lane.innovation_ratio > 10.0 {
            FusionStatus::RejectedInnovation {
                nis: self.lane.innovation_ratio,
            }
        } else {
            self.last_airspeed_mps = Some(airspeed_mps);
            FusionStatus::Accepted {
                nis: self.lane.innovation_ratio,
            }
        }
    }

    pub fn fuse_terrain(&mut self, terrain_height_m: f32, variance: f32) -> FusionStatus {
        if !self.extended_enabled {
            return FusionStatus::RejectedInvalid;
        }
        if !terrain_height_m.is_finite() || !variance.is_finite() || variance <= 0.0 {
            return FusionStatus::RejectedInvalid;
        }
        let innovation = terrain_height_m - self.extended.terrain_height_m;
        if innovation.abs() > 100.0 {
            return FusionStatus::RejectedInnovation {
                nis: innovation.abs(),
            };
        }
        let gain = 1.0 / (1.0 + variance);
        self.extended.terrain_height_m += gain * innovation;
        self.covariance[EKF3_IDX_TERRAIN * EKF3_STATE_DIM + EKF3_IDX_TERRAIN] *= 0.98;
        FusionStatus::Accepted {
            nis: innovation.abs(),
        }
    }

    pub fn extended_state(&self) -> Ekf3ExtendedState {
        self.extended
    }

    pub fn baro_initialized(&self) -> bool {
        self.base.baro_initialized()
    }
    pub fn gnss_active(&self) -> bool {
        self.base.gnss_active()
    }
    pub fn mag_initialized(&self) -> bool {
        self.base.mag_initialized()
    }
    pub fn ekf_variances(&self) -> [f32; 5] {
        let mut v = self.base.ekf_variances();
        let terrain = self.covariance[EKF3_IDX_TERRAIN * EKF3_STATE_DIM + EKF3_IDX_TERRAIN];
        v[4] = terrain / 4.0;
        v
    }

    pub fn gyro_bias(&self) -> Vec3<BodyFrd, RadPerSec> {
        self.base.gyro_bias()
    }

    pub fn accel_bias(&self) -> Vec3<BodyFrd, Mps2> {
        self.base.accel_bias()
    }

    pub fn altitude_m(&self) -> f32 {
        self.base.altitude_m()
    }

    pub fn position_ned(&self) -> Vec3<WorldNed, Meters> {
        self.base.position_ned()
    }

    pub fn velocity_ned(&self) -> Vec3<WorldNed, Mps> {
        self.base.velocity_ned()
    }

    pub fn state_vector(&self) -> [f32; EKF3_STATE_DIM] {
        let mut state = [0.0; EKF3_STATE_DIM];
        let vel = self.base.velocity_ned();
        let pos = self.base.position_ned();
        let gyro = self.base.gyro_bias();
        let accel = self.base.accel_bias();
        state[3..6].copy_from_slice(&vel.raw);
        state[6..9].copy_from_slice(&pos.raw);
        state[9..12].copy_from_slice(&gyro.raw);
        state[12..15].copy_from_slice(&accel.raw);
        state[15..17].copy_from_slice(&self.extended.wind_ne_mps);
        state[17..20].copy_from_slice(&self.extended.mag_earth_ut);
        state[20..23].copy_from_slice(&self.extended.mag_body_ut);
        state[23] = self.extended.terrain_height_m;
        state
    }

    pub fn covariance_diag(&self) -> [f32; EKF3_STATE_DIM] {
        let mut diag = [0.0; EKF3_STATE_DIM];
        for (i, slot) in diag.iter_mut().enumerate() {
            *slot = self.covariance[i * EKF3_STATE_DIM + i];
        }
        diag
    }

    pub fn vehicle_state(&self) -> VehicleState {
        let mut state = self.base.vehicle_state();
        state.active_ekf_lane = self.lane.lane_id;
        state.airspeed_mps = if self.extended_enabled {
            self.last_airspeed_mps
        } else {
            None
        };
        state
    }
}

impl StateEstimator for Eskf3Core {
    fn reset(&mut self) {
        Eskf3Core::reset(self);
    }

    fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        self.predict_imu(imu, dt_s)
    }

    fn lane_health(&self) -> LaneHealth {
        self.lane
    }
}

#[derive(Clone, Debug)]
pub struct MultiLaneEskf3<const N: usize = 3> {
    lanes: [Eskf3Core; N],
    active_lane: usize,
    switch_count: u32,
}

impl<const N: usize> MultiLaneEskf3<N> {
    pub fn new(config: EskfConfig) -> Self {
        let lanes = core::array::from_fn(|i| {
            let mut lane = Eskf3Core::new(config);
            lane.set_lane_id(i as u8);
            lane
        });
        Self {
            lanes,
            active_lane: 0,
            switch_count: 0,
        }
    }

    pub fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        for lane in &mut self.lanes {
            let _ = lane.predict_imu(imu, dt_s);
        }
        let mut best = self.active_lane;
        let mut best_score = self.lanes[self.active_lane].lane_health().innovation_ratio;
        for (index, lane) in self.lanes.iter().enumerate() {
            let score = lane.lane_health().innovation_ratio;
            if lane.lane_health().healthy && score < best_score {
                best = index;
                best_score = score;
            }
        }
        if best != self.active_lane {
            self.active_lane = best;
            self.switch_count = self.switch_count.saturating_add(1);
        }
        self.lanes[self.active_lane].vehicle_state()
    }

    pub const fn active_lane(&self) -> u8 {
        self.active_lane as u8
    }

    pub const fn switch_count(&self) -> u32 {
        self.switch_count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_bus::TimestampUs;

    #[test]
    fn ekf3_exposes_24_states_and_updates_wind_terrain() {
        let mut ekf = Eskf3Core::new(EskfConfig::default());
        let imu = ImuFiltered {
            sample_time: TimestampUs(2_000),
            accel: Vec3::new(0.0, 0.0, -9.80665),
            delta_dt_s: 0.002,
            healthy: true,
            ..ImuFiltered::default()
        };
        let _ = ekf.predict_imu(&imu, 0.002);
        assert_eq!(ekf.state_vector().len(), EKF3_STATE_DIM);
        assert!(ekf.fuse_terrain(12.0, 1.0).is_accepted());
        assert!(ekf.fuse_airspeed(5.0, [1.0, 0.0], 1.0).is_accepted());
        assert!(ekf.extended_state().terrain_height_m > 0.0);
        assert!(ekf.covariance_diag()[EKF3_IDX_TERRAIN] > 0.0);
    }

    #[test]
    fn vehicle_state_keeps_airspeed_unknown_until_fused() {
        let mut ekf = Eskf3Core::new(EskfConfig::default());
        assert_eq!(ekf.vehicle_state().airspeed_mps, None);
        assert!(ekf.fuse_airspeed(8.0, [1.0, 0.0], 1.0).is_accepted());
        assert_eq!(ekf.vehicle_state().airspeed_mps, Some(8.0));
        ekf.reset();
        assert_eq!(ekf.vehicle_state().airspeed_mps, None);
    }

    #[test]
    fn multi_lane_ekf3_keeps_an_active_lane() {
        let mut lanes = MultiLaneEskf3::<3>::new(EskfConfig::default());
        let imu = ImuFiltered {
            sample_time: TimestampUs(2_000),
            accel: Vec3::new(0.0, 0.0, -9.80665),
            delta_dt_s: 0.002,
            healthy: true,
            ..ImuFiltered::default()
        };
        let state = lanes.update_imu(&imu, 0.002);
        assert!(state.attitude_healthy);
        assert!(lanes.active_lane() < 3);
    }
}
