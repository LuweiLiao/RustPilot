//! Slow loop estimator: one delayed-fusion 24 state EKF3 lane per physical IMU.
//!
//! [`EkfLanes`] wraps [`MultiLaneEskf3`] and keeps the accessor surface of the former
//! single `Eskf3Core` field (`vehicle_state`, `baro_initialized`, `gyro_bias`, ...), so board
//! code that reads `slow.eskf` keeps compiling. Every accessor reports the active lane.

use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_estimator::{
    Ekf3ExtendedState, Eskf3Core, EskfConfig, FusionStatus, LaneResetEvent, LaneScore,
    MultiLaneEskf3,
};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, RadPerSec, Vec3, WorldNed};

/// Number of EKF3 lanes, one per IMU slot of the fast loop voter.
pub const EKF_LANES: usize = 3;

#[derive(Clone, Debug)]
pub struct EkfLanes {
    inner: MultiLaneEskf3<EKF_LANES>,
}

impl EkfLanes {
    pub fn new(config: EskfConfig) -> Self {
        Self {
            inner: MultiLaneEskf3::new(config),
        }
    }

    pub fn lanes(&self) -> &MultiLaneEskf3<EKF_LANES> {
        &self.inner
    }

    pub fn lanes_mut(&mut self) -> &mut MultiLaneEskf3<EKF_LANES> {
        &mut self.inner
    }

    /// The lane whose state is published.
    pub fn active(&self) -> &Eskf3Core {
        self.inner
            .lane(self.inner.active_lane() as usize)
            .expect("active EKF3 lane index is always in range")
    }

    pub fn lane(&self, index: usize) -> Option<&Eskf3Core> {
        self.inner.lane(index)
    }

    pub fn active_lane(&self) -> u8 {
        self.inner.active_lane()
    }

    pub fn switch_count(&self) -> u32 {
        self.inner.switch_count()
    }

    pub fn last_reset_event(&self) -> Option<LaneResetEvent> {
        self.inner.last_reset_event()
    }

    /// Returns each lane switch exactly once.
    pub fn take_reset_event(&mut self) -> Option<LaneResetEvent> {
        self.inner.take_reset_event()
    }

    pub fn lane_scores(&self) -> &[LaneScore; EKF_LANES] {
        self.inner.lane_scores()
    }

    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        self.inner.set_initial_euler(rpy);
    }

    pub fn set_initial_pos_vel(&mut self, pos: Vec3<WorldNed, Meters>, vel: Vec3<WorldNed, Mps>) {
        self.inner.set_initial_pos_vel(pos, vel);
    }

    pub fn set_extended_enabled(&mut self, enabled: bool) {
        self.inner.set_extended_enabled(enabled);
    }

    pub fn extended_enabled(&self) -> bool {
        self.active().extended_enabled()
    }

    /// Legacy path: the same (voted) sample drives every lane, so lanes never diverge.
    pub fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        self.inner.update_imu(imu, dt_s)
    }

    /// Lane `k` integrates only `imus[k]`; `None` marks that IMU as missing this tick.
    pub fn update_imu_lanes(
        &mut self,
        imus: &[Option<ImuFiltered>; EKF_LANES],
        dt_s: f32,
    ) -> VehicleState {
        self.inner.update_imu_lanes(imus, dt_s)
    }

    pub fn vehicle_state(&self) -> VehicleState {
        self.inner.vehicle_state()
    }

    pub fn output_vehicle_state(&self) -> VehicleState {
        self.inner.output_vehicle_state()
    }

    pub fn baro_initialized(&self) -> bool {
        self.active().baro_initialized()
    }

    pub fn mag_initialized(&self) -> bool {
        self.active().mag_initialized()
    }

    pub fn gyro_bias(&self) -> Vec3<BodyFrd, RadPerSec> {
        self.active().gyro_bias()
    }

    pub fn altitude_m(&self) -> f32 {
        self.active().altitude_m()
    }

    pub fn ekf_variances(&self) -> [f32; 5] {
        self.active().ekf_variances()
    }

    pub fn extended_state(&self) -> Ekf3ExtendedState {
        self.active().extended_state()
    }

    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        self.inner.fuse_gnss_pos_vel(pos, vel, pos_var, vel_var)
    }

    pub fn fuse_gnss_pos_vel_at(
        &mut self,
        obs_time: TimestampUs,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        self.inner
            .fuse_gnss_pos_vel_at(obs_time, pos, vel, pos_var, vel_var)
    }

    pub fn fuse_baro(&mut self, alt_m: f32, var: f32) -> FusionStatus {
        self.inner.fuse_baro(alt_m, var)
    }

    pub fn fuse_baro_at(&mut self, obs_time: TimestampUs, alt_m: f32, var: f32) -> FusionStatus {
        self.inner.fuse_baro_at(obs_time, alt_m, var)
    }

    pub fn fuse_mag(&mut self, mag_ut: [f32; 3], decl: f32, var: f32) -> FusionStatus {
        self.inner.fuse_mag(mag_ut, decl, var)
    }

    pub fn fuse_mag_at(
        &mut self,
        obs_time: TimestampUs,
        mag_ut: [f32; 3],
        decl: f32,
        var: f32,
    ) -> FusionStatus {
        self.inner.fuse_mag_at(obs_time, mag_ut, decl, var)
    }

    pub fn fuse_airspeed(&mut self, tas: f32, heading_ne: [f32; 2], var: f32) -> FusionStatus {
        self.inner.fuse_airspeed(tas, heading_ne, var)
    }

    pub fn fuse_rangefinder(&mut self, range_m: f32, var: f32) -> FusionStatus {
        self.inner.fuse_rangefinder(range_m, var)
    }

    pub fn fuse_optical_flow(
        &mut self,
        flow_rad_s: [f32; 2],
        gyro_rad_s: [f32; 3],
        height_agl_m: f32,
        var: f32,
    ) -> FusionStatus {
        self.inner
            .fuse_optical_flow(flow_rad_s, gyro_rad_s, height_agl_m, var)
    }
}

impl Default for EkfLanes {
    fn default() -> Self {
        Self::new(EskfConfig::default())
    }
}
