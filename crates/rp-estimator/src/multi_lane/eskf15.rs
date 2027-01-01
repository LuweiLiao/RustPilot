//! 每 IMU 一条 15 态 ESKF 通道的多通道估计器（[`MultiLaneEskf`]）。
//!
//! `update_imu` 保持旧语义（同一 IMU 广播到全部通道）；`update_imu_lanes` 让通道 `k` 只积分 IMU `k`。
//! 主通道由 [`LaneSelector`] 按新息、削波与 IMU 间分歧评分，带滞回与驻留时间切换。

use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_math::{Meters, Mps, Vec3, WorldNed};

use super::eskf3::reset_event;
use super::selector::{LaneResetEvent, LaneSample, LaneScore, LaneSelector, LaneSwitchConfig};
use crate::{EskfConfig, EskfCore, EskfFusionStats, FusionStatus, LaneHealth, StateEstimator};

#[derive(Clone, Debug)]
pub struct MultiLaneEskf<const N: usize = 3> {
    lanes: [EskfCore; N],
    health: [LaneHealth; N],
    selector: LaneSelector<N>,
    active_lane: usize,
    switch_count: u32,
    last_reset: Option<LaneResetEvent>,
}

impl<const N: usize> MultiLaneEskf<N> {
    pub fn new(config: EskfConfig) -> Self {
        Self::with_switch_config(config, LaneSwitchConfig::default())
    }

    pub fn with_switch_config(config: EskfConfig, switch: LaneSwitchConfig) -> Self {
        let lanes = core::array::from_fn(|i| {
            let mut lane = EskfCore::new(config);
            lane.set_lane_id(i as u8);
            lane
        });
        let health = core::array::from_fn(|i| LaneHealth {
            lane_id: i as u8,
            healthy: true,
            ..LaneHealth::default()
        });
        Self {
            lanes,
            health,
            selector: LaneSelector::new(switch),
            active_lane: 0,
            switch_count: 0,
            last_reset: None,
        }
    }

    pub const fn active_lane(&self) -> u8 {
        self.active_lane as u8
    }

    pub const fn switch_count(&self) -> u32 {
        self.switch_count
    }

    pub fn lane_health(&self) -> &[LaneHealth; N] {
        &self.health
    }

    pub fn lane_scores(&self) -> &[LaneScore; N] {
        self.selector.scores()
    }

    pub fn lane_stats(&self, index: usize) -> Option<EskfFusionStats> {
        self.lanes.get(index).map(EskfCore::stats)
    }

    pub fn lane(&self, index: usize) -> Option<&EskfCore> {
        self.lanes.get(index)
    }

    pub const fn last_reset_event(&self) -> Option<LaneResetEvent> {
        self.last_reset
    }

    pub fn set_initial_pos_vel(&mut self, pos: Vec3<WorldNed, Meters>, vel: Vec3<WorldNed, Mps>) {
        for lane in &mut self.lanes {
            lane.set_initial_pos_vel(pos, vel);
        }
    }

    /// 向后兼容：同一个 IMU 广播给全部通道
    pub fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        let imus = [Some(*imu); N];
        self.update_imu_lanes(&imus, dt_s)
    }

    /// 真多 IMU：通道 `k` 只积分 `imus[k]`
    pub fn update_imu_lanes(&mut self, imus: &[Option<ImuFiltered>; N], dt_s: f32) -> VehicleState {
        let mut samples = [LaneSample::default(); N];
        let mut ts = TimestampUs(0);
        for (k, lane) in self.lanes.iter_mut().enumerate() {
            let Some(imu) = imus[k] else { continue };
            let _ = lane.update_imu(&imu, dt_s);
            ts = ts.max(imu.sample_time);
            let lh = lane.lane_health();
            samples[k] = LaneSample {
                present: true,
                gyro_rad_s: imu.gyro.raw,
                accel_mps2: imu.accel.raw,
                imu_healthy: imu.healthy,
                innovation_ratio: lh.innovation_ratio,
                state_finite: lh.healthy,
            };
        }
        if let Some((from, to)) = self.selector.step(&samples, dt_s) {
            let a = self.lanes[from].vehicle_state();
            let b = self.lanes[to].vehicle_state();
            self.last_reset = Some(reset_event(ts, (from, &a), (to, &b)));
            self.active_lane = to;
            self.switch_count = self.selector.switch_count();
        }
        for (k, lane) in self.lanes.iter().enumerate() {
            let lh = lane.lane_health();
            self.health[k] = LaneHealth {
                lane_id: k as u8,
                innovation_ratio: lh.innovation_ratio,
                accel_clipped_count: lh.accel_clipped_count,
                healthy: lh.healthy && self.selector.scores()[k].healthy,
            };
        }
        let mut state = self.lanes[self.active_lane].vehicle_state();
        state.active_ekf_lane = self.active_lane as u8;
        state.attitude_healthy = self.health[self.active_lane].healthy;
        state
    }

    fn broadcast(&mut self, mut f: impl FnMut(&mut EskfCore) -> FusionStatus) -> FusionStatus {
        let mut best = FusionStatus::RejectedInvalid;
        for lane in &mut self.lanes {
            let result = f(lane);
            if result.is_accepted() {
                best = result;
            }
        }
        best
    }

    pub fn fuse_baro(&mut self, alt_m: f32, variance: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_baro(alt_m, variance))
    }

    pub fn fuse_baro_at(&mut self, t: TimestampUs, alt_m: f32, variance: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_baro_at(t, alt_m, variance))
    }

    pub fn fuse_mag(&mut self, mag_body_ut: [f32; 3], decl: f32, variance: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_mag(mag_body_ut, decl, variance))
    }

    pub fn fuse_mag_at(
        &mut self,
        t: TimestampUs,
        mag_body_ut: [f32; 3],
        decl: f32,
        variance: f32,
    ) -> FusionStatus {
        self.broadcast(|l| l.fuse_mag_at(t, mag_body_ut, decl, variance))
    }

    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        self.broadcast(|l| l.fuse_gnss_pos_vel(pos, vel, pos_var, vel_var))
    }

    pub fn fuse_gnss_pos_vel_at(
        &mut self,
        t: TimestampUs,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        self.broadcast(|l| l.fuse_gnss_pos_vel_at(t, pos, vel, pos_var, vel_var))
    }
}

impl<const N: usize> Default for MultiLaneEskf<N> {
    fn default() -> Self {
        Self::new(EskfConfig::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_bus::{ImuSample, TimestampUs};
    use rp_math::{BodyFrd, RadPerSec};

    #[test]
    fn lanes_run_independently_and_keep_active_lane_valid() {
        let mut lanes = MultiLaneEskf::<3>::default();
        let imu = ImuFiltered {
            sample_time: TimestampUs(2_000),
            gyro: Vec3::<BodyFrd, RadPerSec>::zero(),
            accel: Vec3::new(0.0, 0.0, -9.80665),
            delta_angle_rad: [0.0; 3],
            delta_vel_mps: [0.0, 0.0, -0.0196],
            delta_dt_s: 0.002,
            healthy: true,
        };
        let state = lanes.update_imu(&imu, 0.002);
        assert!(state.attitude_healthy);
        assert!(lanes.active_lane() < 3);
        assert_eq!(lanes.switch_count(), 0);
        let _ = ImuSample::default();
    }
}
