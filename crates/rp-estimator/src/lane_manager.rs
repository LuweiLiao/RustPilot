//! EKF3 风格多通道状态估计器。
//!
//! 每条 lane 都运行一份独立 ESKF。观测会广播到所有 lane，活动 lane 由健康度
//! 和新息一致性自动选择。数组容量固定，适合 MCU 和 SITL 共用。

use rp_bus::{ImuFiltered, VehicleState};

use crate::{EskfConfig, EskfCore, EskfFusionStats, FusionStatus, LaneHealth, StateEstimator};
use rp_math::{Meters, Mps, Vec3, WorldNed};

#[derive(Clone, Debug)]
pub struct MultiLaneEskf<const N: usize = 3> {
    lanes: [EskfCore; N],
    health: [LaneHealth; N],
    active_lane: usize,
    switch_count: u32,
}

impl<const N: usize> MultiLaneEskf<N> {
    pub fn new(config: EskfConfig) -> Self {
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
            active_lane: 0,
            switch_count: 0,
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

    pub fn lane_stats(&self, index: usize) -> Option<EskfFusionStats> {
        self.lanes.get(index).map(EskfCore::stats)
    }

    pub fn set_initial_pos_vel(&mut self, pos: Vec3<WorldNed, Meters>, vel: Vec3<WorldNed, Mps>) {
        for lane in &mut self.lanes {
            lane.set_initial_pos_vel(pos, vel);
        }
    }

    pub fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        for (index, lane) in self.lanes.iter_mut().enumerate() {
            let state = lane.update_imu(imu, dt_s);
            let lane_health = lane.lane_health();
            self.health[index] = LaneHealth {
                lane_id: index as u8,
                innovation_ratio: lane_health.innovation_ratio,
                accel_clipped_count: lane_health.accel_clipped_count,
                healthy: state.attitude_healthy && lane_health.innovation_ratio < 1.8,
            };
        }
        self.select_active_lane();
        let mut state = self.lanes[self.active_lane].vehicle_state();
        state.active_ekf_lane = self.active_lane as u8;
        state.attitude_healthy = self.health[self.active_lane].healthy;
        state
    }

    pub fn fuse_baro(&mut self, alt_m: f32, variance: f32) -> FusionStatus {
        let mut best = FusionStatus::RejectedInvalid;
        for lane in &mut self.lanes {
            let result = lane.fuse_baro(alt_m, variance);
            if result.is_accepted() {
                best = result;
            }
        }
        best
    }

    pub fn fuse_mag(
        &mut self,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        variance: f32,
    ) -> FusionStatus {
        let mut best = FusionStatus::RejectedInvalid;
        for lane in &mut self.lanes {
            let result = lane.fuse_mag(mag_body_ut, declination_rad, variance);
            if result.is_accepted() {
                best = result;
            }
        }
        best
    }

    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        let mut best = FusionStatus::RejectedInvalid;
        for lane in &mut self.lanes {
            let result = lane.fuse_gnss_pos_vel(pos, vel, pos_var, vel_var);
            if result.is_accepted() {
                best = result;
            }
        }
        best
    }

    fn select_active_lane(&mut self) {
        if N == 0 {
            return;
        }
        let current_healthy = self.health[self.active_lane].healthy;
        let mut best = self.active_lane;
        let mut best_score = lane_score(self.health[self.active_lane]);
        for index in 0..N {
            let score = lane_score(self.health[index]);
            if self.health[index].healthy && score < best_score {
                best = index;
                best_score = score;
            }
        }
        if !current_healthy {
            for index in 0..N {
                if self.health[index].healthy {
                    best = index;
                    break;
                }
            }
        }
        if best != self.active_lane {
            self.active_lane = best;
            self.switch_count = self.switch_count.saturating_add(1);
        }
    }
}

impl<const N: usize> Default for MultiLaneEskf<N> {
    fn default() -> Self {
        Self::new(EskfConfig::default())
    }
}

fn lane_score(health: LaneHealth) -> f32 {
    if !health.healthy {
        1.0e6
    } else {
        health.innovation_ratio + health.accel_clipped_count as f32 * 0.1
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
