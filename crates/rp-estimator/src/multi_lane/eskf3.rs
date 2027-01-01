//! 每 IMU 一条 24 态 EKF3 通道的多通道估计器（[`MultiLaneEskf3`]）。
//!
//! 通道 `k` 只积分 IMU `k`，所有观测广播到全部通道；[`LaneSelector`] 按新息、削波、陀螺/加计分歧
//! 综合评分，以滞回 + 驻留时间选择主通道。切换时生成 [`LaneResetEvent`]（新通道减旧通道的位置、
//! 速度、航向差），供下游控制器平移设定点实现无扰切换。

use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_math::{wrap_pi, EulerRpy, Meters, Mps, Vec3, WorldNed};

use super::selector::{LaneResetEvent, LaneSample, LaneScore, LaneSelector, LaneSwitchConfig};
use crate::{Eskf3Core, EskfConfig, FusionStatus, StateEstimator};

#[derive(Clone, Debug)]
pub struct MultiLaneEskf3<const N: usize = 3> {
    lanes: [Eskf3Core; N],
    selector: LaneSelector<N>,
    active_lane: usize,
    switch_count: u32,
    last_reset: Option<LaneResetEvent>,
    reset_pending: bool,
}

/// 由两条通道当前状态计算切换重置量
pub(super) fn reset_event(
    timestamp: TimestampUs,
    from: (usize, &VehicleState),
    to: (usize, &VehicleState),
) -> LaneResetEvent {
    let (a, b) = (from.1, to.1);
    let mut ev = LaneResetEvent {
        timestamp,
        from_lane: from.0 as u8,
        to_lane: to.0 as u8,
        yaw_delta_rad: wrap_pi(b.att_b2n.to_euler().yaw - a.att_b2n.to_euler().yaw),
        ..LaneResetEvent::default()
    };
    for i in 0..3 {
        ev.pos_delta_ned[i] = b.pos_ned.raw[i] - a.pos_ned.raw[i];
        ev.vel_delta_ned[i] = b.vel_ned.raw[i] - a.vel_ned.raw[i];
    }
    ev
}

impl<const N: usize> MultiLaneEskf3<N> {
    pub fn new(config: EskfConfig) -> Self {
        Self::with_switch_config(config, LaneSwitchConfig::default())
    }

    pub fn with_switch_config(config: EskfConfig, switch: LaneSwitchConfig) -> Self {
        let lanes = core::array::from_fn(|i| {
            let mut lane = Eskf3Core::new(config);
            lane.set_lane_id(i as u8);
            lane
        });
        Self {
            lanes,
            selector: LaneSelector::new(switch),
            active_lane: 0,
            switch_count: 0,
            last_reset: None,
            reset_pending: false,
        }
    }

    pub const fn active_lane(&self) -> u8 {
        self.active_lane as u8
    }

    pub const fn switch_count(&self) -> u32 {
        self.switch_count
    }

    pub fn lane(&self, index: usize) -> Option<&Eskf3Core> {
        self.lanes.get(index)
    }

    pub fn lane_scores(&self) -> &[LaneScore; N] {
        self.selector.scores()
    }

    /// 最近一次主通道切换的重置量
    pub const fn last_reset_event(&self) -> Option<LaneResetEvent> {
        self.last_reset
    }

    /// 取走尚未被下游消费的切换重置量（每次切换只返回一次）
    pub fn take_reset_event(&mut self) -> Option<LaneResetEvent> {
        if self.reset_pending {
            self.reset_pending = false;
            self.last_reset
        } else {
            None
        }
    }

    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        for lane in &mut self.lanes {
            lane.set_initial_euler(rpy);
        }
    }

    pub fn set_initial_pos_vel(&mut self, pos: Vec3<WorldNed, Meters>, vel: Vec3<WorldNed, Mps>) {
        for lane in &mut self.lanes {
            lane.set_initial_pos_vel(pos, vel);
        }
    }

    pub fn set_extended_enabled(&mut self, enabled: bool) {
        for lane in &mut self.lanes {
            lane.set_extended_enabled(enabled);
        }
    }

    /// 向后兼容：同一个 IMU 广播给全部通道
    pub fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        let imus = [Some(*imu); N];
        self.update_imu_lanes(&imus, dt_s)
    }

    /// 真多 IMU：通道 `k` 只积分 `imus[k]`（`None` 表示该 IMU 本周期无数据）
    pub fn update_imu_lanes(&mut self, imus: &[Option<ImuFiltered>; N], dt_s: f32) -> VehicleState {
        let mut samples = [LaneSample::default(); N];
        let mut ts = TimestampUs(0);
        for (k, lane) in self.lanes.iter_mut().enumerate() {
            if let Some(imu) = imus[k] {
                let _ = lane.predict_imu(&imu, dt_s);
                ts = ts.max(imu.sample_time);
                samples[k] = LaneSample {
                    present: true,
                    gyro_rad_s: imu.gyro.raw,
                    accel_mps2: imu.accel.raw,
                    imu_healthy: imu.healthy,
                    innovation_ratio: lane.lane_health().innovation_ratio,
                    state_finite: lane.lane_health().healthy,
                };
            }
        }
        if let Some((from, to)) = self.selector.step(&samples, dt_s) {
            let a = self.lanes[from].vehicle_state();
            let b = self.lanes[to].vehicle_state();
            self.last_reset = Some(reset_event(ts, (from, &a), (to, &b)));
            self.reset_pending = true;
            self.active_lane = to;
            self.switch_count = self.selector.switch_count();
        }
        self.vehicle_state()
    }

    pub fn vehicle_state(&self) -> VehicleState {
        let mut s = self.lanes[self.active_lane].vehicle_state();
        s.active_ekf_lane = self.active_lane as u8;
        s.attitude_healthy = s.attitude_healthy && self.selector.scores()[self.active_lane].healthy;
        s
    }

    /// 主通道输出预测器的平滑状态
    pub fn output_vehicle_state(&self) -> VehicleState {
        let mut s = self.lanes[self.active_lane].output_vehicle_state();
        s.active_ekf_lane = self.active_lane as u8;
        s
    }

    /// 广播观测到全部通道，返回主通道的融合结果
    fn broadcast(&mut self, mut f: impl FnMut(&mut Eskf3Core) -> FusionStatus) -> FusionStatus {
        let mut active = FusionStatus::RejectedInvalid;
        for (k, lane) in self.lanes.iter_mut().enumerate() {
            let st = f(lane);
            if k == self.active_lane {
                active = st;
            }
        }
        active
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
        obs_time: TimestampUs,
        pos: Vec3<WorldNed, Meters>,
        vel: Vec3<WorldNed, Mps>,
        pos_var: f32,
        vel_var: f32,
    ) -> FusionStatus {
        self.broadcast(|l| l.fuse_gnss_pos_vel_at(obs_time, pos, vel, pos_var, vel_var))
    }

    pub fn fuse_baro(&mut self, alt_m: f32, var: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_baro(alt_m, var))
    }

    pub fn fuse_baro_at(&mut self, obs_time: TimestampUs, alt_m: f32, var: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_baro_at(obs_time, alt_m, var))
    }

    pub fn fuse_mag(&mut self, mag_ut: [f32; 3], decl: f32, var: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_mag(mag_ut, decl, var))
    }

    pub fn fuse_mag_at(
        &mut self,
        obs_time: TimestampUs,
        mag_ut: [f32; 3],
        decl: f32,
        var: f32,
    ) -> FusionStatus {
        self.broadcast(|l| l.fuse_mag_at(obs_time, mag_ut, decl, var))
    }

    pub fn fuse_airspeed(&mut self, tas: f32, heading_ne: [f32; 2], var: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_airspeed(tas, heading_ne, var))
    }

    pub fn fuse_rangefinder(&mut self, range_m: f32, var: f32) -> FusionStatus {
        self.broadcast(|l| l.fuse_rangefinder(range_m, var))
    }

    pub fn fuse_optical_flow(
        &mut self,
        flow_rad_s: [f32; 2],
        gyro_rad_s: [f32; 3],
        height_agl_m: f32,
        var: f32,
    ) -> FusionStatus {
        self.broadcast(|l| l.fuse_optical_flow(flow_rad_s, gyro_rad_s, height_agl_m, var))
    }
}

impl<const N: usize> Default for MultiLaneEskf3<N> {
    fn default() -> Self {
        Self::new(EskfConfig::default())
    }
}
