#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 状态估计框架（多通道 ESKF 底座 + 三冗余 IMU 投票 + 惯导前端增量积分 + 动态滤波器）。
//!
//! - [`ImuFrontend`] 与 [`ComplementaryEstimator`]：向后兼容的轻量化前端滤波与互补姿态估计器；
//! - [`voter::MultiImuVoter`]：三冗余 IMU 故障检测、TMR 投票隔离与无扰切换；
//! - [`eskf::EskfCore`]：纯 `no_std` 零堆分配 15 态误差状态卡尔曼滤波器（含时间对齐延迟融合、输出预测器与 Joseph 稳定更新）；
//! - [`eskf3::Eskf3Core`]：24 态全耦合 EKF3（风速、地磁、机体磁场、地形与空速/测距/光流融合）；
//! - [`multi_lane`]：每 IMU 一条通道的多通道估计器与带滞回的主通道选择。

#[cfg(test)]
extern crate std;

pub mod calibration;
pub mod eskf;
pub mod eskf3;
pub mod multi_lane;
pub mod rangefinder;
#[cfg(test)]
pub(crate) mod test_sim;
pub mod voter;
pub mod wheel_encoder;

pub use calibration::{
    AccelCalResult, AccelCalibrator, AccelFace, BootGyroCalState, BootGyroCalibrator, CalError,
    GyroCalStatus, GyroCalibrator, ImuCalibration, MagCalProgress, MagCalResult, MagCalibrator,
    PerImuCalibration, SensorCalibrationData, MAG_CAL_MAX_SAMPLES, STANDARD_GRAVITY_MPS2,
};
pub use eskf::{
    DelayBuffer, DelayedStateSnapshot, EskfConfig, EskfCore, EskfFusionStats, FusionStatus,
    OutputPredictor, StateCorrection, STATE_DIM,
};
pub use eskf3::{
    Ekf3AuxStats, Ekf3ExtConfig, Ekf3ExtendedState, Eskf3Core, MultiLaneEskf3, EKF3_COV_LEN,
    EKF3_STATE_DIM,
};
pub use multi_lane::{LaneResetEvent, LaneScore, LaneSwitchConfig, MultiLaneEskf};

/// 旧模块路径兼容（`rp_estimator::lane_manager::MultiLaneEskf`）
pub mod lane_manager {
    pub use crate::multi_lane::MultiLaneEskf;
}
pub use rangefinder::{RangefinderFilter, RangefinderMeasurement, RangefinderOutput};
pub use voter::{ImuSlotHealth, MultiImuVoter, VoterConfig, VoterMode, VoterOutput, MAX_IMUS};
pub use wheel_encoder::{WheelEncoderFilter, WheelEncoderMeasurement, WheelEncoderOutput};

use rp_bus::{ImuFiltered, ImuSample, VehicleState};
use rp_math::{
    clamp_f32, BiquadFilter, BodyFrd, EulerRpy, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed,
};

/// 单条 ESKF 通道健康度指标（支持 Multi-Lane 自动投票切换）
#[derive(Copy, Clone, Debug, Default)]
pub struct LaneHealth {
    pub lane_id: u8,
    pub innovation_ratio: f32,
    pub accel_clipped_count: u32,
    pub healthy: bool,
}

/// 统一状态估计器 Trait（支持后续无缝替换完整 24 态多通道 ESKF）
pub trait StateEstimator {
    fn reset(&mut self);
    fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState;
    fn lane_health(&self) -> LaneHealth;
}

/// IMU 前端处理器（动态陷波 + 二阶低通 + Δθ/Δv 增量累加）
#[derive(Clone, Debug)]
pub struct ImuFrontend {
    gyro_lpf: [BiquadFilter; 3],
    gyro_notch: [BiquadFilter; 3],
    accel_lpf: [BiquadFilter; 3],
    notch_enabled: bool,
    sample_hz: f32,
}

impl ImuFrontend {
    pub fn new(sample_hz: f32, gyro_cutoff_hz: f32, accel_cutoff_hz: f32) -> Self {
        Self {
            gyro_lpf: [BiquadFilter::lowpass(sample_hz, gyro_cutoff_hz); 3],
            gyro_notch: [BiquadFilter::passthrough(); 3],
            accel_lpf: [BiquadFilter::lowpass(sample_hz, accel_cutoff_hz); 3],
            notch_enabled: false,
            sample_hz,
        }
    }

    pub fn update_harmonic_notch(&mut self, center_hz: f32, q: f32, enabled: bool) {
        self.notch_enabled = enabled;
        if enabled {
            for f in &mut self.gyro_notch {
                f.configure_notch(self.sample_hz, center_hz, q);
            }
        }
    }

    pub fn process(&mut self, raw: &ImuSample, dt_s: f32) -> ImuFiltered {
        let mut g = [0.0f32; 3];
        let mut a = [0.0f32; 3];
        let finite =
            raw.gyro.is_finite() && raw.accel.is_finite() && dt_s > 0.0 && dt_s.is_finite();
        if finite {
            for i in 0..3 {
                let gx = if self.notch_enabled {
                    self.gyro_notch[i].apply(raw.gyro.raw[i])
                } else {
                    raw.gyro.raw[i]
                };
                g[i] = self.gyro_lpf[i].apply(gx);
                a[i] = self.accel_lpf[i].apply(raw.accel.raw[i]);
            }
        }
        ImuFiltered {
            sample_time: raw.sample_time,
            gyro: Vec3::<BodyFrd, RadPerSec>::new(g[0], g[1], g[2]),
            accel: Vec3::<BodyFrd, Mps2>::new(a[0], a[1], a[2]),
            delta_angle_rad: [g[0] * dt_s, g[1] * dt_s, g[2] * dt_s],
            delta_vel_mps: [a[0] * dt_s, a[1] * dt_s, a[2] * dt_s],
            delta_dt_s: dt_s,
            healthy: finite && !raw.accel_clipped,
        }
    }
}

/// Phase 1 确定性互补/非线性 SO(3) 姿态估计器（零堆分配）
#[derive(Clone, Debug)]
pub struct ComplementaryEstimator {
    att_b2n: Quat<BodyFrd, WorldNed>,
    gyro_bias: Vec3<BodyFrd, RadPerSec>,
    pos_ned: Vec3<WorldNed, Meters>,
    vel_ned: Vec3<WorldNed, Mps>,
    kp_acc: f32,
    ki_bias: f32,
    lane: LaneHealth,
}

impl ComplementaryEstimator {
    pub fn new() -> Self {
        Self {
            att_b2n: Quat::identity(),
            gyro_bias: Vec3::zero(),
            pos_ned: Vec3::zero(),
            vel_ned: Vec3::zero(),
            kp_acc: 1.5,
            ki_bias: 0.05,
            lane: LaneHealth {
                lane_id: 0,
                innovation_ratio: 0.0,
                accel_clipped_count: 0,
                healthy: true,
            },
        }
    }

    pub fn inject_truth_kinematics(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
    ) {
        self.pos_ned = pos_ned;
        self.vel_ned = vel_ned;
    }

    pub fn set_initial_attitude(&mut self, att: Quat<BodyFrd, WorldNed>) {
        self.att_b2n =
            Quat::from_wxyz_normalized(att.wxyz[0], att.wxyz[1], att.wxyz[2], att.wxyz[3]);
    }

    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        self.att_b2n = Quat::from_euler(rpy);
    }
}

impl Default for ComplementaryEstimator {
    fn default() -> Self {
        Self::new()
    }
}

impl StateEstimator for ComplementaryEstimator {
    fn reset(&mut self) {
        self.att_b2n = Quat::identity();
        self.gyro_bias = Vec3::zero();
        self.pos_ned = Vec3::zero();
        self.vel_ned = Vec3::zero();
        self.lane.innovation_ratio = 0.0;
        self.lane.healthy = true;
    }

    fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        let mut corr = Vec3::<BodyFrd, RadPerSec>::zero();
        let anorm = imu.accel.norm();

        // 在合理比力窗口内用加速度计修正重力方向
        if imu.healthy && anorm > 4.0 && anorm < 18.0 {
            let acc_unit = Vec3::<BodyFrd, Mps2>::new(
                imu.accel.x() / anorm,
                imu.accel.y() / anorm,
                imu.accel.z() / anorm,
            );
            // 静止/匀速时，NED 下比力约为 (0, 0, -g)，其单位向量为 (0, 0, -1)
            let expected_specific_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, -1.0);
            let expected_body = self.att_b2n.inverse().transform(expected_specific_ned);
            let err = acc_unit.cross(expected_body);
            self.lane.innovation_ratio = clamp_f32(err.norm(), 0.0, 2.0);
            corr = Vec3::new(
                err.x() * self.kp_acc,
                err.y() * self.kp_acc,
                err.z() * self.kp_acc,
            );
            self.gyro_bias = Vec3::new(
                clamp_f32(
                    self.gyro_bias.x() - err.x() * self.ki_bias * dt_s,
                    -0.2,
                    0.2,
                ),
                clamp_f32(
                    self.gyro_bias.y() - err.y() * self.ki_bias * dt_s,
                    -0.2,
                    0.2,
                ),
                clamp_f32(
                    self.gyro_bias.z() - err.z() * self.ki_bias * dt_s,
                    -0.2,
                    0.2,
                ),
            );
        } else if !imu.healthy {
            self.lane.accel_clipped_count = self.lane.accel_clipped_count.saturating_add(1);
        }

        let omega_corr = imu.gyro - self.gyro_bias + corr;
        self.att_b2n = self.att_b2n.integrate_body_rate(omega_corr, dt_s);
        self.lane.healthy = imu.healthy && self.lane.innovation_ratio < 0.8;

        VehicleState {
            timestamp: imu.sample_time,
            att_b2n: self.att_b2n,
            gyro_body: imu.gyro - self.gyro_bias,
            pos_ned: self.pos_ned,
            vel_ned: self.vel_ned,
            airspeed_mps: None,
            active_ekf_lane: self.lane.lane_id,
            attitude_healthy: self.lane.healthy,
            position_healthy: true,
        }
    }

    fn lane_health(&self) -> LaneHealth {
        self.lane
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_bus::TimestampUs;

    #[test]
    fn estimator_converges_to_level_gravity() {
        let mut est = ComplementaryEstimator::new();
        est.set_initial_euler(EulerRpy {
            roll: 0.35,
            pitch: -0.25,
            yaw: 0.0,
        });
        let dt = 0.002;
        let mut state = VehicleState::default();
        for i in 0..2500 {
            let imu = ImuFiltered {
                sample_time: TimestampUs((i as u64) * 2000),
                gyro: Vec3::zero(),
                accel: Vec3::new(0.0, 0.0, -9.80665),
                delta_angle_rad: [0.0; 3],
                delta_vel_mps: [0.0, 0.0, -9.80665 * dt],
                delta_dt_s: dt,
                healthy: true,
            };
            state = est.update_imu(&imu, dt);
        }
        let rpy = state.att_b2n.to_euler();
        assert!(rpy.roll.abs() < 0.02, "roll did not converge: {}", rpy.roll);
        assert!(
            rpy.pitch.abs() < 0.02,
            "pitch did not converge: {}",
            rpy.pitch
        );
    }
}
