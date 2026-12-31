//! 三冗余 IMU 开机静止陀螺零偏标定器（[`BootGyroCalibrator`]）。

use super::linalg::vec3_is_finite;
use super::types::BootGyroCalState;

/// 同时采集三个 IMU 的开机静止陀螺标定器。
#[derive(Copy, Clone, Debug)]
pub struct BootGyroCalibrator {
    active: bool,
    target_samples: u32,
    count: u32,
    max_gyro_step: f32,
    max_accel_delta: f32,
    gyro_sum: [[f64; 3]; 3],
    gyro_prev: [[f32; 3]; 3],
    accel_mean: [[f64; 3]; 3],
    state: BootGyroCalState,
}

impl BootGyroCalibrator {
    pub const fn new() -> Self {
        Self {
            active: false,
            target_samples: 750,
            count: 0,
            max_gyro_step: 0.05,
            max_accel_delta: 0.8,
            gyro_sum: [[0.0; 3]; 3],
            gyro_prev: [[0.0; 3]; 3],
            accel_mean: [[0.0; 3]; 3],
            state: BootGyroCalState::InProgress,
        }
    }
    pub fn start_boot_cal(&mut self, sample_rate_hz: u32) {
        self.target_samples = sample_rate_hz.saturating_mul(3).saturating_div(2).max(1);
        self.active = true;
        self.state = BootGyroCalState::InProgress;
        self.reset_accumulators();
    }
    pub fn start(&mut self, target_samples: u32) {
        self.target_samples = target_samples.max(1);
        self.active = true;
        self.state = BootGyroCalState::InProgress;
        self.reset_accumulators();
    }
    pub const fn state(&self) -> BootGyroCalState {
        self.state
    }
    pub const fn is_active(&self) -> bool {
        self.active
    }
    pub const fn sample_count(&self) -> u32 {
        self.count
    }
    pub fn push_samples(
        &mut self,
        gyros: [[f32; 3]; 3],
        accels: [[f32; 3]; 3],
    ) -> BootGyroCalState {
        if !self.active {
            return self.state;
        }
        for imu in 0..3 {
            if !vec3_is_finite(gyros[imu]) || !vec3_is_finite(accels[imu]) {
                self.motion();
                return self.state;
            }
            if self.count > 0 {
                for axis in 0..3 {
                    if libm::fabsf(gyros[imu][axis] - self.gyro_prev[imu][axis])
                        > self.max_gyro_step
                        || libm::fabs((accels[imu][axis] as f64) - self.accel_mean[imu][axis])
                            > self.max_accel_delta as f64
                    {
                        self.motion();
                        return self.state;
                    }
                }
            }
        }
        self.count += 1;
        for imu in 0..3 {
            for axis in 0..3 {
                self.gyro_sum[imu][axis] += gyros[imu][axis] as f64;
                let a = accels[imu][axis] as f64;
                let d = a - self.accel_mean[imu][axis];
                self.accel_mean[imu][axis] += d / self.count as f64;
                self.gyro_prev[imu][axis] = gyros[imu][axis];
            }
        }
        if self.count >= self.target_samples {
            let mut out = [[0.0; 3]; 3];
            for (imu, out_imu) in out.iter_mut().enumerate() {
                for (axis, value) in out_imu.iter_mut().enumerate() {
                    *value = (self.gyro_sum[imu][axis] / self.count as f64) as f32;
                }
            }
            self.active = false;
            self.state = BootGyroCalState::Done(out);
        }
        self.state
    }
    pub fn push(&mut self, gyros: [[f32; 3]; 3], accels: [[f32; 3]; 3]) -> BootGyroCalState {
        self.push_samples(gyros, accels)
    }
    fn motion(&mut self) {
        self.active = false;
        self.state = BootGyroCalState::MotionDetected;
        self.reset_accumulators();
    }
    fn reset_accumulators(&mut self) {
        self.count = 0;
        self.gyro_sum = [[0.0; 3]; 3];
        self.gyro_prev = [[0.0; 3]; 3];
        self.accel_mean = [[0.0; 3]; 3];
    }
}

impl Default for BootGyroCalibrator {
    fn default() -> Self {
        Self::new()
    }
}
