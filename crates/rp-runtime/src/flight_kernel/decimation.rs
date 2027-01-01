//! Averages fast loop samples into the lower rate packet consumed by the slow loop.
//!
//! Besides the voted and filtered average, each physical IMU is accumulated on its own
//! (calibrated, unfiltered) so every EKF3 lane in the slow loop integrates exactly one IMU.

use super::{FastLoopInput, FastLoopKernel, FastLoopOutput};
use crate::state::ImuDecimPacket;
use rp_bus::{ImuFiltered, TimestampUs};
use rp_estimator::VoterOutput;
use rp_math::Vec3;

#[derive(Copy, Clone, Debug, Default)]
struct LaneSum {
    gyro: [f32; 3],
    accel: [f32; 3],
    count: u16,
    clipped: bool,
}

/// Per IMU sums over one decimation window.
#[derive(Copy, Clone, Debug, Default)]
pub struct LaneAccumulators {
    lanes: [LaneSum; 3],
}

impl LaneAccumulators {
    pub(super) fn push(&mut self, idx: usize, gyro: [f32; 3], accel: [f32; 3], clipped: bool) {
        if let Some(l) = self.lanes.get_mut(idx) {
            for n in 0..3 {
                l.gyro[n] += gyro[n];
                l.accel[n] += accel[n];
            }
            l.count = l.count.saturating_add(1);
            l.clipped |= clipped;
        }
    }

    /// Window averages; an IMU with no sample in the window is `None`. A lane is marked
    /// unhealthy when the voter excluded its IMU or any of its samples clipped.
    fn take(
        &mut self,
        stamp_us: u64,
        tick_dt_s: f32,
        healthy_mask: u8,
    ) -> [Option<ImuFiltered>; 3] {
        let out = core::array::from_fn(|k| {
            let l = self.lanes[k];
            if l.count == 0 {
                return None;
            }
            let inv = 1.0 / l.count as f32;
            let g = l.gyro.map(|v| v * inv);
            let a = l.accel.map(|v| v * inv);
            Some(ImuFiltered {
                sample_time: TimestampUs(stamp_us),
                gyro: Vec3::new(g[0], g[1], g[2]),
                accel: Vec3::new(a[0], a[1], a[2]),
                delta_angle_rad: l.gyro.map(|v| v * tick_dt_s),
                delta_vel_mps: l.accel.map(|v| v * tick_dt_s),
                delta_dt_s: tick_dt_s * l.count as f32,
                healthy: healthy_mask & (1 << k) != 0 && !l.clipped,
            })
        });
        *self = Self::default();
        out
    }
}

impl FastLoopKernel {
    pub(super) fn accumulate_decimation(
        &mut self,
        i: &FastLoopInput,
        filt: &ImuFiltered,
        voted: &VoterOutput,
        fft: f32,
        out: &mut FastLoopOutput,
    ) {
        self.sum_gyro
            .iter_mut()
            .zip(filt.gyro.raw)
            .for_each(|(x, v)| *x += v);
        self.sum_accel
            .iter_mut()
            .zip(filt.accel.raw)
            .for_each(|(x, v)| *x += v);
        self.decim_cnt = self.decim_cnt.saturating_add(1);
        if self.decim_cnt >= self.p2_decim_div {
            let d = self.p2_decim_div as f32;
            let imu_lanes = self.lanes.take(i.timestamp_us, i.dt_s, voted.healthy_mask);
            out.decim_pkt = Some(ImuDecimPacket {
                timestamp_us: i.timestamp_us,
                avg_gyro: self.sum_gyro.map(|v| v / d),
                avg_accel: self.sum_accel.map(|v| v / d),
                imu2_gyro: self.last_imu2_gyro,
                imu2_accel: self.last_imu2_accel,
                imu3_gyro: self.last_imu3_gyro,
                imu3_accel: self.last_imu3_accel,
                fft_sample_x: fft,
                dt_s: i.dt_s * d,
                imu_healthy: voted.healthy_mask != 0,
                active_imu: voted.active_imu,
                healthy_mask: voted.healthy_mask,
                temp_c: voted.sample.temp_c,
                vibe_rms: self.vibe_var.map(|v| libm::sqrtf(v.max(0.0))),
                clip_count: self.clip_count,
                baro_raw: i.baro_raw,
                spi1_mag_raw: i.spi1_mag_raw,
                armed: self.armed,
                safety_engaged: i.safety_engaged,
                motor_test_active: out.motor_test_active,
                cal_active: self.gyro_cal_active
                    || self.accel_6pt_active
                    || self.accel_simple_active,
                dshot_rate_khz: i.dshot_rate_khz,
                pwm_us: core::array::from_fn(|n| out.act_cmd.pwm_us[n]),
                p1_loop_count: self.tick,
                p1_max_jitter_us: i.p1_max_jitter_us,
                p1_max_cpu_us: i.p1_max_cpu_us,
                p1_max_wall_us: i.p1_max_wall_us,
                boot_gyro_cal_done: self.boot_gyro_cal_done,
                on_ground: self.on_ground,
                imu_lanes,
            });
            self.sum_gyro = [0.0; 3];
            self.sum_accel = [0.0; 3];
            self.decim_cnt = 0;
        }
    }
}
