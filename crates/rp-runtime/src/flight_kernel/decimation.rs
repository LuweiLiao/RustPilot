//! Averages fast loop samples into the lower rate packet consumed by the slow loop.

use super::{FastLoopInput, FastLoopKernel, FastLoopOutput};
use crate::state::ImuDecimPacket;
use rp_bus::ImuFiltered;
use rp_estimator::VoterOutput;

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
            });
            self.sum_gyro = [0.0; 3];
            self.sum_accel = [0.0; 3];
            self.decim_cnt = 0;
        }
    }
}
