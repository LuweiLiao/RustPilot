//! Slow loop outputs: telemetry snapshot and blackbox sample assembly.

use super::{SlowLoopInput, SlowLoopKernel};
use crate::state::{BlackboxSample, ImuDecimPacket, RtSnapshot};
use rp_bus::VehicleState;
use rp_control::AttitudeRateSetpoint;

impl SlowLoopKernel {
    pub(super) fn build_snapshot(
        &self,
        i: &SlowLoopInput,
        pkt: &ImuDecimPacket,
        state: &VehicleState,
        sp: &AttitudeRateSetpoint,
        mask: u8,
    ) -> RtSnapshot {
        let ext = self.eskf.extended_state();
        let e = state.att_b2n.to_euler();
        let mut ekf_flags = 0u16;
        if state.attitude_healthy {
            ekf_flags |= 1 << 0;
        }
        if state.attitude_healthy {
            ekf_flags |= 1 << 1;
        }
        if self.eskf.baro_initialized() {
            ekf_flags |= 1 << 2;
        }
        if state.position_healthy {
            ekf_flags |= (1 << 3) | (1 << 4);
        }
        if self.eskf.baro_initialized() {
            ekf_flags |= 1 << 5;
        }
        RtSnapshot {
            timestamp_us: pkt.timestamp_us,
            roll_rad: e.roll,
            pitch_rad: e.pitch,
            yaw_rad: e.yaw,
            alt_m: self.eskf.altitude_m(),
            pressure_pa: self.baro_pressure_pa,
            baro_temp_c: self.baro_temp_c,
            baro2_pressure_pa: i.baro2_pressure_pa.unwrap_or(101325.0),
            baro2_temp_c: i.baro2_temp_c,
            pos_ned: state.pos_ned.raw,
            vel_ned: state.vel_ned.raw,
            gyro_rad_s: state.gyro_body.raw,
            accel_mps2: pkt.avg_accel,
            imu2_gyro_rad_s: pkt.imu2_gyro,
            imu2_accel_mps2: pkt.imu2_accel,
            imu2_ok: (pkt.healthy_mask & 2) != 0,
            imu3_gyro_rad_s: pkt.imu3_gyro,
            imu3_accel_mps2: pkt.imu3_accel,
            imu3_ok: (pkt.healthy_mask & 4) != 0,
            gyro_bias_rad_s: self.eskf.gyro_bias().raw,
            mag_mgauss: self.mag_mgauss,
            temp_c: pkt.temp_c,
            prearm_mask: mask,
            cal_active: pkt.cal_active,
            attitude_healthy: state.attitude_healthy,
            position_healthy: state.position_healthy,
            imu_healthy: pkt.imu_healthy,
            baro_ok: i.baro_ok,
            mag_ok: self.mag_any_ok,
            ekf_ok: state.attitude_healthy,
            armed: pkt.armed,
            safety_engaged: pkt.safety_engaged,
            mode: self.mode_mgr.mode(),
            vehicle_class: self.vehicle_class,
            rc_failsafe: i.ctrl.rc.failsafe,
            rc_channels_us: i.ctrl.rc_channels_us,
            pwm_us: pkt.pwm_us,
            active_imu: pkt.active_imu,
            healthy_mask: pkt.healthy_mask,
            motor_test_active: pkt.motor_test_active,
            dshot_rate_khz: pkt.dshot_rate_khz,
            batt_voltage_v: i.power.batt_voltage_v,
            batt_current_a: i.power.batt_current_a,
            batt_remaining_pct: i.ctrl.battery.remaining_pct,
            batt_healthy: i.power.batt_healthy,
            gps_fix_type: i.gnss.fix.fix_type,
            gps_sats: i.gnss.fix.num_sv,
            gps_lat_e7: i.gnss.fix.lat_deg_1e7,
            gps_lon_e7: i.gnss.fix.lon_deg_1e7,
            gps_alt_mm: i.gnss.fix.alt_msl_mm,
            gps_eph: i.gnss.fix.h_acc_m,
            gps_epv: i.gnss.fix.v_acc_m,
            gps_vel_cms: (i.gnss.fix.ground_speed_mps * 100.0) as i16,
            gps_cog_cdeg: (i.gnss.fix.heading_deg * 100.0) as u16,
            gps_has_origin: self.mode_mgr.home.valid,
            home_valid: self.mode_mgr.home.valid,
            home_lat_e7: self.mode_mgr.home.lat_1e7,
            home_lon_e7: self.mode_mgr.home.lon_1e7,
            home_alt_mm: (self.mode_mgr.home.alt_m * 1000.0) as i32,
            target_att_wxyz: sp.target_att.wxyz,
            target_att_q: sp.target_att.wxyz,
            target_rates_rad_s: sp.target_rate_ff,
            target_thrust: sp.collective_thrust,
            ekf_variances: self.eskf.ekf_variances(),
            ekf_flags,
            vibe_mps2: pkt.vibe_rms,
            vibe_clips: pkt.clip_count,
            p1_loop_count: pkt.p1_loop_count,
            p1_max_jitter_us: pkt.p1_max_jitter_us,
            p1_max_cpu_us: pkt.p1_max_cpu_us,
            p1_max_wall_us: pkt.p1_max_wall_us,
            p2_max_exec_us: i.p2_exec_us,
            fft_peak_hz: self.last_fft_peak_hz,
            notch_target_hz: self.notch_target_hz,
            wind_ne_mps: ext.wind_ne_mps,
            terrain_height_m: ext.terrain_height_m,
            active_ekf_lane: state.active_ekf_lane,
            throttle_pct: (i.ctrl.rc.throttle * 100.0) as u8,
            baro2_ok: i.baro2_pressure_pa.is_some(),
            on_ground: pkt.on_ground,
            boot_gyro_cal_done: pkt.boot_gyro_cal_done,
            p2_loop_count: self.p2_count,
            attitude_wxyz: state.att_b2n.wxyz,
            rc_rssi: i.ctrl.rc.link_quality,
        }
    }

    pub(super) fn build_blackbox(
        &self,
        pkt: &ImuDecimPacket,
        state: &VehicleState,
    ) -> BlackboxSample {
        let e = state.att_b2n.to_euler();
        let r = 180.0 / core::f32::consts::PI;
        let mut pwm = [1000; 16];
        pwm[..8].copy_from_slice(&pkt.pwm_us);
        BlackboxSample {
            time_us: pkt.timestamp_us,
            roll_deg: e.roll * r,
            pitch_deg: e.pitch * r,
            yaw_deg: e.yaw * r,
            vel_ned: state.vel_ned.raw,
            gyro: pkt.avg_gyro,
            accel: pkt.avg_accel,
            vibe_mps2: pkt.vibe_rms,
            clip_count: pkt.clip_count,
            alt_m: self.eskf.altitude_m(),
            pressure_pa: self.baro_pressure_pa,
            baro_temp_cdeg: (self.baro_temp_c * 100.0) as i16,
            mag_mgauss: self.mag_mgauss,
            active_imu: pkt.active_imu,
            pwm_us: pwm,
        }
    }
}
