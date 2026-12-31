//! DataFlash `.bin` 黑匣子周期记录。

use rp_ap_compat::mavlink_gcs::GPS_FIX_TYPE_3D_FIX;
use rp_bus::ImuFiltered;
use rp_control::AttitudeRateSetpoint;

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn log_blackbox(&mut self, target: AttitudeRateSetpoint, filt: ImuFiltered) {
        if self.step_count.is_multiple_of(10) {
            let e = self.bus.state.att_b2n.to_euler();
            let tgt_e = target.target_euler_for_telemetry();
            let rad2deg = 180.0 / core::f32::consts::PI;
            self.blackbox.log_att(
                self.sim_time_us,
                tgt_e.roll * rad2deg,
                e.roll * rad2deg,
                tgt_e.pitch * rad2deg,
                e.pitch * rad2deg,
                tgt_e.yaw * rad2deg,
                e.yaw * rad2deg,
            );
            self.blackbox
                .log_rcou(self.sim_time_us, &self.bus.actuators.pwm_us);
            self.blackbox
                .log_imu(self.sim_time_us, filt.gyro.raw, filt.accel.raw, 0);
            self.blackbox.log_xkf1(
                self.sim_time_us,
                [e.roll * rad2deg, e.pitch * rad2deg, e.yaw * rad2deg],
                self.bus.state.vel_ned.raw,
            );
        }
        if self.step_count.is_multiple_of(50) {
            let (lat_e7, lon_e7, alt_mm) = self.home.ned_to_geo(self.truth_pos_ned);
            let gs = (self.truth_vel_ned[0].powi(2) + self.truth_vel_ned[1].powi(2)).sqrt();
            self.blackbox.log_baro(
                self.sim_time_us,
                -self.truth_pos_ned[2],
                self.baro_press_pa,
                2500,
            );
            self.blackbox.log_mag(self.sim_time_us, self.mag_mgauss);
            self.blackbox.log_gps(
                self.sim_time_us,
                GPS_FIX_TYPE_3D_FIX,
                14,
                GPS_FIX_TYPE_3D_FIX,
                0.8,
                lat_e7,
                lon_e7,
                alt_mm,
                gs,
                self.truth_vel_ned[2],
            );
        }
    }
}
