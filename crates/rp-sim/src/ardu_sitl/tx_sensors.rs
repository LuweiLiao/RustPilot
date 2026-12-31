//! 高频姿态与惯性/气压传感器遥测（20 Hz / 10 Hz / 5 Hz）。

use rp_ap_compat::encode_attitude;
use rp_ap_compat::mavlink_ardupilot::{
    encode_raw_imu, encode_scaled_imu2, encode_scaled_imu3, encode_scaled_pressure2, RawImu,
};
use rp_ap_compat::mavlink_ext::{encode_scaled_imu, encode_scaled_pressure, ScaledImu};

use super::telemetry::TelemetrySnapshot;
use super::ArduSitl;

impl TelemetrySnapshot {
    /// 加速度（mg）与角速度（mrad/s）的 MAVLink 整型量化
    fn scaled_imu(&self) -> ([i16; 3], [i16; 3]) {
        let Self { g, a, .. } = *self;
        let g_to_mg = 1000.0 / 9.80665;
        let acc_mg = [
            (a[0] * g_to_mg) as i16,
            (a[1] * g_to_mg) as i16,
            (a[2] * g_to_mg) as i16,
        ];
        let gyro_mrad = [
            (g[0] * 1000.0) as i16,
            (g[1] * 1000.0) as i16,
            (g[2] * 1000.0) as i16,
        ];
        (acc_mg, gyro_mrad)
    }
}

impl ArduSitl {
    pub(super) fn send_attitude_20hz(&mut self, snap: &TelemetrySnapshot) {
        let TelemetrySnapshot {
            sys_id,
            boot_ms,
            e,
            g,
            ..
        } = *snap;
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_attitude(
            sys_id, 1, seq, boot_ms, e.roll, e.pitch, e.yaw, g[0], g[1], g[2], &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_imu_10hz(&mut self, snap: &TelemetrySnapshot) {
        let TelemetrySnapshot {
            sys_id, boot_ms, ..
        } = *snap;
        let (acc_mg, gyro_mrad) = snap.scaled_imu();
        let mut pkt = [0u8; 280];
        let simu = ScaledImu {
            time_boot_ms: boot_ms,
            acc_mg,
            gyro_mrad_s: gyro_mrad,
            mag_mgauss: self.mag_mgauss,
            temperature_cdegc: 3650,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_scaled_imu(sys_id, 1, seq, &simu, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let rimu = RawImu {
            time_usec: self.sim_time_us,
            acc_mg,
            gyro_mrad_s: gyro_mrad,
            mag_mgauss: self.mag_mgauss,
            id: 0,
            temperature_cdegc: 3650,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_raw_imu(sys_id, 1, seq, &rimu, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_sensors_5hz(&mut self, snap: &TelemetrySnapshot) {
        let TelemetrySnapshot {
            sys_id, boot_ms, ..
        } = *snap;
        let (acc_mg, gyro_mrad) = snap.scaled_imu();
        let mut pkt = [0u8; 280];
        let simu = ScaledImu {
            time_boot_ms: boot_ms,
            acc_mg,
            gyro_mrad_s: gyro_mrad,
            mag_mgauss: self.mag_mgauss,
            temperature_cdegc: 3650,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_scaled_imu2(sys_id, 1, seq, &simu, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let seq = self.next_seq();
        if let Some(n) = encode_scaled_imu3(sys_id, 1, seq, &simu, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let seq = self.next_seq();
        if let Some(n) = encode_scaled_pressure(
            sys_id,
            1,
            seq,
            boot_ms,
            self.baro_press_pa * 0.01,
            0.0,
            2500,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
        let seq = self.next_seq();
        if let Some(n) = encode_scaled_pressure2(
            sys_id,
            1,
            seq,
            boot_ms,
            self.baro_press_pa * 0.01,
            0.0,
            2500,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }
}
