//! 按需出站消息：启动横幅、版本、Home/原点、传感器偏置与姿态目标。

use rp_ap_compat::mavlink_ardupilot::{
    encode_attitude_target, encode_gps_global_origin, encode_home_position,
    encode_protocol_version, encode_sensor_offsets, AttitudeTargetMsg, MavHomePosition,
    SensorOffsets,
};
use rp_ap_compat::mavlink_ext::{MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE};
use rp_ap_compat::mavlink_gcs::{encode_autopilot_version, AutopilotVersion};
use rp_params::{devid, CoreParams};

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn send_ardupilot_banner(&mut self) {
        self.push_statustext(
            MAV_SEVERITY_INFO,
            "ArduCopter V4.6.0-RustPilot (v1.0.0 SITL)",
        );
        let b2 = format!("SITL Backend: {} | 500Hz ESKF", self.backend.name());
        self.push_statustext(MAV_SEVERITY_INFO, &b2);
        self.push_statustext(
            MAV_SEVERITY_INFO,
            "CUAV-X7Plus-SITL 51710001 52500900 00000001",
        );
        let b4 = format!(
            "Frame: {:?} | PARAMS={}",
            self.vehicle,
            CoreParams::param_count()
        );
        self.push_statustext(MAV_SEVERITY_INFO, &b4);
        self.push_statustext(MAV_SEVERITY_INFO, "RCOut: PWM400:1-4 PWM50:5-8");
        self.push_statustext(
            MAV_SEVERITY_INFO,
            "IMU0:ICM42688P IMU1:ICM20689 IMU2:ICM20689",
        );
        self.push_statustext(
            MAV_SEVERITY_INFO,
            "BARO:2xMS5611 MAG:RM3100(SITL) GPS:3D-14sat",
        );
        self.push_statustext(
            MAV_SEVERITY_NOTICE,
            "PreArm: All checks passed, ready to arm",
        );
    }

    pub(super) fn send_autopilot_version(&mut self) {
        let mut ver = AutopilotVersion::rustpilot(4, 6, 0, 0x1209, 0x5740, 0x5171_0001_5250_0900)
            .with_board_and_uid2(devid::AP_HW_CUAV_X7_PRO, (0x5171_0001, 0x5250_0900, 1));
        ver.flight_custom_version = *b"rp-v1.00";
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_autopilot_version(self.sys_id(), 1, seq, &ver, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_protocol_version(&mut self) {
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_protocol_version(self.sys_id(), 1, seq, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_home_and_origin(&mut self) {
        let sys_id = self.sys_id();
        let home_lat = self.mode_mgr.home.lat_1e7;
        let home_lon = self.mode_mgr.home.lon_1e7;
        let home_alt_mm = (self.mode_mgr.home.alt_m * 1000.0) as i32;
        let home_msg = MavHomePosition {
            latitude_e7: home_lat,
            longitude_e7: home_lon,
            altitude_mm: home_alt_mm,
            local_xyz: [0.0; 3],
            q: [1.0, 0.0, 0.0, 0.0],
            approach_xyz: [0.0, 0.0, -1.0],
        };
        let mut pkt = [0u8; 280];
        let seq1 = self.next_seq();
        if let Some(n) = encode_home_position(sys_id, 1, seq1, &home_msg, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let seq2 = self.next_seq();
        if let Some(n) = encode_gps_global_origin(
            sys_id,
            1,
            seq2,
            home_lat,
            home_lon,
            home_alt_mm,
            self.sim_time_us,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_sensor_offsets(&mut self) {
        let ofs = SensorOffsets {
            mag_declination_rad: self.params.compass_dec_rad,
            raw_press_pa: self.baro_press_pa as i32,
            raw_temp_cdeg: 2500,
            gyro_cal: [
                self.params.ins_gyroffs_x,
                self.params.ins_gyroffs_y,
                self.params.ins_gyroffs_z,
            ],
            accel_cal: [
                self.params.ins_accoffs_x,
                self.params.ins_accoffs_y,
                self.params.ins_accoffs_z,
            ],
            mag_ofs: [
                self.params.compass_ofs_x as i16,
                self.params.compass_ofs_y as i16,
                self.params.compass_ofs_z as i16,
            ],
        };
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_sensor_offsets(self.sys_id(), 1, seq, &ofs, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_attitude_target(&mut self) {
        let boot_ms = (self.sim_time_us / 1000) as u32;
        let msg = AttitudeTargetMsg {
            time_boot_ms: boot_ms,
            q: self.last_target.target_att.wxyz,
            body_roll_rate: self.bus.state.gyro_body.x(),
            body_pitch_rate: self.bus.state.gyro_body.y(),
            body_yaw_rate: self.bus.state.gyro_body.z(),
            thrust: self.last_target.collective_thrust.clamp(0.0, 1.0),
            type_mask: 0,
        };
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_attitude_target(self.sys_id(), 1, seq, &msg, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }
}
