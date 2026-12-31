//! 1 Hz 系统状态遥测：心跳、SYS_STATUS、供电、电池、内存、EKF 与任务进度。

use rp_ap_compat::encode_heartbeat_with_state;
use rp_ap_compat::mavlink_ardupilot::{
    encode_battery_status, encode_hwstatus, encode_meminfo, encode_system_time, MavBatteryStatus,
};
use rp_ap_compat::mavlink_ext::{
    encode_sys_status, SysStatus, MAV_SYS_STATUS_PREARM_CHECK, MAV_SYS_STATUS_SENSOR_3D_ACCEL,
    MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_AHRS,
    MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_BATTERY, MAV_SYS_STATUS_SENSOR_GPS, MAV_SYS_STATUS_SENSOR_LOGGING,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS, MAV_SYS_STATUS_SENSOR_RC_RECEIVER,
    MAV_SYS_STATUS_SENSOR_YAW_POSITION,
};
use rp_ap_compat::mavlink_gcs::{
    encode_ekf_status_report, encode_mission_current, encode_power_status, EkfStatusReport,
    PowerStatus, EKF_ATTITUDE, EKF_POS_HORIZ_ABS, EKF_POS_VERT_ABS, EKF_VELOCITY_HORIZ,
    EKF_VELOCITY_VERT, MAV_POWER_STATUS_BRICK_VALID, MAV_POWER_STATUS_SERVO_VALID,
    MAV_POWER_STATUS_USB_CONNECTED,
};
use rp_ap_compat::{MAV_STATE_ACTIVE, MAV_STATE_CALIBRATING, MAV_STATE_STANDBY};

use super::telemetry::TelemetrySnapshot;
use super::ArduSitl;

impl ArduSitl {
    pub(super) fn send_status_1hz(&mut self, snap: &TelemetrySnapshot) {
        let TelemetrySnapshot {
            sys_id, boot_ms, ..
        } = *snap;
        let mut pkt = [0u8; 280];
        let sys_state = if self.is_armed() {
            MAV_STATE_ACTIVE
        } else if self.cal_active {
            MAV_STATE_CALIBRATING
        } else {
            MAV_STATE_STANDBY
        };
        let seq = self.next_seq();
        if let Some(n) = encode_heartbeat_with_state(
            sys_id,
            1,
            seq,
            self.vehicle,
            self.mode_mgr.mode(),
            self.is_armed(),
            sys_state,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }

        let all_sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO
            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
            | MAV_SYS_STATUS_SENSOR_3D_MAG
            | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
            | MAV_SYS_STATUS_SENSOR_GPS
            | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
            | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
            | MAV_SYS_STATUS_SENSOR_YAW_POSITION
            | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
            | MAV_SYS_STATUS_SENSOR_RC_RECEIVER
            | MAV_SYS_STATUS_SENSOR_AHRS
            | MAV_SYS_STATUS_SENSOR_LOGGING
            | MAV_SYS_STATUS_SENSOR_BATTERY
            | MAV_SYS_STATUS_PREARM_CHECK;
        let batt_mv = (self.bus.battery.voltage_v * 1000.0).clamp(0.0, 65535.0) as u16;
        let batt_ca = (self.bus.battery.current_a * 100.0).clamp(0.0, 32767.0) as i16;
        let sys_status = SysStatus {
            sensors_present: all_sensors,
            sensors_enabled: all_sensors,
            sensors_health: all_sensors,
            load_dpercent: 85, // 8.5%
            voltage_battery_mv: batt_mv,
            current_battery_ca: batt_ca,
            battery_remaining_pct: self.bus.battery.remaining_pct as i8,
            drop_rate_comm: 0,
            errors_comm: 0,
            errors_count: [0; 4],
        };
        let seq = self.next_seq();
        if let Some(n) = encode_sys_status(sys_id, 1, seq, &sys_status, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let seq = self.next_seq();
        if let Some(n) = encode_system_time(sys_id, 1, seq, 0, boot_ms, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let pwr = PowerStatus {
            vcc_mv: 5020,
            vservo_mv: 5100,
            flags: MAV_POWER_STATUS_BRICK_VALID
                | MAV_POWER_STATUS_SERVO_VALID
                | MAV_POWER_STATUS_USB_CONNECTED,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_power_status(sys_id, 1, seq, &pwr, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let mut batt_msg = MavBatteryStatus::default();
        batt_msg.voltages_mv[0] = batt_mv;
        batt_msg.current_battery_ca = batt_ca;
        batt_msg.battery_remaining_pct = self.bus.battery.remaining_pct as i8;
        batt_msg.charge_state = 1;
        let seq = self.next_seq();
        if let Some(n) = encode_battery_status(sys_id, 1, seq, &batt_msg, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let seq = self.next_seq();
        if let Some(n) = encode_meminfo(sys_id, 1, seq, 0, u16::MAX, 380_000, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let seq = self.next_seq();
        if let Some(n) = encode_hwstatus(sys_id, 1, seq, 5020, 0, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let ekf_rep = EkfStatusReport {
            velocity_variance: 0.01,
            pos_horiz_variance: 0.02,
            pos_vert_variance: 0.02,
            compass_variance: 0.02,
            terrain_alt_variance: 0.0,
            flags: EKF_ATTITUDE
                | EKF_VELOCITY_HORIZ
                | EKF_VELOCITY_VERT
                | EKF_POS_HORIZ_ABS
                | EKF_POS_VERT_ABS,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_ekf_status_report(sys_id, 1, seq, &ekf_rep, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let mseq = self.mode_mgr.mission.current_index() as u16;
        let seq = self.next_seq();
        if let Some(n) = encode_mission_current(sys_id, 1, seq, mseq, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        self.send_sensor_offsets();
    }
}
