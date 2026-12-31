//! 20 Hz 周期遥测调度器与单拍状态快照。

use rp_ap_compat::mavlink_ext::MAV_SEVERITY_INFO;
use rp_math::EulerRpy;

use super::ArduSitl;

/// 单个遥测拍内各消息共用的状态快照
#[derive(Copy, Clone)]
pub(super) struct TelemetrySnapshot {
    pub(super) sys_id: u8,
    pub(super) boot_ms: u32,
    pub(super) e: EulerRpy,
    pub(super) g: [f32; 3],
    pub(super) a: [f32; 3],
    pub(super) lat_e7: i32,
    pub(super) lon_e7: i32,
    pub(super) alt_amsl_mm: i32,
    pub(super) rel_alt_m: f32,
    pub(super) vel: [f32; 3],
    pub(super) gs: f32,
    pub(super) hdg_deg: f32,
}

impl ArduSitl {
    fn telemetry_snapshot(&self) -> TelemetrySnapshot {
        let sys_id = self.sys_id();
        let boot_ms = (self.sim_time_us / 1000) as u32;
        let e = self.bus.state.att_b2n.to_euler();
        let g = self.bus.state.gyro_body.raw;
        let a = self.bus.imu_filtered.accel.raw;
        let (lat_e7, lon_e7, alt_amsl_mm) = self.home.ned_to_geo(self.bus.state.pos_ned.raw);
        let rel_alt_m = -self.bus.state.pos_ned.z();
        let vel = self.bus.state.vel_ned.raw;
        let gs = (vel[0] * vel[0] + vel[1] * vel[1]).sqrt();
        let mut hdg_deg = e.yaw * (180.0 / core::f32::consts::PI);
        if hdg_deg < 0.0 {
            hdg_deg += 360.0;
        }
        TelemetrySnapshot {
            sys_id,
            boot_ms,
            e,
            g,
            a,
            lat_e7,
            lon_e7,
            alt_amsl_mm,
            rel_alt_m,
            vel,
            gs,
            hdg_deg,
        }
    }

    pub(super) fn emit_periodic_telemetry(&mut self) {
        let tick = self.telem_tick;
        self.telem_tick = self.telem_tick.wrapping_add(1);

        let snap = self.telemetry_snapshot();

        if tick == 4 && !self.banner_sent {
            self.banner_sent = true;
            self.send_ardupilot_banner();
        }
        if !self.ekf_announced && tick == 8 {
            self.ekf_announced = true;
            self.push_statustext(MAV_SEVERITY_INFO, "EKF3 IMU0 tilt alignment complete");
            self.push_statustext(MAV_SEVERITY_INFO, "EKF3 IMU0 yaw alignment complete");
            self.push_statustext(MAV_SEVERITY_INFO, "EKF3 IMU0 origin set");
        }

        // 1 Hz 核心系统、供电、电池、EKF、偏置、任务与内存状态
        if tick.is_multiple_of(20) {
            self.send_status_1hz(&snap);
        }

        // 0.2 Hz HOME_POSITION + GPS_GLOBAL_ORIGIN
        if tick % 100 == 10 {
            self.send_home_and_origin();
        }

        // 2 Hz GPS_RAW_INT + VIBRATION + AHRS + AHRS2
        if tick % 10 == 3 {
            self.send_nav_2hz(&snap);
        }

        // 20 Hz ATTITUDE
        self.send_attitude_20hz(&snap);

        // 10 Hz SCALED_IMU + RAW_IMU
        if tick.is_multiple_of(2) {
            self.send_imu_10hz(&snap);
        }

        // 5 Hz SCALED_IMU2/3 + PRESSURE/2 + SERVO_OUTPUT_RAW + GLOBAL/LOCAL_POS + VFR_HUD + RC + NAV + ATT_TARGET
        if tick.is_multiple_of(4) {
            self.send_sensors_5hz(&snap);
            self.send_state_5hz(&snap);
            self.send_attitude_target();
        }

        // 经典 MAVLink LOG_DATA 分块下载
        self.stream_log_chunks(snap.sys_id);
    }
}
