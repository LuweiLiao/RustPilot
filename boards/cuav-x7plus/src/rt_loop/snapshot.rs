//! 飞行状态快照：P2 写入，遥测与外设任务按值读取。

use core::cell::Cell;

use embassy_sync::blocking_mutex::CriticalSectionMutex;
use rp_vehicles::{FlightMode, VehicleClass};

#[derive(Copy, Clone, Debug)]
pub struct RtSnapshot {
    pub timestamp_us: u64,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub alt_m: f32,
    pub pos_ned: [f32; 3],
    pub vel_ned: [f32; 3],
    pub pressure_pa: f32,
    pub baro_temp_c: f32,
    pub gyro_rad_s: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub imu2_gyro_rad_s: [f32; 3],
    pub imu2_accel_mps2: [f32; 3],
    pub imu3_gyro_rad_s: [f32; 3],
    pub imu3_accel_mps2: [f32; 3],
    pub gyro_bias_rad_s: [f32; 3],
    pub ekf3_wind_ne_mps: [f32; 2],
    pub ekf3_terrain_height_m: f32,
    pub ekf3_active_lane: u8,
    pub mag_mgauss: [i16; 3],
    pub temp_c: f32,
    pub prearm_mask: u8,
    pub cal_active: bool,
    pub attitude_wxyz: [f32; 4],
    pub target_att_wxyz: [f32; 4],
    pub target_thrust: f32,
    #[allow(dead_code)]
    pub home_valid: bool,
    pub home_lat_e7: i32,
    pub home_lon_e7: i32,
    pub home_alt_mm: i32,
    pub loop_count: u32,
    pub p2_loop_count: u32,
    #[allow(dead_code)]
    pub active_imu: u8,
    #[allow(dead_code)]
    pub imu_healthy_mask: u8,
    pub baro_ok: bool,
    pub mag_ok: bool,
    pub imu_healthy: bool,
    pub armed: bool,
    #[allow(dead_code)]
    pub safety_engaged: bool,
    #[allow(dead_code)]
    pub motor_test_active: bool,
    #[allow(dead_code)]
    pub dshot_rate_khz: u16,
    pub mode: FlightMode,
    pub vehicle_class: VehicleClass,
    #[allow(dead_code)]
    pub fft_peak_hz: f32,
    #[allow(dead_code)]
    pub notch_center_hz: f32,
    #[allow(dead_code)]
    pub vibe_mps2: [f32; 3],
    #[allow(dead_code)]
    pub clip_count: u32,
    #[allow(dead_code)]
    pub mission_seq: u16,
    #[allow(dead_code)]
    pub mission_count: u16,
    pub gps_fix_type: u8,
    pub gps_sats: u8,
    pub gps_lat_e7: i32,
    pub gps_lon_e7: i32,
    pub gps_alt_mm: i32,
    pub gps_pdop: f32,
    pub gps_groundspeed_mps: f32,
    pub rc_channels_us: [u16; 16],
    pub rc_rssi: u8,
    pub rc_failsafe: bool,
    pub max_jitter_us: u32,
    pub p1_max_cpu_us: u32,
    pub max_exec_us: u32,
    pub p2_max_exec_us: u32,
    pub pwm_us: [u16; 8],
    #[allow(dead_code)]
    pub boot_gyro_cal_done: bool,
    #[allow(dead_code)]
    pub on_ground: bool,
    #[allow(dead_code)]
    pub ekf_variances: [f32; 5],
    #[allow(dead_code)]
    pub ekf_baro_ok: bool,
    #[allow(dead_code)]
    pub ekf_gnss_ok: bool,
    #[allow(dead_code)]
    pub ekf_mag_ok: bool,
}

impl RtSnapshot {
    /// 上电初值，同时用于静态槽位与 `Default`。
    const INIT: Self = Self {
        timestamp_us: 0,
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rad: 0.0,
        alt_m: 0.0,
        pos_ned: [0.0; 3],
        vel_ned: [0.0; 3],
        pressure_pa: 101_325.0,
        baro_temp_c: 25.0,
        gyro_rad_s: [0.0; 3],
        accel_mps2: [0.0, 0.0, -9.80665],
        imu2_gyro_rad_s: [0.0; 3],
        imu2_accel_mps2: [0.0, 0.0, -9.80665],
        imu3_gyro_rad_s: [0.0; 3],
        imu3_accel_mps2: [0.0, 0.0, -9.80665],
        gyro_bias_rad_s: [0.0; 3],
        ekf3_wind_ne_mps: [0.0; 2],
        ekf3_terrain_height_m: 0.0,
        ekf3_active_lane: 0,
        mag_mgauss: [0; 3],
        temp_c: 25.0,
        prearm_mask: 0x05,
        cal_active: false,
        attitude_wxyz: [1.0, 0.0, 0.0, 0.0],
        target_att_wxyz: [1.0, 0.0, 0.0, 0.0],
        target_thrust: 0.0,
        home_valid: false,
        home_lat_e7: 0,
        home_lon_e7: 0,
        home_alt_mm: 0,
        loop_count: 0,
        p2_loop_count: 0,
        active_imu: 0,
        imu_healthy_mask: 0,
        baro_ok: false,
        mag_ok: false,
        imu_healthy: false,
        armed: false,
        safety_engaged: false,
        motor_test_active: false,
        dshot_rate_khz: 0,
        mode: FlightMode::Stabilize,
        vehicle_class: VehicleClass::QuadCopter,
        fft_peak_hz: 0.0,
        notch_center_hz: 80.0,
        vibe_mps2: [0.0; 3],
        clip_count: 0,
        mission_seq: 0,
        mission_count: 0,
        gps_fix_type: 0,
        gps_sats: 0,
        gps_lat_e7: 0,
        gps_lon_e7: 0,
        gps_alt_mm: 0,
        gps_pdop: 99.99,
        gps_groundspeed_mps: 0.0,
        rc_channels_us: [1500; 16],
        rc_rssi: 0,
        rc_failsafe: true,
        max_jitter_us: 0,
        p1_max_cpu_us: 0,
        max_exec_us: 0,
        p2_max_exec_us: 0,
        pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
        boot_gyro_cal_done: false,
        on_ground: true,
        ekf_variances: [1.0; 5],
        ekf_baro_ok: false,
        ekf_gnss_ok: false,
        ekf_mag_ok: false,
    };
}

impl Default for RtSnapshot {
    fn default() -> Self {
        Self::INIT
    }
}

static RT_SNAPSHOT: CriticalSectionMutex<Cell<RtSnapshot>> =
    CriticalSectionMutex::new(Cell::new(RtSnapshot::INIT));

pub(super) fn merge_runtime_snapshot(r: rp_runtime::state::RtSnapshot) -> RtSnapshot {
    let mut s = read_snapshot();
    s.timestamp_us = r.timestamp_us;
    s.roll_rad = r.roll_rad;
    s.pitch_rad = r.pitch_rad;
    s.yaw_rad = r.yaw_rad;
    s.alt_m = r.alt_m;
    s.pressure_pa = r.pressure_pa;
    s.baro_temp_c = r.baro_temp_c;
    s.pos_ned = r.pos_ned;
    s.vel_ned = r.vel_ned;
    s.gyro_rad_s = r.gyro_rad_s;
    s.accel_mps2 = r.accel_mps2;
    s.imu2_gyro_rad_s = r.imu2_gyro_rad_s;
    s.imu2_accel_mps2 = r.imu2_accel_mps2;
    s.imu3_gyro_rad_s = r.imu3_gyro_rad_s;
    s.imu3_accel_mps2 = r.imu3_accel_mps2;
    s.gyro_bias_rad_s = r.gyro_bias_rad_s;
    s.mag_mgauss = r.mag_mgauss;
    s.temp_c = r.temp_c;
    s.prearm_mask = r.prearm_mask;
    s.cal_active = r.cal_active;
    s.target_att_wxyz = r.target_att_wxyz;
    s.target_thrust = r.target_thrust;
    s.home_valid = r.home_valid;
    s.home_lat_e7 = r.home_lat_e7;
    s.home_lon_e7 = r.home_lon_e7;
    s.home_alt_mm = r.home_alt_mm;
    s.loop_count = r.p1_loop_count;
    s.p2_loop_count = r.p2_loop_count;
    s.active_imu = r.active_imu;
    s.imu_healthy_mask = r.healthy_mask;
    s.baro_ok = r.baro_ok;
    s.mag_ok = r.mag_ok;
    s.imu_healthy = r.imu_healthy;
    s.armed = r.armed;
    s.safety_engaged = r.safety_engaged;
    s.motor_test_active = r.motor_test_active;
    s.dshot_rate_khz = r.dshot_rate_khz;
    s.mode = r.mode;
    s.vehicle_class = r.vehicle_class;
    s.fft_peak_hz = r.fft_peak_hz;
    s.notch_center_hz = r.notch_target_hz;
    s.vibe_mps2 = r.vibe_mps2;
    s.clip_count = r.vibe_clips;
    s.gps_fix_type = r.gps_fix_type;
    s.gps_sats = r.gps_sats;
    s.gps_lat_e7 = r.gps_lat_e7;
    s.gps_lon_e7 = r.gps_lon_e7;
    s.gps_alt_mm = r.gps_alt_mm;
    s.gps_pdop = r.gps_eph;
    s.gps_groundspeed_mps = r.gps_vel_cms as f32 * 0.01;
    s.rc_channels_us = r.rc_channels_us;
    s.rc_failsafe = r.rc_failsafe;
    s.max_jitter_us = r.p1_max_jitter_us;
    s.p1_max_cpu_us = r.p1_max_cpu_us;
    s.max_exec_us = r.p1_max_wall_us;
    s.p2_max_exec_us = r.p2_max_exec_us;
    s.pwm_us = r.pwm_us;
    s.boot_gyro_cal_done = r.boot_gyro_cal_done;
    s.on_ground = r.on_ground;
    s.ekf_variances = r.ekf_variances;
    s.ekf_baro_ok = r.baro_ok;
    s.ekf_gnss_ok = r.position_healthy;
    s.ekf_mag_ok = r.mag_ok;
    s
}

#[inline]
pub(super) fn publish_snapshot(snap: RtSnapshot) {
    RT_SNAPSHOT.lock(|c| c.set(snap));
}

#[inline]
pub fn read_snapshot() -> RtSnapshot {
    RT_SNAPSHOT.lock(|c| c.get())
}
