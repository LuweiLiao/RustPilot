use rp_bus::{BatteryStatus, RcInput, TimestampUs};
use rp_control::AttitudeRateSetpoint;
use rp_estimator::{AccelCalResult, AccelFace, SensorCalibrationData};
use rp_flight_core::{FailsafeAction, MissionItem, MissionStore, MotorTestRequest};
use rp_math::{BodyFrd, Meters, Mps, Quat, RadPerSec, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_protocols::ubx::GnssFix;
use rp_vehicles::{FlightMode, VehicleClass};

#[derive(Copy, Clone, Debug, Default)]
pub struct ImuDecimPacket {
    pub timestamp_us: u64,
    pub avg_gyro: [f32; 3],
    pub avg_accel: [f32; 3],
    pub imu2_gyro: [f32; 3],
    pub imu2_accel: [f32; 3],
    pub imu3_gyro: [f32; 3],
    pub imu3_accel: [f32; 3],
    pub fft_sample_x: f32,
    pub dt_s: f32,
    pub imu_healthy: bool,
    pub active_imu: u8,
    pub healthy_mask: u8,
    pub temp_c: f32,
    pub vibe_rms: [f32; 3],
    pub clip_count: u32,
    pub baro_raw: Option<(u32, u32)>,
    pub spi1_mag_raw: Option<([f32; 3], [f32; 3])>,
    pub armed: bool,
    pub safety_engaged: bool,
    pub motor_test_active: bool,
    pub cal_active: bool,
    pub dshot_rate_khz: u16,
    pub pwm_us: [u16; 8],
    pub p1_loop_count: u32,
    pub p1_max_jitter_us: u32,
    pub p1_max_cpu_us: u32,
    pub p1_max_wall_us: u32,
    pub boot_gyro_cal_done: bool,
    pub on_ground: bool,
}
#[derive(Copy, Clone, Debug)]
pub struct EskfToP1Anchor {
    pub seq: u32,
    pub att_b2n: Quat<BodyFrd, WorldNed>,
    pub gyro_bias: Vec3<BodyFrd, RadPerSec>,
    pub pos_ned: Vec3<WorldNed, Meters>,
    pub vel_ned: Vec3<WorldNed, Mps>,
    pub attitude_healthy: bool,
    pub position_healthy: bool,
    pub setpoint: AttitudeRateSetpoint,
    pub failsafe_action: FailsafeAction,
    pub notch_target_hz: f32,
    pub baro_ok: bool,
    pub mag_ok: bool,
    pub mode: FlightMode,
}
impl EskfToP1Anchor {
    pub const fn initial() -> Self {
        Self {
            seq: 0,
            att_b2n: Quat::identity(),
            gyro_bias: Vec3::zero(),
            pos_ned: Vec3::zero(),
            vel_ned: Vec3::zero(),
            attitude_healthy: false,
            position_healthy: false,
            setpoint: AttitudeRateSetpoint::zero(),
            failsafe_action: FailsafeAction::None,
            notch_target_hz: 80.0,
            baro_ok: false,
            mag_ok: false,
            mode: FlightMode::Stabilize,
        }
    }
}
#[derive(Copy, Clone, Debug)]
pub struct RtSnapshot {
    pub timestamp_us: u64,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub alt_m: f32,
    pub pressure_pa: f32,
    pub baro_temp_c: f32,
    pub baro2_pressure_pa: f32,
    pub baro2_temp_c: f32,
    pub pos_ned: [f32; 3],
    pub vel_ned: [f32; 3],
    pub gyro_rad_s: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub imu2_gyro_rad_s: [f32; 3],
    pub imu2_accel_mps2: [f32; 3],
    pub imu2_ok: bool,
    pub imu3_gyro_rad_s: [f32; 3],
    pub imu3_accel_mps2: [f32; 3],
    pub imu3_ok: bool,
    pub gyro_bias_rad_s: [f32; 3],
    pub mag_mgauss: [i16; 3],
    pub temp_c: f32,
    pub prearm_mask: u8,
    pub cal_active: bool,
    pub attitude_healthy: bool,
    pub position_healthy: bool,
    pub imu_healthy: bool,
    pub baro_ok: bool,
    pub mag_ok: bool,
    pub ekf_ok: bool,
    pub armed: bool,
    pub safety_engaged: bool,
    pub mode: FlightMode,
    pub vehicle_class: VehicleClass,
    pub rc_failsafe: bool,
    pub rc_channels_us: [u16; 16],
    pub pwm_us: [u16; 8],
    pub active_imu: u8,
    pub healthy_mask: u8,
    pub motor_test_active: bool,
    pub dshot_rate_khz: u16,
    pub batt_voltage_v: f32,
    pub batt_current_a: f32,
    pub batt_remaining_pct: u8,
    pub batt_healthy: bool,
    pub gps_fix_type: u8,
    pub gps_sats: u8,
    pub gps_lat_e7: i32,
    pub gps_lon_e7: i32,
    pub gps_alt_mm: i32,
    pub gps_eph: f32,
    pub gps_epv: f32,
    pub gps_vel_cms: i16,
    pub gps_cog_cdeg: u16,
    pub gps_has_origin: bool,
    pub home_valid: bool,
    pub home_lat_e7: i32,
    pub home_lon_e7: i32,
    pub home_alt_mm: i32,
    pub target_att_wxyz: [f32; 4],
    pub target_att_q: [f32; 4],
    pub target_rates_rad_s: [f32; 3],
    pub target_thrust: f32,
    pub ekf_variances: [f32; 5],
    pub ekf_flags: u16,
    pub vibe_mps2: [f32; 3],
    pub vibe_clips: u32,
    pub p1_loop_count: u32,
    pub p1_max_jitter_us: u32,
    pub p1_max_cpu_us: u32,
    pub p1_max_wall_us: u32,
    pub p2_max_exec_us: u32,
    pub fft_peak_hz: f32,
    pub notch_target_hz: f32,
    pub wind_ne_mps: [f32; 2],
    pub terrain_height_m: f32,
    pub active_ekf_lane: u8,
    pub throttle_pct: u8,
    pub baro2_ok: bool,
    pub on_ground: bool,
    pub boot_gyro_cal_done: bool,
    pub p2_loop_count: u32,
}
impl Default for RtSnapshot {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rad: 0.0,
            alt_m: 0.0,
            pressure_pa: 101325.0,
            baro_temp_c: 25.0,
            baro2_pressure_pa: 101325.0,
            baro2_temp_c: 25.0,
            pos_ned: [0.0; 3],
            vel_ned: [0.0; 3],
            gyro_rad_s: [0.0; 3],
            accel_mps2: [0.0, 0.0, -9.80665],
            imu2_gyro_rad_s: [0.0; 3],
            imu2_accel_mps2: [0.0, 0.0, -9.80665],
            imu2_ok: false,
            imu3_gyro_rad_s: [0.0; 3],
            imu3_accel_mps2: [0.0, 0.0, -9.80665],
            imu3_ok: false,
            gyro_bias_rad_s: [0.0; 3],
            mag_mgauss: [0; 3],
            temp_c: 25.0,
            prearm_mask: 5,
            cal_active: false,
            attitude_healthy: false,
            position_healthy: false,
            imu_healthy: false,
            baro_ok: false,
            mag_ok: false,
            ekf_ok: false,
            armed: false,
            safety_engaged: false,
            mode: FlightMode::Stabilize,
            vehicle_class: VehicleClass::QuadCopter,
            rc_failsafe: true,
            rc_channels_us: [1500; 16],
            pwm_us: [1000; 8],
            active_imu: 0,
            healthy_mask: 0,
            motor_test_active: false,
            dshot_rate_khz: 0,
            batt_voltage_v: 0.0,
            batt_current_a: 0.0,
            batt_remaining_pct: 0,
            batt_healthy: false,
            gps_fix_type: 0,
            gps_sats: 0,
            gps_lat_e7: 0,
            gps_lon_e7: 0,
            gps_alt_mm: 0,
            gps_eph: 99.0,
            gps_epv: 99.0,
            gps_vel_cms: 0,
            gps_cog_cdeg: 0,
            gps_has_origin: false,
            home_valid: false,
            home_lat_e7: 0,
            home_lon_e7: 0,
            home_alt_mm: 0,
            target_att_wxyz: [1.0, 0.0, 0.0, 0.0],
            target_att_q: [1.0, 0.0, 0.0, 0.0],
            target_rates_rad_s: [0.0; 3],
            target_thrust: 0.0,
            ekf_variances: [1.0; 5],
            ekf_flags: 0,
            vibe_mps2: [0.0; 3],
            vibe_clips: 0,
            p1_loop_count: 0,
            p1_max_jitter_us: 0,
            p1_max_cpu_us: 0,
            p1_max_wall_us: 0,
            p2_max_exec_us: 0,
            fft_peak_hz: 0.0,
            notch_target_hz: 80.0,
            wind_ne_mps: [0.0; 2],
            terrain_height_m: 0.0,
            active_ekf_lane: 0,
            throttle_pct: 0,
            baro2_ok: false,
            on_ground: true,
            boot_gyro_cal_done: false,
            p2_loop_count: 0,
        }
    }
}
#[derive(Copy, Clone, Debug)]
pub struct RtControlInput {
    pub rc: RcInput,
    pub rc_channels_us: [u16; 16],
    pub battery: BatteryStatus,
    pub arm_request: bool,
    pub emergency_stop: bool,
}
impl Default for RtControlInput {
    fn default() -> Self {
        Self {
            rc: RcInput::default(),
            rc_channels_us: [1500; 16],
            battery: BatteryStatus::default(),
            arm_request: false,
            emergency_stop: false,
        }
    }
}
#[derive(Copy, Clone, Debug, Default)]
pub struct ExtMagSample {
    pub mag_ut: [f32; 3],
    pub mag_mgauss: [i16; 3],
    pub timestamp_us: u64,
}
#[derive(Copy, Clone, Debug, Default)]
pub struct GnssSnapshot {
    pub fix: GnssFix,
    pub local_ned: Option<[f32; 3]>,
}
#[derive(Copy, Clone, Debug)]
pub enum MissionSyncCmd {
    Clear,
    SetItem(MissionItem),
}
#[derive(Copy, Clone, Debug)]
pub enum CalCommand {
    Gyro,
    AccelStart,
    AccelFace(AccelFace),
    AccelSimple,
    BaroZero,
    Cancel,
}
#[derive(Copy, Clone, Debug)]
pub enum CalEvent {
    GyroDone([f32; 3]),
    AccelFacePrompt(AccelFace),
    AccelSolveFaces([[f32; 3]; 6]),
    AccelSimpleDone(AccelCalResult),
    StatusMsg(&'static str),
    Failed(&'static str),
}
#[derive(Copy, Clone, Debug)]
pub enum MotorTestCmd {
    Start(MotorTestRequest),
    Stop,
}
#[derive(Copy, Clone, Debug)]
pub struct Am32DirectionRequest {
    pub motor_mask: u8,
    pub reversed: bool,
}
#[derive(Copy, Clone, Debug)]
pub struct Am32DirectionJob {
    pub motor_mask: u8,
    pub command: u16,
    pub frames_left: u8,
    pub wait_ticks: u8,
}
#[derive(Copy, Clone, Debug)]
pub struct BlackboxSample {
    pub time_us: u64,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub vel_ned: [f32; 3],
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub vibe_mps2: [f32; 3],
    pub clip_count: u32,
    pub alt_m: f32,
    pub pressure_pa: f32,
    pub baro_temp_cdeg: i16,
    pub mag_mgauss: [i16; 3],
    pub active_imu: u8,
    pub pwm_us: [u16; 16],
}
#[derive(Copy, Clone, Debug)]
pub struct DiagRecord {
    pub uptime_s: u32,
    pub p1_loops: u32,
    pub p2_loops: u32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub alt_m: f32,
    pub pressure_hpa: f32,
    pub temp_c: f32,
    pub active_imu: u8,
    pub imu_mask: u8,
    pub p1_jit_us: u32,
    pub p1_cpu_us: u32,
    pub p1_wall_us: u32,
    pub p2_exec_us: u32,
    pub armed: bool,
    pub usb_connected: bool,
}
#[derive(Copy, Clone, Debug)]
pub struct GuidedAttitudeCommand {
    pub target_att: Quat<BodyFrd, WorldNed>,
    pub collective_thrust: f32,
    pub attitude_mode: rp_control::AttitudeControlMode,
}
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct PowerReadings {
    pub batt_voltage_v: f32,
    pub batt_current_a: f32,
    pub vdd_5v_v: f32,
    pub vdd_3v3_v: f32,
    pub vservo_v: f32,
    pub batt_healthy: bool,
    pub timestamp_us: u64,
}
impl PowerReadings {
    pub const fn zeroed() -> Self {
        Self {
            batt_voltage_v: 0.0,
            batt_current_a: 0.0,
            vdd_5v_v: 0.0,
            vdd_3v3_v: 0.0,
            vservo_v: 0.0,
            batt_healthy: false,
            timestamp_us: 0,
        }
    }
    pub fn to_battery_status(self, low: f32, full: f32) -> BatteryStatus {
        let pct = if !self.batt_healthy || full <= low {
            0
        } else {
            (((self.batt_voltage_v - low) / (full - low)).clamp(0.0, 1.0) * 100.0 + 0.5) as u8
        };
        BatteryStatus {
            timestamp: TimestampUs(self.timestamp_us),
            voltage_v: self.batt_voltage_v,
            current_a: self.batt_current_a,
            remaining_pct: pct,
            healthy: self.batt_healthy,
        }
    }
}
impl Default for PowerReadings {
    fn default() -> Self {
        Self::zeroed()
    }
}
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct PowerCalibration {
    pub volt_mult: f32,
    pub amp_per_volt: f32,
    pub amp_offset_v: f32,
}
impl PowerCalibration {
    pub const fn const_default() -> Self {
        Self {
            volt_mult: 18.0,
            amp_per_volt: 24.0,
            amp_offset_v: 0.0,
        }
    }
}
impl Default for PowerCalibration {
    fn default() -> Self {
        Self::const_default()
    }
}
pub const ADC_VREF_V: f32 = 3.3;
pub const ADC_MAX_COUNTS: f32 = 4095.0;
pub const VDD_5V_DIVIDER_SCALE: f32 = 2.0;
pub const VDD_3V3_DIVIDER_SCALE: f32 = 2.0;
pub const VSERVO_DIVIDER_SCALE: f32 = 3.0;
pub const LPF_ALPHA: f32 = 0.15;
pub const fn power_raw_to_volts(raw: u16, scale: f32) -> f32 {
    raw as f32 * ADC_VREF_V / ADC_MAX_COUNTS * scale
}
pub fn power_lpf_step(prev: f32, raw: f32) -> f32 {
    prev + (raw - prev) * LPF_ALPHA
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TonePattern {
    Startup,
    Arming,
    Disarm,
    CalSuccess,
    CalFail,
    SafetyToggle,
    FailsafeWarn,
}
pub type ToneNote = (u32, u64);
pub const fn tone_notes(p: TonePattern) -> &'static [ToneNote] {
    match p {
        TonePattern::Startup => &[
            (523, 80),
            (0, 20),
            (659, 80),
            (0, 20),
            (784, 80),
            (0, 20),
            (1047, 160),
            (0, 40),
            (784, 80),
            (0, 20),
            (1047, 240),
        ],
        TonePattern::Arming => &[(1976, 120), (0, 40), (2637, 420)],
        TonePattern::Disarm => &[(1568, 100), (0, 30), (1175, 100), (0, 30), (784, 220)],
        TonePattern::CalSuccess => &[(1047, 90), (0, 25), (1319, 90), (0, 25), (1568, 180)],
        TonePattern::CalFail => &[(440, 140), (0, 50), (330, 260)],
        TonePattern::SafetyToggle => &[(1760, 70), (0, 30), (2093, 110)],
        TonePattern::FailsafeWarn => &[
            (2400, 120),
            (0, 40),
            (1200, 120),
            (0, 40),
            (2400, 120),
            (0, 40),
            (1200, 180),
        ],
    }
}
#[derive(Copy, Clone, Debug, Default)]
pub struct BoardHwSummary {
    pub board_id: [u8; 16],
    pub hw_version: u8,
}
#[derive(Copy, Clone, Debug, Default)]
pub struct LogDownloadJob {
    pub active: bool,
    pub offset: u32,
    pub length: u32,
}
#[derive(Clone, Debug)]
pub struct GcsMissionState {
    pub store: MissionStore<64>,
    pub seq: u16,
}
pub const PREARM_BIT_ATTITUDE: u8 = 1;
pub const PREARM_BIT_BATTERY: u8 = 2;
pub const PREARM_BIT_RC_FAILSAFE: u8 = 4;
pub const PREARM_BIT_THROTTLE: u8 = 8;
pub const PREARM_BIT_SAFETY: u8 = 16;
pub const PREARM_BIT_ESTOP: u8 = 32;
pub fn prearm_reason_text(mask: u8) -> &'static str {
    if mask & PREARM_BIT_ATTITUDE != 0 {
        "ATTITUDE"
    } else if mask & PREARM_BIT_BATTERY != 0 {
        "BATTERY"
    } else if mask & PREARM_BIT_RC_FAILSAFE != 0 {
        "RC FAILSAFE"
    } else if mask & PREARM_BIT_THROTTLE != 0 {
        "THROTTLE"
    } else if mask & PREARM_BIT_SAFETY != 0 {
        "SAFETY"
    } else if mask & PREARM_BIT_ESTOP != 0 {
        "ESTOP"
    } else {
        "OK"
    }
}
pub fn flight_mode_short_name(m: FlightMode) -> &'static str {
    match m {
        FlightMode::Stabilize => "STABILIZE",
        FlightMode::Acro => "ACRO",
        FlightMode::AltHold => "ALTHOLD",
        FlightMode::Loiter => "LOITER",
        FlightMode::Auto => "AUTO",
        FlightMode::Rtl => "RTL",
        FlightMode::Land => "LAND",
        FlightMode::Manual => "MANUAL",
        _ => "MODE",
    }
}
pub fn mode_change_banner(m: FlightMode) -> &'static str {
    flight_mode_short_name(m)
}
pub fn frame_class_banner(c: u8) -> &'static str {
    match c {
        0 => "QUAD",
        1 => "HEX",
        2 => "OCTA",
        _ => "FRAME",
    }
}
pub fn face_prompt_text(f: AccelFace) -> &'static str {
    match f {
        AccelFace::Level => "LEVEL",
        AccelFace::Left => "LEFT",
        AccelFace::Right => "RIGHT",
        AccelFace::NoseDown => "NOSE DOWN",
        AccelFace::NoseUp => "NOSE UP",
        AccelFace::Back => "BACK",
    }
}
pub fn heartbeat_sys_state(armed: bool, failsafe: bool) -> u8 {
    if failsafe {
        5
    } else if armed {
        4
    } else {
        3
    }
}
pub fn cal_data_from_params(p: &CoreParams) -> SensorCalibrationData {
    SensorCalibrationData {
        gyro_offset_rad_s: [p.ins_gyroffs_x, p.ins_gyroffs_y, p.ins_gyroffs_z],
        accel_offset_mps2: [p.ins_accoffs_x, p.ins_accoffs_y, p.ins_accoffs_z],
        accel_scale: [p.ins_accscal_x, p.ins_accscal_y, p.ins_accscal_z],
        mag_offset_mgauss: [p.compass_ofs_x, p.compass_ofs_y, p.compass_ofs_z],
        mag_diag: [p.compass_dia_x, p.compass_dia_y, p.compass_dia_z],
    }
}
