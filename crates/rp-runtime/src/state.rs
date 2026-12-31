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
        let pct = if !self.batt_healthy || !low.is_finite() || !full.is_finite() || full <= low {
            0
        } else {
            let voltage = if self.batt_voltage_v.is_finite() {
                self.batt_voltage_v
            } else {
                low
            };
            (((voltage - low) / (full - low)).clamp(0.0, 1.0) * 100.0 + 0.5) as u8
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
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct BoardHwSummary {
    pub uid_words: (u32, u32, u32),
    pub icm42688_ok: bool,
    pub icm20689_1_ok: bool,
    pub icm20689_2_ok: bool,
    pub baro1_ok: bool,
    pub baro2_ok: bool,
    pub rm3100_spi1_ok: bool,
    pub rm3100_spi2_ok: bool,
    pub i2c_mag_kind: u8,
    pub fram_ok: bool,
}

impl BoardHwSummary {
    pub const fn to_telemetry_board_info(
        self,
        fw_banner: &'static str,
        platform_banner: &'static str,
        board_name: &'static str,
        sd_card_ok: bool,
        renode_sim: bool,
    ) -> rp_ap_compat::telemetry::TelemetryBoardInfo {
        rp_ap_compat::telemetry::TelemetryBoardInfo {
            fw_banner,
            platform_banner,
            board_name,
            uid_words: self.uid_words,
            icm42688_ok: self.icm42688_ok,
            icm20689_1_ok: self.icm20689_1_ok,
            icm20689_2_ok: self.icm20689_2_ok,
            baro1_ok: self.baro1_ok,
            baro2_ok: self.baro2_ok,
            rm3100_spi1_ok: self.rm3100_spi1_ok,
            rm3100_spi2_ok: self.rm3100_spi2_ok,
            i2c_mag_kind: self.i2c_mag_kind,
            fram_ok: self.fram_ok,
            sd_card_ok,
            renode_sim,
        }
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogDownloadJob {
    pub active: bool,
    pub id: u16,
    pub next_ofs: u32,
    pub end_ofs: u32,
}

#[derive(Clone, Debug)]
pub struct GcsMissionState {
    pub store: MissionStore<64>,
    pub upload_active: bool,
    pub upload_expected: u16,
    pub upload_next_seq: u16,
}

impl GcsMissionState {
    pub fn new() -> Self {
        Self {
            store: MissionStore::new(),
            upload_active: false,
            upload_expected: 0,
            upload_next_seq: 0,
        }
    }
}

impl Default for GcsMissionState {
    fn default() -> Self {
        Self::new()
    }
}

pub const PREARM_BIT_ATTITUDE: u8 = 1 << 0;
pub const PREARM_BIT_BATTERY: u8 = 1 << 1;
pub const PREARM_BIT_RC_FAILSAFE: u8 = 1 << 2;
pub const PREARM_BIT_THROTTLE: u8 = 1 << 3;
pub const PREARM_BIT_SAFETY: u8 = 1 << 4;
pub const PREARM_BIT_ESTOP: u8 = 1 << 5;

pub const fn prearm_reason_text(mask: u8) -> &'static str {
    if (mask & PREARM_BIT_SAFETY) != 0 {
        "PreArm: Hardware safety switch"
    } else if (mask & PREARM_BIT_ESTOP) != 0 {
        "PreArm: Emergency stop active"
    } else if (mask & PREARM_BIT_ATTITUDE) != 0 {
        "PreArm: AHRS not healthy"
    } else if (mask & PREARM_BIT_RC_FAILSAFE) != 0 {
        "PreArm: RC not found"
    } else if (mask & PREARM_BIT_THROTTLE) != 0 {
        "PreArm: Throttle not low"
    } else if (mask & PREARM_BIT_BATTERY) != 0 {
        "PreArm: Battery 1 below minimum arming voltage"
    } else {
        "PreArm: Check failed"
    }
}

pub const fn flight_mode_short_name(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Manual => "MANUAL",
        FlightMode::Acro => "ACRO",
        FlightMode::Stabilize => "STABILIZE",
        FlightMode::AltHold => "ALTHOLD",
        FlightMode::Loiter => "LOITER",
        FlightMode::Guided => "GUIDED",
        FlightMode::Auto => "AUTO",
        FlightMode::Rtl => "RTL",
        FlightMode::Land => "LAND",
        FlightMode::Fbwa => "FBWA",
        FlightMode::Cruise => "CRUISE",
        FlightMode::QStabilize => "QSTAB",
        FlightMode::QHover => "QHOVER",
        FlightMode::QLoiter => "QLOITER",
        FlightMode::QRtl => "QRTL",
        FlightMode::Circle => "CIRCLE",
        FlightMode::Drift => "DRIFT",
        FlightMode::Sport => "SPORT",
        FlightMode::AutoTune => "AUTOTUNE",
        FlightMode::PosHold => "POSHOLD",
        FlightMode::Brake => "BRAKE",
        FlightMode::Throw => "THROW",
        FlightMode::GuidedNoGps => "GUIDED_NOGPS",
        FlightMode::SmartRtl => "SMART_RTL",
        FlightMode::FlowHold => "FLOWHOLD",
        FlightMode::Follow => "FOLLOW",
        FlightMode::ZigZag => "ZIGZAG",
        FlightMode::SystemId => "SYSTEMID",
        FlightMode::Autorotate => "AUTOROTATE",
        FlightMode::Turtle => "TURTLE",
    }
}

pub const fn mode_change_banner(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Manual => "Flight mode: MANUAL",
        FlightMode::Acro => "Flight mode: ACRO",
        FlightMode::Stabilize => "Flight mode: STABILIZE",
        FlightMode::AltHold => "Flight mode: ALTHOLD",
        FlightMode::Loiter => "Flight mode: LOITER",
        FlightMode::Guided => "Flight mode: GUIDED",
        FlightMode::Auto => "Flight mode: AUTO",
        FlightMode::Rtl => "Flight mode: RTL",
        FlightMode::Land => "Flight mode: LAND",
        FlightMode::Fbwa => "Flight mode: FBWA",
        FlightMode::Cruise => "Flight mode: CRUISE",
        FlightMode::QStabilize => "Flight mode: QSTABILIZE",
        FlightMode::QHover => "Flight mode: QHOVER",
        FlightMode::QLoiter => "Flight mode: QLOITER",
        FlightMode::QRtl => "Flight mode: QRTL",
        FlightMode::Circle => "Flight mode: CIRCLE",
        FlightMode::Drift => "Flight mode: DRIFT",
        FlightMode::Sport => "Flight mode: SPORT",
        FlightMode::AutoTune => "Flight mode: AUTOTUNE",
        FlightMode::PosHold => "Flight mode: POSHOLD",
        FlightMode::Brake => "Flight mode: BRAKE",
        FlightMode::Throw => "Flight mode: THROW",
        FlightMode::GuidedNoGps => "Flight mode: GUIDED_NOGPS",
        FlightMode::SmartRtl => "Flight mode: SMART_RTL",
        FlightMode::FlowHold => "Flight mode: FLOWHOLD",
        FlightMode::Follow => "Flight mode: FOLLOW",
        FlightMode::ZigZag => "Flight mode: ZIGZAG",
        FlightMode::SystemId => "Flight mode: SYSTEMID",
        FlightMode::Autorotate => "Flight mode: AUTOROTATE",
        FlightMode::Turtle => "Flight mode: TURTLE",
    }
}

pub const fn frame_class_banner(frame_class: u8) -> &'static str {
    rp_ap_compat::telemetry::frame_class_banner(frame_class)
}

pub const fn face_prompt_text(face: AccelFace) -> &'static str {
    match face {
        AccelFace::Level => "Place vehicle LEVEL and press any key",
        AccelFace::Left => "Place vehicle on its LEFT side and press any key",
        AccelFace::Right => "Place vehicle on its RIGHT side and press any key",
        AccelFace::NoseDown => "Place vehicle NOSE DOWN and press any key",
        AccelFace::NoseUp => "Place vehicle NOSE UP and press any key",
        AccelFace::Back => "Place vehicle on its BACK and press any key",
    }
}

pub const fn heartbeat_sys_state(armed: bool, prearm_ok: bool, cal_active: bool) -> u8 {
    rp_ap_compat::telemetry::heartbeat_sys_state(armed, prearm_ok, cal_active)
}

impl RtSnapshot {
    pub fn to_telemetry_input(
        &self,
        power: &PowerReadings,
        usb_connected: bool,
        rc_rssi: u8,
        cpu_load_permille: u16,
        free_mem_bytes: u32,
    ) -> rp_ap_compat::telemetry::TelemetrySnapshotInput {
        let mut pwm16 = [1000u16; 16];
        pwm16[..8].copy_from_slice(&self.pwm_us);
        rp_ap_compat::telemetry::TelemetrySnapshotInput {
            timestamp_us: self.timestamp_us,
            roll_rad: self.roll_rad,
            pitch_rad: self.pitch_rad,
            yaw_rad: self.yaw_rad,
            alt_m: self.alt_m,
            pos_ned: self.pos_ned,
            vel_ned: self.vel_ned,
            pressure_pa: self.pressure_pa,
            baro_temp_c: self.baro_temp_c,
            baro2_pressure_pa: self.baro2_ok.then_some(self.baro2_pressure_pa),
            baro2_temp_c: self.baro2_temp_c,
            gyro_rad_s: self.gyro_rad_s,
            accel_mps2: self.accel_mps2,
            temp_c: self.temp_c,
            imu2_gyro_rad_s: self.imu2_gyro_rad_s,
            imu2_accel_mps2: self.imu2_accel_mps2,
            imu2_ok: self.imu2_ok,
            imu3_gyro_rad_s: self.imu3_gyro_rad_s,
            imu3_accel_mps2: self.imu3_accel_mps2,
            imu3_ok: self.imu3_ok,
            mag_mgauss: self.mag_mgauss,
            mag_ok: self.mag_ok,
            pwm_us: pwm16,
            rc_channels_us: self.rc_channels_us,
            rc_rssi,
            rc_failsafe: self.rc_failsafe,
            armed: self.armed,
            safety_engaged: self.safety_engaged,
            prearm_mask: self.prearm_mask,
            cal_active: self.cal_active,
            imu_healthy: self.imu_healthy,
            attitude_healthy: self.attitude_healthy,
            position_healthy: self.position_healthy,
            baro_ok: self.baro_ok,
            ekf_ok: self.ekf_ok,
            vehicle_class: self.vehicle_class,
            mode: self.mode,
            batt_voltage_v: self.batt_voltage_v,
            batt_current_a: self.batt_current_a,
            batt_remaining_pct: if self.batt_healthy {
                self.batt_remaining_pct as i8
            } else {
                -1
            },
            batt_healthy: self.batt_healthy,
            vdd_5v_v: power.vdd_5v_v,
            vservo_v: power.vservo_v,
            usb_connected,
            gps_fix_type: self.gps_fix_type,
            gps_sats: self.gps_sats,
            gps_lat_e7: self.gps_lat_e7,
            gps_lon_e7: self.gps_lon_e7,
            gps_alt_mm: self.gps_alt_mm,
            gps_eph: (self.gps_eph * 100.0).clamp(0.0, u16::MAX as f32) as u16,
            gps_epv: (self.gps_epv * 100.0).clamp(0.0, u16::MAX as f32) as u16,
            gps_vel_cms: self.gps_vel_cms.max(0) as u16,
            gps_cog_cdeg: self.gps_cog_cdeg,
            gps_has_origin: self.gps_has_origin,
            home_lat_e7: self.home_lat_e7,
            home_lon_e7: self.home_lon_e7,
            home_alt_mm: self.home_alt_mm,
            home_valid: self.home_valid,
            target_att_q: self.target_att_q,
            target_rates_rad_s: self.target_rates_rad_s,
            target_thrust: self.target_thrust,
            ekf_variances: self.ekf_variances,
            ekf_flags: self.ekf_flags,
            vibe_mps2: self.vibe_mps2,
            vibe_clips: [self.vibe_clips, 0, 0],
            cpu_load_permille,
            free_mem_bytes,
            throttle_pct: self.throttle_pct as u16,
        }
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
