//! Plain data packets passed between the flight loops, GCS router and board tasks.

use rp_bus::{BatteryStatus, ImuFiltered, RcInput};
use rp_control::AttitudeRateSetpoint;
use rp_estimator::{AccelCalResult, AccelFace};
use rp_flight_core::{FailsafeAction, MissionItem, MissionStore, MotorTestRequest};
use rp_math::{BodyFrd, Meters, Mps, Quat, RadPerSec, Vec3, WorldNed};
use rp_protocols::ubx::GnssFix;
use rp_vehicles::FlightMode;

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
    /// Per physical IMU decimated samples (index = IMU slot); `None` when that IMU
    /// delivered no sample during the decimation window. Each one drives its own EKF3 lane.
    pub imu_lanes: [Option<ImuFiltered>; 3],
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
    /// EKF3 lane whose state this anchor carries.
    pub active_ekf_lane: u8,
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
            active_ekf_lane: 0,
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
