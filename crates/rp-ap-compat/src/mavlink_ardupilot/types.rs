//! ArduPilot 扩展消息结构体定义。

// RAW_IMU (msg 27, 26B base + 3B ext = 29B)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RawImu {
    pub time_usec: u64,
    pub acc_mg: [i16; 3],
    pub gyro_mrad_s: [i16; 3],
    pub mag_mgauss: [i16; 3],
    pub id: u8,
    pub temperature_cdegc: i16,
}

// LOCAL_POSITION_NED (msg 32, 28B) & NAV_CONTROLLER_OUTPUT (msg 62, 26B)
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LocalPositionNed {
    pub time_boot_ms: u32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub vx: f32,
    pub vy: f32,
    pub vz: f32,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct NavControllerOutput {
    pub nav_roll_deg: f32,
    pub nav_pitch_deg: f32,
    pub alt_error_m: f32,
    pub aspd_error_mps: f32,
    pub xtrack_error_m: f32,
    pub nav_bearing_deg: i16,
    pub target_bearing_deg: i16,
    pub wp_dist_m: u16,
}

// BATTERY_STATUS (msg 147, 36B base + 5B ext = 41B)
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MavBatteryStatus {
    pub current_consumed_mah: i32,
    pub energy_consumed_hj: i32,
    pub temperature_cdegc: i16,
    pub voltages_mv: [u16; 10],
    pub current_battery_ca: i16,
    pub id: u8,
    pub battery_function: u8,
    pub battery_type: u8,
    pub battery_remaining_pct: i8,
    pub time_remaining_s: i32,
    pub charge_state: u8,
}

impl Default for MavBatteryStatus {
    fn default() -> Self {
        Self {
            current_consumed_mah: -1,
            energy_consumed_hj: -1,
            temperature_cdegc: i16::MAX,
            voltages_mv: [u16::MAX; 10],
            current_battery_ca: -1,
            id: 0,
            battery_function: 1, // MAV_BATTERY_FUNCTION_ALL
            battery_type: 1,     // MAV_BATTERY_TYPE_LIPO
            battery_remaining_pct: -1,
            time_remaining_s: 0,
            charge_state: 1, // MAV_BATTERY_CHARGE_STATE_OK
        }
    }
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AhrsStatus {
    pub omega_ix: f32,
    pub omega_iy: f32,
    pub omega_iz: f32,
    pub accel_weight: f32,
    pub renorm_val: f32,
    pub error_rp: f32,
    pub error_yaw: f32,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Ahrs2Status {
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub altitude_m: f32,
    pub lat_e7: i32,
    pub lng_e7: i32,
}

// VIBRATION (241), HOME_POSITION (242), PROTOCOL_VERSION (300)
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct VibrationReport {
    pub time_usec: u64,
    pub vibration_mps2: [f32; 3],
    pub clipping: [u32; 3],
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MavHomePosition {
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_mm: i32,
    pub local_xyz: [f32; 3],
    pub q: [f32; 4],
    pub approach_xyz: [f32; 3],
}

// 入站 REQUEST_DATA_STREAM (66) & RC_CHANNELS_OVERRIDE (70)
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RequestDataStream {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub req_message_rate: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub req_stream_id: u8,
    pub start_stop: u8,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RcChannelsOverride {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub chan_raw: [u16; 8],
    pub target_system: u8,
    pub target_component: u8,
}

// v0.8 Mission Planner 全页面交互扩展：
//    SENSOR_OFFSETS (150), GPS_GLOBAL_ORIGIN (49) / SET_GPS_GLOBAL_ORIGIN (48),
//    ATTITUDE_TARGET (83), TIMESYNC (111), LOG_REQUEST_LIST/ENTRY/DATA/ERASE/END (117..122)
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct SensorOffsets {
    pub mag_declination_rad: f32,
    pub raw_press_pa: i32,
    pub raw_temp_cdeg: i32,
    pub gyro_cal: [f32; 3],
    pub accel_cal: [f32; 3],
    pub mag_ofs: [i16; 3],
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SetGpsGlobalOrigin {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_mm: i32,
    pub target_system: u8,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AttitudeTargetMsg {
    pub time_boot_ms: u32,
    pub q: [f32; 4],
    pub body_roll_rate: f32,
    pub body_pitch_rate: f32,
    pub body_yaw_rate: f32,
    pub thrust: f32,
    pub type_mask: u8,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TimesyncMsg {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub tc1: i64,
    pub ts1: i64,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogRequestList {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub start: u16,
    pub end: u16,
    pub target_system: u8,
    pub target_component: u8,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogEntryMsg {
    pub time_utc: u32,
    pub size: u32,
    pub id: u16,
    pub num_logs: u16,
    pub last_log_num: u16,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogRequestData {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub ofs: u32,
    pub count: u32,
    pub id: u16,
    pub target_system: u8,
    pub target_component: u8,
}
