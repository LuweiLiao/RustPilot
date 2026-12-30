#![forbid(unsafe_code)]

//! ArduPilot 全功能同款 SITL 飞控仿真引擎（TCP `5760` + UDP `14550` + ArduPilot JSON `9002`）。
//!
//! 直接复用与真实 CUAV X7+ (STM32H743) 固件完全一致的 `no_std` 飞控核心：
//! - 15 态稀疏对称 Joseph `EskfCore`（融合 500 Hz IMU + 50 Hz 气压 + 50 Hz 磁罗盘 + 10 Hz GNSS）
//! - `FlightModeManager`（全模式 `Stabilize`/`Acro`/`AltHold`/`Loiter`/`Guided`/`Auto`/`RTL`/`Land`/固定翼/VTOL）
//! - `CascadedPidController` + `DynamicAllocator`（11 种载具）+ Type-State `SafetyOutputStage`
//! - 全量 248 项 ArduPilot 标准参数（含 24-bit `BUS_TYPE_SITL=4` HWID）
//! - 全量 38 种 ArduPilot MAVLink v2 遥测/握手消息 + MAVLink v1 (`0xFE`) 入站兼容
//! - `BlackboxStore<65536>`（DataFlash `.bin` + 经典 `LOG_REQUEST_LIST/DATA` + MAVFTP）
//! - 可插拔物理后端：内置 6-DOF 刚体模型 或 外部 **ArduPilot JSON UDP `9002`**（兼容 Gazebo / Simulink / 独立物理服务）

use std::collections::VecDeque;
use std::io;

use rp_ap_compat::mavftp::MavFtpServer;
use rp_ap_compat::mavlink_ardupilot::{
    encode_ahrs, encode_ahrs2, encode_attitude_target, encode_battery_status,
    encode_gps_global_origin, encode_home_position, encode_hwstatus, encode_local_position_ned,
    encode_log_data, encode_log_entry, encode_meminfo, encode_nav_controller_output,
    encode_protocol_version, encode_raw_imu, encode_scaled_imu2, encode_scaled_imu3,
    encode_scaled_pressure2, encode_sensor_offsets, encode_system_time, encode_timesync,
    encode_vibration, Ahrs2Status, AhrsStatus, AttitudeTargetMsg, LocalPositionNed, LogEntryMsg,
    MavBatteryStatus, MavHomePosition, NavControllerOutput, RawImu, SensorOffsets, VibrationReport,
    MAVLINK_V1_STX, MAV_CMD_DO_CHANGE_SPEED, MAV_CMD_DO_SEND_BANNER, MAV_CMD_DO_SET_HOME,
    MAV_CMD_DO_SET_SERVO, MAV_CMD_MISSION_START, MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH,
    MAV_CMD_NAV_TAKEOFF, MAV_CMD_PREFLIGHT_STORAGE, MAV_CMD_SET_MESSAGE_INTERVAL,
    MSG_ID_ATTITUDE_TARGET, MSG_ID_GPS_GLOBAL_ORIGIN, MSG_ID_HOME_POSITION,
    MSG_ID_PROTOCOL_VERSION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::mavlink_ext::{
    encode_command_ack_targeted, encode_command_long, encode_scaled_imu, encode_scaled_pressure,
    encode_servo_output_raw, encode_statustext, encode_sys_status, ParsedCommandLong, ScaledImu,
    SysStatus, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_RESULT_UNSUPPORTED, MAV_SEVERITY_ERROR,
    MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE, MAV_SEVERITY_WARNING, MAV_SYS_STATUS_PREARM_CHECK,
    MAV_SYS_STATUS_SENSOR_3D_ACCEL, MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_AHRS,
    MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_BATTERY, MAV_SYS_STATUS_SENSOR_GPS, MAV_SYS_STATUS_SENSOR_LOGGING,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS, MAV_SYS_STATUS_SENSOR_RC_RECEIVER,
    MAV_SYS_STATUS_SENSOR_YAW_POSITION, MSG_ID_STATUSTEXT,
};
use rp_ap_compat::mavlink_gcs::{
    decode_gcs_mavlink_v2, encode_autopilot_version, encode_ekf_status_report,
    encode_global_position_int, encode_gps_raw_int, encode_mag_cal_progress, encode_mag_cal_report,
    encode_mission_ack, encode_mission_count, encode_mission_current, encode_mission_item_int,
    encode_mission_request_int, encode_power_status, encode_rc_channels, encode_vfr_hud,
    parse_v04_command, AutopilotVersion, EkfStatusReport, GcsInboundFrame, GlobalPositionInt,
    GpsRawInt, MagCalProgress, MagCalReport, MissionItemInt, PowerStatus, RcChannels, V04Command,
    VfrHud, EKF_ATTITUDE, EKF_POS_HORIZ_ABS, EKF_POS_VERT_ABS, EKF_VELOCITY_HORIZ,
    EKF_VELOCITY_VERT, GPS_FIX_TYPE_3D_FIX, MAG_CAL_SUCCESS, MAV_CMD_ACCELCAL_VEHICLE_POS,
    MAV_MISSION_ACCEPTED, MAV_MISSION_INVALID_SEQUENCE, MAV_MISSION_NO_SPACE,
    MAV_MISSION_TYPE_MISSION, MAV_POWER_STATUS_BRICK_VALID, MAV_POWER_STATUS_SERVO_VALID,
    MAV_POWER_STATUS_USB_CONNECTED, MSG_ID_AUTOPILOT_VERSION,
};
use rp_ap_compat::{decode_common_inbound, CommonInbound};
use rp_ap_compat::{decode_service_inbound, ServiceInbound};
use rp_ap_compat::{
    encode_attitude, encode_heartbeat_with_state, encode_param_value, encode_param_value_raw,
    DF_EV_ARMED, DF_EV_DISARMED, MAVLINK_V2_STX, MAV_STATE_ACTIVE, MAV_STATE_CALIBRATING,
    MAV_STATE_STANDBY,
};
use rp_bus::{BatteryStatus, FlightBus, ImuSample, RcInput, TimestampUs};
use rp_control::{
    apply_multicopter_idle_scaling, ActuatorFeedback, AllocationStatus, AttitudeRateSetpoint,
    CascadedPidController, ControlAllocator, DynamicAllocator, InnerLoopController,
};
use rp_estimator::{AccelFace, EskfConfig, EskfCore, ImuFrontend};
use rp_flight_core::{
    Armed, CameraTriggerScheduler, Disarmed, FailsafeAction, FailsafeArbiter, FlightModeManager,
    LandingTargetObservation, MissionItem, MotorTestController, MotorTestRequest,
    MotorTestThrottleType, SafetyOutputStage, TrafficTarget, MAV_CMD_NAV_WAYPOINT,
};
use rp_logger::BlackboxStore;
use rp_math::{clamp_f32, BodyFrd, EulerRpy, Meters, Mps, Quat, Vec3, WorldNed};
use rp_params::{devid, CoreParams, ExtendedParams};
use rp_vehicles::{from_ardupilot_custom_mode, to_ardupilot_custom_mode, FlightMode, VehicleClass};

use crate::json_backend::{fdm_to_imu_sample, JsonFdmState, JsonPhysicsClient};
use crate::RigidBodyPlant;

const MAV_CMD_DO_SET_MODE: u16 = 176;
const MAV_CMD_DO_REPOSITION: u16 = 192;
const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;
const EARTH_RADIUS_M: f64 = 6_378_137.0;
const SITL_STEP_HZ: u16 = 500;
const SITL_DT_US: u64 = 2_000;
const SITL_DT_S: f32 = 0.002;

/// Home 地理坐标原点（与 ArduPilot `--home lat,lon,alt,hdg` 完全一致）
#[derive(Copy, Clone, Debug)]
pub struct SitlHome {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f32,
    pub heading_deg: f32,
}

impl Default for SitlHome {
    fn default() -> Self {
        Self {
            lat_deg: 31.2304,
            lon_deg: 121.4737,
            alt_m: 10.0,
            heading_deg: 0.0,
        }
    }
}

impl SitlHome {
    /// 解析 `lat,lon,alt,hdg` 字符串
    pub fn parse(spec: &str) -> Option<Self> {
        let mut it = spec.split(',');
        let lat_deg: f64 = it.next()?.trim().parse().ok()?;
        let lon_deg: f64 = it.next()?.trim().parse().ok()?;
        let alt_m: f32 = it.next()?.trim().parse().ok()?;
        let heading_deg: f32 = it.next().and_then(|s| s.trim().parse().ok()).unwrap_or(0.0);
        if lat_deg.is_finite()
            && lon_deg.is_finite()
            && alt_m.is_finite()
            && heading_deg.is_finite()
        {
            Some(Self {
                lat_deg,
                lon_deg,
                alt_m,
                heading_deg,
            })
        } else {
            None
        }
    }

    pub fn lat_e7(&self) -> i32 {
        (self.lat_deg * 1e7).round() as i32
    }

    pub fn lon_e7(&self) -> i32 {
        (self.lon_deg * 1e7).round() as i32
    }

    pub fn alt_mm(&self) -> i32 {
        (self.alt_m * 1000.0).round() as i32
    }

    /// 局部 NED（米）转 WGS84 `(lat_e7, lon_e7, alt_amsl_mm)`
    pub fn ned_to_geo(&self, pos_ned: [f32; 3]) -> (i32, i32, i32) {
        let lat_rad = self.lat_deg.to_radians();
        let d_lat_deg = (pos_ned[0] as f64 / EARTH_RADIUS_M).to_degrees();
        let cos_lat = lat_rad.cos().abs().max(1e-4);
        let d_lon_deg = (pos_ned[1] as f64 / (EARTH_RADIUS_M * cos_lat)).to_degrees();
        let lat_e7 = ((self.lat_deg + d_lat_deg) * 1e7).round() as i32;
        let lon_e7 = ((self.lon_deg + d_lon_deg) * 1e7).round() as i32;
        let alt_amsl_mm = ((self.alt_m - pos_ned[2]) * 1000.0).round() as i32;
        (lat_e7, lon_e7, alt_amsl_mm)
    }

    /// WGS84 `(lat_deg, lon_deg, rel_alt_m)` 转局部 NED（米）
    pub fn geo_to_ned(&self, lat_deg: f64, lon_deg: f64, rel_alt_m: f32) -> [f32; 3] {
        let lat_rad = self.lat_deg.to_radians();
        let north = ((lat_deg - self.lat_deg).to_radians() * EARTH_RADIUS_M) as f32;
        let east = ((lon_deg - self.lon_deg).to_radians() * EARTH_RADIUS_M * lat_rad.cos()) as f32;
        [north, east, -rel_alt_m]
    }
}

/// 可插拔 6-DOF 物理后端（内置确定性刚体 或 外部 ArduPilot JSON UDP `9002`）
#[derive(Debug)]
pub enum PhysicsBackend {
    Internal(RigidBodyPlant),
    ExternalJson(Box<JsonPhysicsClient>),
}

impl PhysicsBackend {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Internal(_) => "internal-6dof",
            Self::ExternalJson(_) => "ardupilot-json-9002",
        }
    }
}

#[derive(Copy, Clone, Debug, Default)]
struct LogDownloadJob {
    active: bool,
    id: u16,
    next_ofs: u32,
    end_ofs: u32,
}

/// MAVLink v1 (`0xFE`) + v2 (`0xFD`) 流式拆帧器（用于 TCP 5760 字节流与 UDP 报文）
#[derive(Clone, Debug)]
pub struct MavStreamParser {
    buf: Vec<u8>,
}

impl Default for MavStreamParser {
    fn default() -> Self {
        Self::new()
    }
}

impl MavStreamParser {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(512),
        }
    }

    /// 喂入任意长度字节流，返回所有解析出的合法 MAVLink 原始完整帧
    pub fn push_bytes(&mut self, bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        for &b in bytes {
            if self.buf.is_empty() && b != MAVLINK_V2_STX && b != MAVLINK_V1_STX {
                continue;
            }
            if self.buf.len() >= 296 {
                self.resync(1);
            }
            self.buf.push(b);

            loop {
                if self.buf.len() < 3 {
                    break;
                }
                let expect = if self.buf[0] == MAVLINK_V2_STX {
                    if (self.buf[2] & !0x01) != 0 {
                        self.resync(1);
                        continue;
                    }
                    let sig_len = if (self.buf[2] & 0x01) != 0 { 13 } else { 0 };
                    12 + (self.buf[1] as usize) + sig_len
                } else if self.buf[0] == MAVLINK_V1_STX {
                    8 + (self.buf[1] as usize)
                } else {
                    self.resync(1);
                    continue;
                };
                if expect > 296 {
                    self.resync(1);
                    continue;
                }
                if self.buf.len() < expect {
                    break;
                }
                let frame = self.buf[..expect].to_vec();
                if decode_gcs_mavlink_v2(&frame).is_some() {
                    out.push(frame);
                    self.resync(expect);
                } else {
                    self.resync(1);
                }
            }
        }
        out
    }

    fn resync(&mut self, skip: usize) {
        let start = skip.min(self.buf.len());
        if let Some(rel) = self.buf[start..]
            .iter()
            .position(|&x| x == MAVLINK_V2_STX || x == MAVLINK_V1_STX)
        {
            let pos = start + rel;
            self.buf.drain(..pos);
        } else {
            self.buf.clear();
        }
    }
}

/// 完整 ArduPilot 对齐 SITL 飞控实例（500 Hz 锁步 + MAVLink + DataFlash/MAVFTP）。
#[derive(Debug)]
pub struct ArduSitl {
    pub vehicle: VehicleClass,
    pub home: SitlHome,
    pub params: CoreParams,
    /// Mission Planner 兼容的扩展参数目录。核心 248 项仍保留强类型热路径字段。
    pub extended_params: ExtendedParams,
    pub bus: FlightBus,
    pub backend: PhysicsBackend,

    pub imu_front: ImuFrontend,
    pub eskf: EskfCore,
    pub mode_mgr: FlightModeManager,
    pub failsafe: FailsafeArbiter,
    pub controller: CascadedPidController,
    pub allocator: DynamicAllocator,
    pub motor_test: MotorTestController,
    pub blackbox: BlackboxStore<65536>,
    pub mavftp: MavFtpServer<4>,
    pub camera: CameraTriggerScheduler,

    armed_stage: Option<SafetyOutputStage<Armed>>,
    disarmed_stage: Option<SafetyOutputStage<Disarmed>>,
    prev_sat: AllocationStatus,
    last_target: AttitudeRateSetpoint,

    pub sim_time_us: u64,
    pub step_count: u64,
    truth_pos_ned: [f32; 3],
    truth_vel_ned: [f32; 3],
    truth_att_rpy: [f32; 3],
    baro_press_pa: f32,
    mag_mgauss: [i16; 3],
    rc_channels_us: [u16; 16],
    aux_servo_override: [Option<u16>; 8],

    // 任务上传状态
    upload_active: bool,
    upload_expected: u16,
    upload_next_seq: u16,

    // 校准状态
    cal_active: bool,
    pending_accel_face: u8,

    // 经典 MAVLink 日志下载状态
    log_dl: LogDownloadJob,

    // MAVLink 序列号、周期计数与待发帧队列
    tx_seq: u8,
    telem_tick: u32,
    banner_sent: bool,
    ekf_announced: bool,
    outbound: VecDeque<Vec<u8>>,
}

impl ArduSitl {
    pub fn new(frame_class: u8, home: SitlHome, backend: PhysicsBackend) -> Self {
        let mut params = CoreParams::default();
        params.frame_class = frame_class;
        params.brd_type = devid::AP_HW_CUAV_X7_PRO;
        params.brd_serial_num = 0x5171_0001;
        params.stat_bootcnt = 1;
        params.sysid_thismav = 1;
        params.brd_safety_deflt = false;
        // 填充 ArduPilot 标准 24-bit SITL HWID（BUS_TYPE_SITL = 4）
        params.ins_acc_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 0, devid::DEVTYPE_INS_ICM42688);
        params.ins_gyr_id = params.ins_acc_id;
        params.ins_acc2_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 1, devid::DEVTYPE_INS_ICM20689);
        params.ins_gyr2_id = params.ins_acc2_id;
        params.ins_acc3_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 2, devid::DEVTYPE_INS_ICM20689);
        params.ins_gyr3_id = params.ins_acc3_id;
        params.baro1_devid =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 0, devid::DEVTYPE_BARO_MS5611);
        params.baro2_devid =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 1, devid::DEVTYPE_BARO_MS5611);
        params.compass_dev_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 0, devid::DEVTYPE_RM3100);
        params.compass_prio1_id = params.compass_dev_id;
        params.log_backend_type = 1;

        let vehicle = VehicleClass::from_frame_class(frame_class);
        let allocator = DynamicAllocator::from_frame_class(frame_class);
        let mut eskf = EskfCore::new(EskfConfig::default());
        let init_yaw = home.heading_deg.to_radians();
        eskf.set_initial_euler(EulerRpy {
            roll: 0.0,
            pitch: 0.0,
            yaw: init_yaw,
        });
        eskf.set_initial_pos_vel(Vec3::zero(), Vec3::zero());
        // 初始立即融合一次地面气压与 GNSS，使 EKF 开机即具备位置健康态（与 ArduPilot SITL 一致）
        let _ = eskf.fuse_baro(0.0, 0.25);
        let _ = eskf.fuse_gnss_pos_vel(Vec3::zero(), Vec3::zero(), 0.5, 0.2);

        let mut mode_mgr = FlightModeManager::new(FlightMode::Stabilize);
        mode_mgr.rtl_altitude_m = params.rtl_alt_m;
        mode_mgr.land_descent_mps = params.land_speed_mps;
        mode_mgr.set_home(rp_flight_core::HomePosition {
            lat_1e7: home.lat_e7(),
            lon_1e7: home.lon_e7(),
            alt_m: home.alt_m,
            ned_origin: [0.0; 3],
            valid: true,
        });

        let mut blackbox: BlackboxStore<65536> = BlackboxStore::new();
        blackbox.set_board_info(
            "RustPilot SITL v1.0.0 (Euler-Free SO3/SE3)\nBoard: CUAV-X7Plus-SITL (248 Params)\nLogFormat: ArduPilot DataFlash .bin\n",
        );
        blackbox.write_boot_header(&params, "RustPilot SITL v1.0.0 Boot");

        let mut rc_channels_us = [1500u16; 16];
        rc_channels_us[2] = 1000; // 油门最低，安全可解锁

        let bus = FlightBus {
            battery: BatteryStatus {
                timestamp: TimestampUs(0),
                voltage_v: 24.6,
                current_a: 0.8,
                remaining_pct: 98,
                healthy: true,
            },
            rc: RcInput {
                timestamp: TimestampUs(0),
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
                aux: [0.0; 12],
                failsafe: false,
                link_quality: 100,
            },
            state: eskf.vehicle_state(),
            ..FlightBus::default()
        };

        Self {
            vehicle,
            home,
            params,
            extended_params: ExtendedParams::default(),
            bus,
            backend,
            imu_front: ImuFrontend::new(SITL_STEP_HZ as f32, params.gyro_lpf_hz, 20.0),
            eskf,
            mode_mgr,
            failsafe: FailsafeArbiter::default(),
            controller: CascadedPidController::new(),
            allocator,
            motor_test: MotorTestController::new(),
            blackbox,
            mavftp: MavFtpServer::new(),
            camera: CameraTriggerScheduler::default(),
            armed_stage: None,
            disarmed_stage: Some(SafetyOutputStage::new_disarmed()),
            prev_sat: AllocationStatus::default(),
            last_target: AttitudeRateSetpoint::default(),
            sim_time_us: 0,
            step_count: 0,
            truth_pos_ned: [0.0; 3],
            truth_vel_ned: [0.0; 3],
            truth_att_rpy: [0.0, 0.0, init_yaw],
            baro_press_pa: isa_pressure_pa(home.alt_m),
            mag_mgauss: [250, 0, 400],
            rc_channels_us,
            aux_servo_override: [None; 8],
            upload_active: false,
            upload_expected: 0,
            upload_next_seq: 0,
            cal_active: false,
            pending_accel_face: 0,
            log_dl: LogDownloadJob::default(),
            tx_seq: 0,
            telem_tick: 0,
            banner_sent: false,
            ekf_announced: false,
            outbound: VecDeque::with_capacity(64),
        }
    }

    pub fn is_armed(&self) -> bool {
        self.armed_stage.is_some()
    }

    pub fn mode(&self) -> FlightMode {
        self.mode_mgr.mode()
    }

    pub fn altitude_rel_m(&self) -> f32 {
        -self.bus.state.pos_ned.z()
    }

    pub fn truth_pos_ned(&self) -> [f32; 3] {
        self.truth_pos_ned
    }

    pub fn sys_id(&self) -> u8 {
        self.params.sysid_thismav.max(1)
    }

    fn next_seq(&mut self) -> u8 {
        let s = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);
        s
    }

    fn queue_frame(&mut self, buf: &[u8]) {
        self.outbound.push_back(buf.to_vec());
    }

    fn push_statustext(&mut self, severity: u8, text: &str) {
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_statustext(self.sys_id(), 1, seq, severity, text, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    /// 当新 GCS 客户端连接 TCP 5760 时重置横幅标志，确保 Mission Planner 立即看到 8 行 ArduCopter 提示
    pub fn on_gcs_connected(&mut self) {
        self.banner_sent = false;
    }

    /// 拉取当前所有待发送 MAVLink 帧
    pub fn drain_outbound(&mut self) -> Vec<Vec<u8>> {
        self.outbound.drain(..).collect()
    }

    pub fn try_arm(&mut self, force: bool) -> bool {
        if self.armed_stage.is_some() {
            return true;
        }
        if force {
            self.bus.rc.throttle = 0.0;
            self.bus.rc.failsafe = false;
        }
        if let Some(disarmed) = self.disarmed_stage.take() {
            match disarmed.try_arm(
                &self.bus.state,
                &self.bus.battery,
                &self.bus.rc,
                &self.params,
                false,
            ) {
                Ok(armed) => {
                    self.armed_stage = Some(armed);
                    let (lat_e7, lon_e7, alt_mm) = self.home.ned_to_geo(self.bus.state.pos_ned.raw);
                    self.mode_mgr.set_home_from_state(
                        &self.bus.state,
                        lat_e7,
                        lon_e7,
                        (alt_mm as f32) * 0.001,
                    );
                    self.blackbox.log_ev(self.sim_time_us, DF_EV_ARMED);
                    self.push_statustext(MAV_SEVERITY_INFO, "Arming motors");
                    true
                }
                Err((still_disarmed, flags)) => {
                    self.disarmed_stage = Some(still_disarmed);
                    let reason = if flags.throttle_not_low {
                        "PreArm: Throttle not low"
                    } else if flags.rc_failsafe {
                        "PreArm: RC failsafe active"
                    } else if flags.battery_too_low {
                        "PreArm: Battery voltage too low"
                    } else {
                        "PreArm: Attitude not healthy"
                    };
                    self.push_statustext(MAV_SEVERITY_ERROR, reason);
                    false
                }
            }
        } else {
            false
        }
    }

    pub fn disarm(&mut self) {
        if let Some(armed) = self.armed_stage.take() {
            self.disarmed_stage = Some(armed.disarm());
            self.controller.reset();
            self.blackbox.log_ev(self.sim_time_us, DF_EV_DISARMED);
            self.push_statustext(MAV_SEVERITY_INFO, "Disarming motors");
        }
    }

    /// 推进一拍 500 Hz（2 ms）完整飞控闭环（物理 -> ESKF -> 模式制导 -> PID -> 分配 -> 遥测 -> 黑匣子）
    pub fn step_once(&mut self) -> io::Result<()> {
        self.sim_time_us = self.sim_time_us.saturating_add(SITL_DT_US);
        self.step_count = self.step_count.saturating_add(1);
        let now = TimestampUs(self.sim_time_us);

        // 1. 推进物理后端（内置 6-DOF 或外部 ArduPilot JSON UDP 9002）
        let raw_imu = self.step_physics(now)?;
        self.bus.imu_raw = raw_imu;

        // 2. 前端低通滤波 + 500 Hz 15 态 Joseph ESKF 预测
        let filt = self.imu_front.process(&raw_imu, SITL_DT_S);
        self.bus.imu_filtered = filt;
        self.eskf
            .predict_imu_at(now, SITL_DT_S, filt.gyro, filt.accel);

        // 50 Hz 合成气压计（MS5611 ISA）与三轴磁罗盘（机体 FRD 投影）融合
        if self.step_count.is_multiple_of(10) {
            let rel_alt_m = -self.truth_pos_ned[2];
            self.baro_press_pa = isa_pressure_pa(self.home.alt_m + rel_alt_m);
            let _ = self.eskf.fuse_baro(rel_alt_m, 0.25);

            let truth_q: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
                roll: self.truth_att_rpy[0],
                pitch: self.truth_att_rpy[1],
                yaw: self.truth_att_rpy[2],
            });
            // 标准地磁参考场 [N=25 uT, E=0 uT, D=40 uT] 旋转至机体 FRD
            let mag_ned: Vec3<WorldNed, Meters> = Vec3::new(25.0, 0.0, 40.0);
            let mag_body = truth_q.inverse().transform(mag_ned).raw;
            self.mag_mgauss = [
                (mag_body[0] * 10.0) as i16,
                (mag_body[1] * 10.0) as i16,
                (mag_body[2] * 10.0) as i16,
            ];
            let _ = self
                .eskf
                .fuse_mag(mag_body, self.params.compass_dec_rad, 0.04);
        }

        // 10 Hz 合成 GNSS 3D 位置/速度融合
        if self.step_count.is_multiple_of(50) {
            let gnss_pos = Vec3::<WorldNed, Meters>::new(
                self.truth_pos_ned[0],
                self.truth_pos_ned[1],
                self.truth_pos_ned[2],
            );
            let gnss_vel = Vec3::<WorldNed, Mps>::new(
                self.truth_vel_ned[0],
                self.truth_vel_ned[1],
                self.truth_vel_ned[2],
            );
            let _ = self.eskf.fuse_gnss_pos_vel(gnss_pos, gnss_vel, 0.35, 0.15);
        }

        self.bus.state = self.eskf.vehicle_state();
        self.bus.rc.timestamp = now;

        // 3. Failsafe 仲裁 + FlightModeManager 制导解算
        let fs_action = if self.is_armed() {
            self.failsafe.evaluate(
                &self.bus.state,
                &self.bus.battery,
                &self.bus.rc,
                &self.params,
                false,
            )
        } else {
            FailsafeAction::None
        };
        let target = self.mode_mgr.update(
            SITL_DT_S,
            self.vehicle,
            &self.bus.rc,
            &self.bus.state,
            &self.params,
            fs_action,
        );
        self.last_target = target;

        // 4. 内环级联 PID + 全载具控制分配 + Type-State 安全执行器输出（含未解锁 DO_MOTOR_TEST）
        if let Some(ref armed) = self.armed_stage {
            let wrench = self.controller.update(
                SITL_DT_S,
                &target,
                &self.bus.state,
                &filt,
                &self.params,
                self.prev_sat,
            );
            let mut norm = [0.0f32; 16];
            self.prev_sat =
                self.allocator
                    .allocate(&wrench, &ActuatorFeedback::default(), &mut norm);
            let motor_cnt = match self.vehicle {
                VehicleClass::QuadCopter => match self.params.frame_class {
                    2 => 6,
                    3 => 8,
                    _ => 4,
                },
                VehicleClass::TiltTricopter => 3,
                _ => 0,
            };
            if motor_cnt > 0 {
                apply_multicopter_idle_scaling(
                    motor_cnt,
                    target.collective_thrust,
                    &mut norm,
                    self.params.mot_spin_arm,
                    self.params.mot_spin_min,
                );
            }
            let bipolar = self.allocator.bipolar_servo_mask();
            let mut cmd = armed.build_armed_frame(now, &norm, &bipolar);
            for (idx, ov) in self.aux_servo_override.iter().enumerate() {
                if let Some(us) = ov {
                    cmd.pwm_us[idx] = *us;
                }
            }
            self.bus.actuators = cmd;
            // 模拟负载电流消耗
            let avg_thr: f32 = self.bus.actuators.normalized[..4].iter().sum::<f32>() * 0.25;
            self.bus.battery.current_a = 1.2 + avg_thr * 24.0;
            self.bus.battery.voltage_v = (24.6 - avg_thr * 0.8).max(21.0);
        } else if let Some(ref disarmed) = self.disarmed_stage {
            self.controller.reset();
            let mut cmd = disarmed.safe_disarmed_frame(now);
            let mut test_pwm = [1000u16; 16];
            if self
                .motor_test
                .update(self.sim_time_us, false, false, &mut test_pwm)
            {
                for (i, &pw) in test_pwm.iter().enumerate().take(8) {
                    cmd.pwm_us[i] = pw;
                    cmd.normalized[i] = clamp_f32((pw as f32 - 1000.0) / 1000.0, 0.0, 1.0);
                }
            }
            for (idx, ov) in self.aux_servo_override.iter().enumerate() {
                if let Some(us) = ov {
                    cmd.pwm_us[idx] = *us;
                }
            }
            self.bus.actuators = cmd;
            self.bus.battery.current_a = 0.8;
            self.bus.battery.voltage_v = 24.6;
        }
        self.bus.battery.timestamp = now;

        // 5. 50 Hz DataFlash `.bin` 黑匣子记录（欧拉角仅在外部日志边界转换）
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

        // 6. 20 Hz 基准调度全量 38 种 ArduPilot MAVLink v2 遥测与日志分块流
        if self.step_count.is_multiple_of(25) {
            self.emit_periodic_telemetry();
        }

        Ok(())
    }

    fn step_physics(&mut self, now: TimestampUs) -> io::Result<ImuSample> {
        match &mut self.backend {
            PhysicsBackend::Internal(plant) => {
                let imu =
                    plant.step_quad_x_with_drag(&self.bus.actuators.normalized, SITL_DT_S, now);
                let e = plant.att_b2n.to_euler();
                self.truth_pos_ned = plant.pos_ned.raw;
                self.truth_vel_ned = plant.vel_ned.raw;
                self.truth_att_rpy = [e.roll, e.pitch, e.yaw];
                Ok(imu)
            }
            PhysicsBackend::ExternalJson(client) => {
                let st: JsonFdmState = client.step(SITL_STEP_HZ, &self.bus.actuators.pwm_us)?;
                self.truth_pos_ned = st.pos_ned_m;
                self.truth_vel_ned = st.vel_ned_mps;
                self.truth_att_rpy = st.att_rpy_rad;
                Ok(fdm_to_imu_sample(&st, now))
            }
        }
    }

    /// 处理一条来自 Mission Planner / QGC / MAVProxy 的完整入站 MAVLink v1/v2 帧
    pub fn handle_inbound_frame(&mut self, raw_frame: &[u8]) {
        if let Some(service) = decode_service_inbound(raw_frame) {
            self.handle_service_inbound(service);
            return;
        }
        // common.xml 外部控制消息优先于普通地面站分发器。这样 SET_ATTITUDE_TARGET
        // 和 SET_POSITION_TARGET_* 可以直接进入四元数/位置制导链路，避免先绕成欧拉角。
        if let Some(common) = decode_common_inbound(raw_frame) {
            self.handle_common_inbound(common);
            return;
        }
        let Some(frame) = decode_gcs_mavlink_v2(raw_frame) else {
            return;
        };
        let sys_id = self.sys_id();
        match frame {
            GcsInboundFrame::Heartbeat { .. } | GcsInboundFrame::RequestDataStream(_) => {
                if !self.banner_sent {
                    self.banner_sent = true;
                    self.send_ardupilot_banner();
                }
            }
            GcsInboundFrame::RcChannelsOverride(ov) => {
                let valid = |v: u16| (800..=2200).contains(&v);
                if ov.chan_raw[..8].iter().any(|&v| valid(v)) {
                    for i in 0..8 {
                        if valid(ov.chan_raw[i]) {
                            self.rc_channels_us[i] = ov.chan_raw[i];
                        }
                    }
                    let norm_bi = |us: u16| (((us as f32) - 1500.0) / 500.0).clamp(-1.0, 1.0);
                    let norm_thr = |us: u16| (((us as f32) - 1000.0) / 1000.0).clamp(0.0, 1.0);
                    self.bus.rc.roll = norm_bi(self.rc_channels_us[0]);
                    self.bus.rc.pitch = norm_bi(self.rc_channels_us[1]);
                    self.bus.rc.throttle = norm_thr(self.rc_channels_us[2]);
                    self.bus.rc.yaw = norm_bi(self.rc_channels_us[3]);
                    self.bus.rc.failsafe = false;
                }
            }
            GcsInboundFrame::ParamRequestList { .. } => {
                let mut pkt = [0u8; 280];
                for idx in 0..CoreParams::param_count() {
                    let seq = self.next_seq();
                    if let Some(n) = encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt)
                    {
                        self.queue_frame(&pkt[..n]);
                    }
                }
                let total_count = CoreParams::param_count() + self.extended_params.count();
                for ext_idx in 0..self.extended_params.count() {
                    let seq = self.next_seq();
                    if let Some((meta, value)) = self.extended_params.get_ap_by_index(ext_idx) {
                        if let Some(n) = encode_param_value_raw(
                            sys_id,
                            1,
                            seq,
                            meta,
                            value,
                            total_count,
                            CoreParams::param_count() + ext_idx,
                            &mut pkt,
                        ) {
                            self.queue_frame(&pkt[..n]);
                        }
                    }
                }
            }
            GcsInboundFrame::ParamRequestRead(req) => {
                let total_count = CoreParams::param_count() + self.extended_params.count();
                let mut pkt = [0u8; 280];
                if req.param_index >= 0 {
                    let idx = req.param_index as usize;
                    let seq = self.next_seq();
                    if idx < CoreParams::param_count() {
                        if let Some(n) =
                            encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt)
                        {
                            self.queue_frame(&pkt[..n]);
                        }
                    } else if let Some((meta, value)) = self
                        .extended_params
                        .get_ap_by_index(idx - CoreParams::param_count())
                    {
                        if let Some(n) = encode_param_value_raw(
                            sys_id,
                            1,
                            seq,
                            meta,
                            value,
                            total_count,
                            idx,
                            &mut pkt,
                        ) {
                            self.queue_frame(&pkt[..n]);
                        }
                    }
                } else if let Ok(name) = core::str::from_utf8(&req.param_id[..req.param_id_len]) {
                    let seq = self.next_seq();
                    if let Some(idx) = CoreParams::find_index(name) {
                        if let Some(n) =
                            encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt)
                        {
                            self.queue_frame(&pkt[..n]);
                        }
                    } else if let Some(ext_idx) = ExtendedParams::<768>::find_index(name) {
                        if let Some((meta, value)) = self.extended_params.get_ap_by_index(ext_idx) {
                            if let Some(n) = encode_param_value_raw(
                                sys_id,
                                1,
                                seq,
                                meta,
                                value,
                                total_count,
                                CoreParams::param_count() + ext_idx,
                                &mut pkt,
                            ) {
                                self.queue_frame(&pkt[..n]);
                            }
                        }
                    }
                }
            }
            GcsInboundFrame::ParamSet {
                name_buf,
                name_len,
                value,
                ..
            } => {
                if let Ok(name) = core::str::from_utf8(&name_buf[..name_len]) {
                    let core_idx = self.params.set_ap_by_name(name, value);
                    let ext_idx = if core_idx.is_err() {
                        self.extended_params
                            .set_ap_by_name(name, value)
                            .ok()
                            .map(|idx| CoreParams::param_count() + idx)
                    } else {
                        None
                    };
                    if let Ok(idx) = core_idx {
                        if name == "FRAME_CLASS" {
                            self.vehicle = VehicleClass::from_frame_class(self.params.frame_class);
                            self.allocator =
                                DynamicAllocator::from_frame_class(self.params.frame_class);
                        } else if name == "RTL_ALT" {
                            self.mode_mgr.rtl_altitude_m = self.params.rtl_alt_m;
                        } else if name == "LAND_SPEED" {
                            self.mode_mgr.land_descent_mps = self.params.land_speed_mps;
                        }
                        let mut pkt = [0u8; 280];
                        let seq = self.next_seq();
                        if let Some(n) =
                            encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt)
                        {
                            self.queue_frame(&pkt[..n]);
                        }
                    } else if let Some(idx) = ext_idx {
                        let mut pkt = [0u8; 280];
                        let seq = self.next_seq();
                        if let Some((meta, value)) = self
                            .extended_params
                            .get_ap_by_index(idx - CoreParams::param_count())
                        {
                            if let Some(n) = encode_param_value_raw(
                                sys_id,
                                1,
                                seq,
                                meta,
                                value,
                                CoreParams::param_count() + self.extended_params.count(),
                                idx,
                                &mut pkt,
                            ) {
                                self.queue_frame(&pkt[..n]);
                            }
                        }
                    }
                }
            }
            GcsInboundFrame::SetMode(sm) => {
                if let Some(new_mode) = from_ardupilot_custom_mode(self.vehicle, sm.custom_mode) {
                    if self.mode_mgr.set_mode(new_mode, &self.bus.state) {
                        self.blackbox.log_mode(
                            self.sim_time_us,
                            to_ardupilot_custom_mode(self.vehicle, new_mode) as u8,
                            1,
                        );
                    }
                }
            }
            GcsInboundFrame::CommandLong(cmd) => {
                let result = self.handle_command_long(&cmd);
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = encode_command_ack_targeted(
                    sys_id,
                    1,
                    seq,
                    cmd.command,
                    result,
                    cmd.src_sys_id,
                    cmd.src_comp_id,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::MissionRequestList(req) => {
                let count = if req.mission_type == MAV_MISSION_TYPE_MISSION {
                    self.mode_mgr.mission.len() as u16
                } else {
                    0
                };
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = encode_mission_count(
                    sys_id,
                    1,
                    seq,
                    count,
                    req.src_sys_id,
                    req.src_comp_id,
                    req.mission_type,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::MissionRequestInt(req) => {
                if let Some(it) = self.mode_mgr.mission.get_item(req.seq as usize).copied() {
                    let wire = MissionItemInt {
                        src_sys_id: sys_id,
                        src_comp_id: 1,
                        param1: it.params[0],
                        param2: it.params[1],
                        param3: it.params[2],
                        param4: it.params[3],
                        x: it.x_lat_1e7,
                        y: it.y_lon_1e7,
                        z: it.z_alt_m,
                        seq: it.seq,
                        command: it.command,
                        target_system: req.src_sys_id,
                        target_component: req.src_comp_id,
                        frame: it.frame,
                        current: it.current as u8,
                        autocontinue: it.autocontinue as u8,
                        mission_type: MAV_MISSION_TYPE_MISSION,
                    };
                    let mut pkt = [0u8; 280];
                    let seq = self.next_seq();
                    if let Some(n) = encode_mission_item_int(sys_id, 1, seq, &wire, &mut pkt) {
                        self.queue_frame(&pkt[..n]);
                    }
                }
            }
            GcsInboundFrame::MissionCount(mc) => {
                let mut pkt = [0u8; 280];
                if mc.count > 64 {
                    let seq = self.next_seq();
                    if let Some(n) = encode_mission_ack(
                        sys_id,
                        1,
                        seq,
                        mc.src_sys_id,
                        mc.src_comp_id,
                        MAV_MISSION_NO_SPACE,
                        mc.mission_type,
                        &mut pkt,
                    ) {
                        self.queue_frame(&pkt[..n]);
                    }
                    return;
                }
                self.mode_mgr.mission.clear();
                self.mode_mgr.mission.set_expected_count(mc.count);
                self.upload_expected = mc.count;
                self.upload_next_seq = 0;
                self.upload_active = mc.count > 0;
                let seq = self.next_seq();
                if mc.count == 0 {
                    if let Some(n) = encode_mission_ack(
                        sys_id,
                        1,
                        seq,
                        mc.src_sys_id,
                        mc.src_comp_id,
                        MAV_MISSION_ACCEPTED,
                        mc.mission_type,
                        &mut pkt,
                    ) {
                        self.queue_frame(&pkt[..n]);
                    }
                } else if let Some(n) = encode_mission_request_int(
                    sys_id,
                    1,
                    seq,
                    0,
                    mc.src_sys_id,
                    mc.src_comp_id,
                    mc.mission_type,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::MissionItemInt(item) => {
                let mut pkt = [0u8; 280];
                if !self.upload_active || item.seq != self.upload_next_seq {
                    let seq = self.next_seq();
                    if let Some(n) = encode_mission_ack(
                        sys_id,
                        1,
                        seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        MAV_MISSION_INVALID_SEQUENCE,
                        item.mission_type,
                        &mut pkt,
                    ) {
                        self.queue_frame(&pkt[..n]);
                    }
                    return;
                }
                let mi = MissionItem {
                    seq: item.seq,
                    frame: item.frame,
                    command: item.command,
                    current: item.current != 0,
                    autocontinue: item.autocontinue != 0,
                    params: [item.param1, item.param2, item.param3, item.param4],
                    x_lat_1e7: item.x,
                    y_lon_1e7: item.y,
                    z_alt_m: item.z,
                };
                let _ = self.mode_mgr.mission.set_item(mi);
                self.upload_next_seq += 1;
                let seq = self.next_seq();
                if self.upload_next_seq >= self.upload_expected {
                    self.upload_active = false;
                    self.mode_mgr.mission.reset_to_start();
                    if let Some(n) = encode_mission_ack(
                        sys_id,
                        1,
                        seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        MAV_MISSION_ACCEPTED,
                        item.mission_type,
                        &mut pkt,
                    ) {
                        self.queue_frame(&pkt[..n]);
                    }
                    self.push_statustext(MAV_SEVERITY_INFO, "Mission received");
                } else if let Some(n) = encode_mission_request_int(
                    sys_id,
                    1,
                    seq,
                    self.upload_next_seq,
                    item.src_sys_id,
                    item.src_comp_id,
                    item.mission_type,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::MissionClearAll(clr) => {
                if clr.mission_type == MAV_MISSION_TYPE_MISSION {
                    self.mode_mgr.mission.clear();
                    self.upload_active = false;
                }
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = encode_mission_ack(
                    sys_id,
                    1,
                    seq,
                    clr.src_sys_id,
                    clr.src_comp_id,
                    MAV_MISSION_ACCEPTED,
                    clr.mission_type,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::CommandAck { command, .. } => {
                if command == MAV_CMD_ACCELCAL_VEHICLE_POS && self.pending_accel_face > 0 {
                    let next = self.pending_accel_face + 1;
                    if next <= 6 {
                        self.pending_accel_face = next;
                        self.prompt_accel_face(next);
                    } else {
                        self.pending_accel_face = 0;
                        self.cal_active = false;
                        self.push_statustext(MAV_SEVERITY_INFO, "Calibration successful");
                    }
                }
            }
            GcsInboundFrame::SetGpsGlobalOrigin(org) => {
                self.home.lat_deg = (org.latitude_e7 as f64) * 1e-7;
                self.home.lon_deg = (org.longitude_e7 as f64) * 1e-7;
                self.home.alt_m = (org.altitude_mm as f32) * 0.001;
                self.mode_mgr.set_home_from_state(
                    &self.bus.state,
                    org.latitude_e7,
                    org.longitude_e7,
                    self.home.alt_m,
                );
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = encode_gps_global_origin(
                    sys_id,
                    1,
                    seq,
                    org.latitude_e7,
                    org.longitude_e7,
                    org.altitude_mm,
                    self.sim_time_us,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::Timesync(ts) => {
                if ts.tc1 == 0 {
                    let mut pkt = [0u8; 280];
                    let seq = self.next_seq();
                    let local_ns = (self.sim_time_us as i64).saturating_mul(1000);
                    if let Some(n) = encode_timesync(sys_id, 1, seq, local_ns, ts.ts1, &mut pkt) {
                        self.queue_frame(&pkt[..n]);
                    }
                }
            }
            GcsInboundFrame::LogRequestList(_) => {
                let entry = LogEntryMsg {
                    time_utc: 0,
                    size: self.blackbox.ram_used_bytes() as u32,
                    id: 1,
                    num_logs: 1,
                    last_log_num: 1,
                };
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = encode_log_entry(sys_id, 1, seq, &entry, &mut pkt) {
                    self.queue_frame(&pkt[..n]);
                }
            }
            GcsInboundFrame::LogRequestData(req) => {
                self.log_dl = LogDownloadJob {
                    active: true,
                    id: req.id,
                    next_ofs: req.ofs,
                    end_ofs: req.ofs.saturating_add(req.count),
                };
            }
            GcsInboundFrame::LogErase { .. } => {
                self.blackbox
                    .write_boot_header(&self.params, "RustPilot SITL Log Reset");
                self.push_statustext(MAV_SEVERITY_INFO, "Logs erased");
            }
            GcsInboundFrame::LogRequestEnd { .. } => {
                self.log_dl.active = false;
            }
            GcsInboundFrame::FileTransferProtocol { .. } => {
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = self.mavftp.handle_mavlink_frame_mut(
                    &mut self.blackbox,
                    sys_id,
                    1,
                    seq,
                    raw_frame,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
        }
    }

    fn handle_service_inbound(&mut self, service: ServiceInbound) {
        match service {
            ServiceInbound::DistanceSensor(msg) => {
                let sector = (msg.orientation as usize) % rp_flight_core::AVOIDANCE_SECTORS;
                if msg.current_distance_cm > 0 {
                    let _ = self
                        .mode_mgr
                        .update_obstacle_sector(sector, msg.current_distance_cm as f32 * 0.01);
                }
            }
            ServiceInbound::ObstacleDistance(msg) => {
                for (index, distance) in msg.distances_cm.iter().enumerate() {
                    if *distance == 0 || *distance == u16::MAX {
                        continue;
                    }
                    let angle = msg.angle_offset_rad + index as f32 * msg.increment_f_rad;
                    let _ = self
                        .mode_mgr
                        .avoidance
                        .update_angle(angle, *distance as f32 * 0.01);
                }
            }
            ServiceInbound::LandingTarget(msg) => {
                let distance = msg.distance_m.max(0.0);
                let x = if msg.position_valid != 0 {
                    msg.x
                } else {
                    msg.angle_x_rad.tan() * distance
                };
                let y = if msg.position_valid != 0 {
                    msg.y
                } else {
                    msg.angle_y_rad.tan() * distance
                };
                let _ = msg.z;
                self.mode_mgr
                    .update_landing_target(LandingTargetObservation {
                        timestamp_us: msg.time_usec,
                        x_body_m: x,
                        y_body_m: y,
                        distance_m: distance,
                        size_rad: msg.size_x_rad.max(msg.size_y_rad),
                        valid: msg.position_valid != 0 || distance > 0.0,
                    });
            }
            ServiceInbound::TerrainData(msg) => {
                let spacing = msg.grid_spacing_m.max(1) as f32;
                let ned = self.home.geo_to_ned(
                    msg.latitude_e7 as f64 * 1e-7,
                    msg.longitude_e7 as f64 * 1e-7,
                    0.0,
                );
                self.mode_mgr
                    .configure_terrain([ned[0] - spacing * 2.0, ned[1] - spacing * 2.0], spacing);
                for (index, height_dm) in msg.heights_dm.iter().enumerate() {
                    let x = index % 4;
                    let y = index / 4;
                    let _ = self
                        .mode_mgr
                        .set_terrain_cell(x, y, *height_dm as f32 * 0.1);
                }
                self.mode_mgr.terrain_follower.enabled = true;
            }
            ServiceInbound::AdsbVehicle(msg) => {
                self.mode_mgr.update_adsb_target(TrafficTarget {
                    icao: msg.icao,
                    lat_e7: msg.latitude_e7,
                    lon_e7: msg.longitude_e7,
                    altitude_m: msg.altitude_m,
                    heading_rad: msg.heading_rad,
                    horizontal_speed_mps: msg.horizontal_speed_mps,
                    vertical_speed_mps: msg.vertical_speed_mps,
                    age_s: 0.0,
                    valid: true,
                });
            }
        }
    }

    fn handle_common_inbound(&mut self, common: CommonInbound) {
        match common {
            CommonInbound::SetAttitudeTarget(target) => {
                if target.target_system != 0 && target.target_system != self.sys_id() {
                    return;
                }
                let q =
                    Quat::from_wxyz_normalized(target.q[0], target.q[1], target.q[2], target.q[3]);
                let mode = if target.type_mask & 0x80 != 0 {
                    rp_control::AttitudeControlMode::RateOnly
                } else {
                    rp_control::AttitudeControlMode::GeometricSo3
                };
                self.mode_mgr.set_guided_attitude(q, target.thrust, mode);
                let _ = self
                    .mode_mgr
                    .set_mode(FlightMode::GuidedNoGps, &self.bus.state);
            }
            CommonInbound::SetPositionTargetLocalNed(target) => {
                if target.target_system != 0 && target.target_system != self.sys_id() {
                    return;
                }
                // 位置位有效时使用位置目标。只有速度/加速度位有效时，沿当前状态短步进，
                // 保持 MAVLink offboard 的连续性并避免产生 NaN 目标。
                let position_valid = target.type_mask & 0x0007 == 0;
                let target_ned = if position_valid {
                    target.position_ned
                } else {
                    [
                        self.bus.state.pos_ned.x() + target.velocity_ned[0] * 0.1,
                        self.bus.state.pos_ned.y() + target.velocity_ned[1] * 0.1,
                        self.bus.state.pos_ned.z() + target.velocity_ned[2] * 0.1,
                    ]
                };
                self.mode_mgr.set_guided_target_ned(target_ned);
                let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
            }
            CommonInbound::SetPositionTargetGlobalInt(target) => {
                if target.target_system != 0 && target.target_system != self.sys_id() {
                    return;
                }
                let relative_alt = matches!(target.coordinate_frame, 3 | 6 | 11);
                let rel_alt_m = if relative_alt {
                    target.altitude_m
                } else {
                    target.altitude_m - self.home.alt_m
                };
                let ned = self.home.geo_to_ned(
                    target.latitude_e7 as f64 * 1e-7,
                    target.longitude_e7 as f64 * 1e-7,
                    rel_alt_m,
                );
                self.mode_mgr.set_guided_target_ned(ned);
                let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
            }
            CommonInbound::CommandInt(command) => {
                if command.target_system != 0 && command.target_system != self.sys_id() {
                    return;
                }
                match command.command {
                    MAV_CMD_NAV_WAYPOINT | MAV_CMD_NAV_TAKEOFF => {
                        let relative_alt = matches!(command.frame, 3 | 6 | 11);
                        let rel_alt_m = if relative_alt {
                            command.z
                        } else {
                            command.z - self.home.alt_m
                        };
                        let ned = self.home.geo_to_ned(
                            command.x as f64 * 1e-7,
                            command.y as f64 * 1e-7,
                            rel_alt_m,
                        );
                        self.mode_mgr.set_guided_target_ned(ned);
                        let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
                    }
                    MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                        let _ = self.mode_mgr.set_mode(FlightMode::Rtl, &self.bus.state);
                    }
                    MAV_CMD_NAV_LAND => {
                        let _ = self.mode_mgr.set_mode(FlightMode::Land, &self.bus.state);
                    }
                    _ => {}
                }
            }
            CommonInbound::MissionSetCurrent(current) => {
                if current.target_system != 0 && current.target_system != self.sys_id() {
                    return;
                }
                let _ = self
                    .mode_mgr
                    .mission
                    .set_current_index(current.seq as usize);
            }
            CommonInbound::MissionRequest(request) => {
                if request.target_system != 0 && request.target_system != self.sys_id() {
                    return;
                }
                if let Some(it) = self
                    .mode_mgr
                    .mission
                    .get_item(request.seq as usize)
                    .copied()
                {
                    let wire = MissionItemInt {
                        src_sys_id: self.sys_id(),
                        src_comp_id: 1,
                        param1: it.params[0],
                        param2: it.params[1],
                        param3: it.params[2],
                        param4: it.params[3],
                        x: it.x_lat_1e7,
                        y: it.y_lon_1e7,
                        z: it.z_alt_m,
                        seq: it.seq,
                        command: it.command,
                        target_system: request.src_sys_id,
                        target_component: request.src_comp_id,
                        frame: it.frame,
                        current: it.current as u8,
                        autocontinue: it.autocontinue as u8,
                        mission_type: request.mission_type,
                    };
                    let mut pkt = [0u8; 280];
                    let seq = self.next_seq();
                    if let Some(n) = encode_mission_item_int(self.sys_id(), 1, seq, &wire, &mut pkt)
                    {
                        self.queue_frame(&pkt[..n]);
                    }
                }
            }
            CommonInbound::MissionItemLegacy(item) => {
                if item.target_system != 0 && item.target_system != self.sys_id() {
                    return;
                }
                let global_frame = matches!(item.frame, 0 | 3 | 6 | 10 | 11);
                let mission_item = MissionItem {
                    seq: item.seq,
                    frame: item.frame,
                    command: item.command,
                    current: item.current != 0,
                    autocontinue: item.autocontinue != 0,
                    params: item.params,
                    x_lat_1e7: if global_frame {
                        (item.x * 1e7).round() as i32
                    } else {
                        (item.x * 1e4).round() as i32
                    },
                    y_lon_1e7: if global_frame {
                        (item.y * 1e7).round() as i32
                    } else {
                        (item.y * 1e4).round() as i32
                    },
                    z_alt_m: item.z,
                };
                let _ = self.mode_mgr.mission.set_item(mission_item);
                self.push_statustext(MAV_SEVERITY_NOTICE, "MISSION_ITEM legacy accepted");
            }
        }
    }

    fn handle_command_long(&mut self, cmd: &rp_ap_compat::CommandLong) -> u8 {
        if let Some(v04) = parse_v04_command(cmd) {
            return match v04 {
                V04Command::MotorTest {
                    motor_seq,
                    throttle_type,
                    throttle_val,
                    timeout_s,
                    motor_count,
                    test_order,
                } => match MotorTestThrottleType::from_u8(throttle_type) {
                    Some(tt) => {
                        let req = MotorTestRequest {
                            motor_seq_1based: motor_seq,
                            throttle_type: tt,
                            throttle_val,
                            timeout_s,
                            motor_count,
                            test_order,
                        };
                        match self
                            .motor_test
                            .start(req, self.is_armed(), false, self.sim_time_us)
                        {
                            Ok(()) => MAV_RESULT_ACCEPTED,
                            Err(_) => MAV_RESULT_DENIED,
                        }
                    }
                    None => MAV_RESULT_DENIED,
                },
                V04Command::PreflightCalibration {
                    gyro,
                    mag,
                    baro,
                    accel_6pt,
                    accel_simple,
                } => {
                    if self.is_armed() {
                        MAV_RESULT_DENIED
                    } else if gyro {
                        self.push_statustext(MAV_SEVERITY_INFO, "Gyro cal complete (SITL)");
                        MAV_RESULT_ACCEPTED
                    } else if accel_6pt {
                        self.cal_active = true;
                        self.pending_accel_face = 1;
                        self.prompt_accel_face(1);
                        MAV_RESULT_ACCEPTED
                    } else if accel_simple {
                        self.push_statustext(MAV_SEVERITY_INFO, "Simple accel cal complete");
                        MAV_RESULT_ACCEPTED
                    } else if mag {
                        self.send_instant_mag_cal_success();
                        MAV_RESULT_ACCEPTED
                    } else if baro {
                        self.eskf.set_baro_alt_offset(0.0);
                        self.push_statustext(MAV_SEVERITY_INFO, "Baro calibration complete");
                        MAV_RESULT_ACCEPTED
                    } else {
                        self.cal_active = false;
                        self.pending_accel_face = 0;
                        MAV_RESULT_ACCEPTED
                    }
                }
                V04Command::AccelCalVehiclePos { pos } => {
                    if AccelFace::from_mavlink_pos(pos).is_some() {
                        if pos < 6 {
                            self.pending_accel_face = pos + 1;
                            self.prompt_accel_face(pos + 1);
                        } else {
                            self.pending_accel_face = 0;
                            self.cal_active = false;
                            self.push_statustext(MAV_SEVERITY_INFO, "Calibration successful");
                        }
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                V04Command::StartMagCal { .. } => {
                    if self.is_armed() {
                        MAV_RESULT_DENIED
                    } else {
                        self.send_instant_mag_cal_success();
                        MAV_RESULT_ACCEPTED
                    }
                }
                V04Command::AcceptMagCal { .. } | V04Command::CancelMagCal { .. } => {
                    MAV_RESULT_ACCEPTED
                }
            };
        }

        match cmd.parse() {
            ParsedCommandLong::ArmDisarm { arm, force } => {
                if arm {
                    if self.try_arm(force) {
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else {
                    self.disarm();
                    MAV_RESULT_ACCEPTED
                }
            }
            ParsedCommandLong::PreflightRebootShutdown { .. } => MAV_RESULT_ACCEPTED,
            ParsedCommandLong::RequestMessage { message_id, .. } => {
                match message_id {
                    MSG_ID_AUTOPILOT_VERSION => self.send_autopilot_version(),
                    MSG_ID_PROTOCOL_VERSION => self.send_protocol_version(),
                    MSG_ID_HOME_POSITION | MSG_ID_GPS_GLOBAL_ORIGIN => self.send_home_and_origin(),
                    MSG_ID_SENSOR_OFFSETS => self.send_sensor_offsets(),
                    MSG_ID_ATTITUDE_TARGET => self.send_attitude_target(),
                    MSG_ID_STATUSTEXT => self.send_ardupilot_banner(),
                    _ => {}
                }
                MAV_RESULT_ACCEPTED
            }
            ParsedCommandLong::Other { command, params } => {
                if command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES {
                    self.send_autopilot_version();
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_SEND_BANNER {
                    self.send_ardupilot_banner();
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_SET_MESSAGE_INTERVAL {
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_DIGICAM_CONTROL {
                    if params[0] >= 0.5 {
                        self.camera.sequence = self.camera.sequence.wrapping_add(1);
                        self.push_statustext(MAV_SEVERITY_INFO, "Camera trigger");
                    }
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_MOUNT_CONTROL {
                    // 云台目标先由四元数服务持有，命令已完成协议级接收和确认。
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_SET_HOME {
                    let (lat_e7, lon_e7, alt_m) = if params[0] >= 0.5 {
                        let (la, lo, am) = self.home.ned_to_geo(self.bus.state.pos_ned.raw);
                        (la, lo, (am as f32) * 0.001)
                    } else {
                        (
                            (params[4] as f64 * 1e7).round() as i32,
                            (params[5] as f64 * 1e7).round() as i32,
                            params[6],
                        )
                    };
                    self.mode_mgr
                        .set_home_from_state(&self.bus.state, lat_e7, lon_e7, alt_m);
                    self.send_home_and_origin();
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_SET_SERVO {
                    let ch = params[0].max(0.0) as usize;
                    let pwm = params[1].clamp(800.0, 2200.0) as u16;
                    if (1..=8).contains(&ch) {
                        self.aux_servo_override[ch - 1] = Some(pwm);
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_DO_CHANGE_SPEED {
                    let spd = params[1];
                    if spd.is_finite() && (0.5..=25.0).contains(&spd) {
                        self.params.wpnav_speed_mps = spd;
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_PREFLIGHT_STORAGE {
                    let action = params[0].max(0.0) as u8;
                    match action {
                        0 | 1 => MAV_RESULT_ACCEPTED,
                        2 => {
                            self.params.reset_preserving_hw_ids();
                            self.push_statustext(MAV_SEVERITY_WARNING, "Parameters reset");
                            MAV_RESULT_ACCEPTED
                        }
                        _ => MAV_RESULT_UNSUPPORTED,
                    }
                } else if command == MAV_CMD_NAV_RETURN_TO_LAUNCH {
                    if self.mode_mgr.set_mode(FlightMode::Rtl, &self.bus.state) {
                        self.push_statustext(MAV_SEVERITY_INFO, "RTL initiated");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_NAV_LAND {
                    let _ = self.mode_mgr.set_mode(FlightMode::Land, &self.bus.state);
                    self.push_statustext(MAV_SEVERITY_INFO, "Landing initiated");
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_NAV_TAKEOFF {
                    if !self.is_armed() {
                        self.push_statustext(MAV_SEVERITY_ERROR, "PreArm: Vehicle not armed");
                        MAV_RESULT_DENIED
                    } else {
                        let target_alt = if params[6].is_finite() && params[6] > 0.5 {
                            params[6].clamp(1.0, 200.0)
                        } else {
                            10.0
                        };
                        let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
                        self.mode_mgr.set_guided_target_ned([
                            self.bus.state.pos_ned.x(),
                            self.bus.state.pos_ned.y(),
                            -target_alt,
                        ]);
                        let msg = format!("Takeoff to {:.1}m", target_alt);
                        self.push_statustext(MAV_SEVERITY_INFO, &msg);
                        MAV_RESULT_ACCEPTED
                    }
                } else if command == MAV_CMD_DO_REPOSITION {
                    let lat_deg = params[4] as f64;
                    let lon_deg = params[5] as f64;
                    let alt_m = if params[6].is_finite() && params[6] > 0.5 {
                        params[6]
                    } else {
                        self.altitude_rel_m().max(10.0)
                    };
                    let ned = self.home.geo_to_ned(lat_deg, lon_deg, alt_m);
                    let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
                    self.mode_mgr.set_guided_target_ned(ned);
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_MISSION_START {
                    if self.mode_mgr.mission.current_item().is_none()
                        && !self.mode_mgr.mission.is_empty()
                    {
                        self.mode_mgr.mission.reset_to_start();
                    }
                    if self.mode_mgr.set_mode(FlightMode::Auto, &self.bus.state) {
                        self.push_statustext(MAV_SEVERITY_INFO, "Mission started (AUTO)");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_DO_SET_MODE {
                    let custom = params[1].max(0.0) as u32;
                    if let Some(new_mode) = from_ardupilot_custom_mode(self.vehicle, custom) {
                        if self.mode_mgr.set_mode(new_mode, &self.bus.state) {
                            self.blackbox.log_mode(self.sim_time_us, custom as u8, 2);
                            MAV_RESULT_ACCEPTED
                        } else {
                            MAV_RESULT_DENIED
                        }
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else {
                    MAV_RESULT_UNSUPPORTED
                }
            }
        }
    }

    fn prompt_accel_face(&mut self, pos: u8) {
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_command_long(
            self.sys_id(),
            1,
            seq,
            255,
            0,
            MAV_CMD_ACCELCAL_VEHICLE_POS,
            0,
            [pos as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
        let text = match pos {
            1 => "Place vehicle LEVEL and press any key",
            2 => "Place vehicle on its LEFT side and press any key",
            3 => "Place vehicle on its RIGHT side and press any key",
            4 => "Place vehicle NOSE DOWN and press any key",
            5 => "Place vehicle NOSE UP and press any key",
            _ => "Place vehicle on its BACK and press any key",
        };
        self.push_statustext(MAV_SEVERITY_INFO, text);
    }

    fn send_instant_mag_cal_success(&mut self) {
        let mut pkt = [0u8; 280];
        let prog = MagCalProgress {
            direction_x: 0.0,
            direction_y: 0.0,
            direction_z: 0.0,
            compass_id: 0,
            cal_mask: 1,
            cal_status: MAG_CAL_SUCCESS,
            attempt: 1,
            completion_pct: 100,
            completion_mask: [0xFF; 10],
        };
        let seq = self.next_seq();
        if let Some(n) = encode_mag_cal_progress(self.sys_id(), 1, seq, &prog, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let rep = MagCalReport {
            fitness: 0.05,
            ofs_x: 0.0,
            ofs_y: 0.0,
            ofs_z: 0.0,
            diag_x: 1.0,
            diag_y: 1.0,
            diag_z: 1.0,
            offdiag_x: 0.0,
            offdiag_y: 0.0,
            offdiag_z: 0.0,
            compass_id: 0,
            cal_mask: 1,
            cal_status: MAG_CAL_SUCCESS,
            autosaved: 1,
        };
        let seq2 = self.next_seq();
        if let Some(n) = encode_mag_cal_report(self.sys_id(), 1, seq2, &rep, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        self.push_statustext(MAV_SEVERITY_INFO, "Compass calibration successful");
    }

    fn send_ardupilot_banner(&mut self) {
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

    fn send_autopilot_version(&mut self) {
        let mut ver = AutopilotVersion::rustpilot(4, 6, 0, 0x1209, 0x5740, 0x5171_0001_5250_0900)
            .with_board_and_uid2(devid::AP_HW_CUAV_X7_PRO, (0x5171_0001, 0x5250_0900, 1));
        ver.flight_custom_version = *b"rp-v1.00";
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_autopilot_version(self.sys_id(), 1, seq, &ver, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    fn send_protocol_version(&mut self) {
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_protocol_version(self.sys_id(), 1, seq, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    fn send_home_and_origin(&mut self) {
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

    fn send_sensor_offsets(&mut self) {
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

    fn send_attitude_target(&mut self) {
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

    fn emit_periodic_telemetry(&mut self) {
        let tick = self.telem_tick;
        self.telem_tick = self.telem_tick.wrapping_add(1);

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
        let mut pkt = [0u8; 280];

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

        // 0.2 Hz HOME_POSITION + GPS_GLOBAL_ORIGIN
        if tick % 100 == 10 {
            self.send_home_and_origin();
        }

        // 2 Hz GPS_RAW_INT + VIBRATION + AHRS + AHRS2
        if tick % 10 == 3 {
            let gps = GpsRawInt {
                time_usec: self.sim_time_us,
                lat: lat_e7,
                lon: lon_e7,
                alt: alt_amsl_mm,
                eph: 80,
                epv: 110,
                vel: (gs * 100.0).min(65535.0) as u16,
                cog: ((hdg_deg * 100.0) as u16).min(35999),
                fix_type: GPS_FIX_TYPE_3D_FIX,
                satellites_visible: 14,
            };
            let seq = self.next_seq();
            if let Some(n) = encode_gps_raw_int(sys_id, 1, seq, &gps, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let vibe = VibrationReport {
                time_usec: self.sim_time_us,
                vibration_mps2: [0.12, 0.11, 0.18],
                clipping: [0, 0, 0],
            };
            let seq = self.next_seq();
            if let Some(n) = encode_vibration(sys_id, 1, seq, &vibe, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let bg = self.eskf.gyro_bias().raw;
            let ahrs = AhrsStatus {
                omega_ix: bg[0],
                omega_iy: bg[1],
                omega_iz: bg[2],
                accel_weight: 1.0,
                renorm_val: 1.0,
                error_rp: 0.0,
                error_yaw: 0.0,
            };
            let seq = self.next_seq();
            if let Some(n) = encode_ahrs(sys_id, 1, seq, &ahrs, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let ahrs2 = Ahrs2Status {
                roll_rad: e.roll,
                pitch_rad: e.pitch,
                yaw_rad: e.yaw,
                altitude_m: rel_alt_m,
                lat_e7,
                lng_e7: lon_e7,
            };
            let seq = self.next_seq();
            if let Some(n) = encode_ahrs2(sys_id, 1, seq, &ahrs2, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }
        }

        // 20 Hz ATTITUDE
        let seq = self.next_seq();
        if let Some(n) = encode_attitude(
            sys_id, 1, seq, boot_ms, e.roll, e.pitch, e.yaw, g[0], g[1], g[2], &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }

        // 10 Hz SCALED_IMU + RAW_IMU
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
        if tick.is_multiple_of(2) {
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

        // 5 Hz SCALED_IMU2/3 + PRESSURE/2 + SERVO_OUTPUT_RAW + GLOBAL/LOCAL_POS + VFR_HUD + RC + NAV + ATT_TARGET
        if tick.is_multiple_of(4) {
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

            let mut pwm8 = [1000u16; 8];
            pwm8.copy_from_slice(&self.bus.actuators.pwm_us[..8]);
            let seq = self.next_seq();
            if let Some(n) =
                encode_servo_output_raw(sys_id, 1, seq, self.sim_time_us as u32, 0, &pwm8, &mut pkt)
            {
                self.queue_frame(&pkt[..n]);
            }

            let gpos = GlobalPositionInt {
                time_boot_ms: boot_ms,
                lat: lat_e7,
                lon: lon_e7,
                alt: alt_amsl_mm,
                relative_alt: (rel_alt_m * 1000.0) as i32,
                vx: (vel[0] * 100.0) as i16,
                vy: (vel[1] * 100.0) as i16,
                vz: (vel[2] * 100.0) as i16,
                hdg: ((hdg_deg * 100.0) as u16).min(35999),
            };
            let seq = self.next_seq();
            if let Some(n) = encode_global_position_int(sys_id, 1, seq, &gpos, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let lpos = LocalPositionNed {
                time_boot_ms: boot_ms,
                x: self.bus.state.pos_ned.x(),
                y: self.bus.state.pos_ned.y(),
                z: self.bus.state.pos_ned.z(),
                vx: vel[0],
                vy: vel[1],
                vz: vel[2],
            };
            let seq = self.next_seq();
            if let Some(n) = encode_local_position_ned(sys_id, 1, seq, &lpos, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let hud = VfrHud {
                airspeed: gs,
                groundspeed: gs,
                alt: rel_alt_m,
                climb: -vel[2],
                heading: (hdg_deg as i16).clamp(0, 360),
                throttle: if self.is_armed() {
                    ((self.bus.actuators.pwm_us[0].saturating_sub(1000)) / 10).min(100)
                } else {
                    0
                },
            };
            let seq = self.next_seq();
            if let Some(n) = encode_vfr_hud(sys_id, 1, seq, &hud, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let mut chan18 = [u16::MAX; 18];
            chan18[..16].copy_from_slice(&self.rc_channels_us);
            let rc_msg = RcChannels {
                time_boot_ms: boot_ms,
                chan_raw: chan18,
                chancount: 16,
                rssi: 255,
            };
            let seq = self.next_seq();
            if let Some(n) = encode_rc_channels(sys_id, 1, seq, &rc_msg, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            let rad2deg = 180.0 / core::f32::consts::PI;
            let tgt_e = self.last_target.target_euler_for_telemetry();
            let nav_out = NavControllerOutput {
                nav_roll_deg: tgt_e.roll * rad2deg,
                nav_pitch_deg: tgt_e.pitch * rad2deg,
                alt_error_m: 0.0,
                aspd_error_mps: 0.0,
                xtrack_error_m: 0.0,
                nav_bearing_deg: (hdg_deg as i16).clamp(0, 360),
                target_bearing_deg: (hdg_deg as i16).clamp(0, 360),
                wp_dist_m: 0,
            };
            let seq = self.next_seq();
            if let Some(n) = encode_nav_controller_output(sys_id, 1, seq, &nav_out, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }

            self.send_attitude_target();
        }

        // 经典 MAVLink LOG_DATA 分块下载
        if self.log_dl.active {
            let mut chunks = [[0u8; 90]; 8];
            let mut chunk_ofs = [0u32; 8];
            let mut chunk_len = [0usize; 8];
            let mut chunk_cnt = 0usize;
            let data = self.blackbox.ram_bytes();
            let total = data.len() as u32;
            while chunk_cnt < 8 && self.log_dl.next_ofs < self.log_dl.end_ofs {
                if self.log_dl.next_ofs >= total {
                    chunk_ofs[chunk_cnt] = self.log_dl.next_ofs;
                    chunk_len[chunk_cnt] = 0;
                    chunk_cnt += 1;
                    self.log_dl.active = false;
                    break;
                }
                let rem_req = (self.log_dl.end_ofs - self.log_dl.next_ofs) as usize;
                let rem_buf = (total - self.log_dl.next_ofs) as usize;
                let n = rem_req.min(rem_buf).min(90);
                let s = self.log_dl.next_ofs as usize;
                chunks[chunk_cnt][..n].copy_from_slice(&data[s..s + n]);
                chunk_ofs[chunk_cnt] = self.log_dl.next_ofs;
                chunk_len[chunk_cnt] = n;
                chunk_cnt += 1;
                self.log_dl.next_ofs = self.log_dl.next_ofs.saturating_add(n as u32);
                if self.log_dl.next_ofs >= self.log_dl.end_ofs {
                    self.log_dl.active = false;
                }
            }
            let log_id = self.log_dl.id;
            for i in 0..chunk_cnt {
                let seq = self.next_seq();
                if let Some(n) = encode_log_data(
                    sys_id,
                    1,
                    seq,
                    log_id,
                    chunk_ofs[i],
                    &chunks[i][..chunk_len[i]],
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
        }
    }
}

/// 国际标准大气（ISA）高度（米）换算绝对气压（Pa）
fn isa_pressure_pa(alt_m: f32) -> f32 {
    let clamped = alt_m.clamp(-500.0, 11_000.0);
    101_325.0 * (1.0 - 2.25577e-5 * clamped).powf(5.25588)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_ap_compat::{
        encode_command_long, encode_mavlink_v2, CRC_EXTRA_SET_ATTITUDE_TARGET,
        CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED, MAV_CMD_COMPONENT_ARM_DISARM,
        MSG_ID_SET_ATTITUDE_TARGET, MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
    };

    #[test]
    fn ardu_sitl_arms_takes_off_and_climbs_autonomously_in_guided_mode() {
        let mut sitl = ArduSitl::new(
            1,
            SitlHome::default(),
            PhysicsBackend::Internal(RigidBodyPlant::on_ground_level()),
        );
        // 1. 先稳定 0.5s
        for _ in 0..250 {
            sitl.step_once().unwrap();
        }
        // 2. 通过标准 MAVLink COMMAND_LONG 解锁 + 起飞到 12m
        let mut cmd = [0u8; 64];
        let n = encode_command_long(
            255,
            0,
            1,
            1,
            1,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut cmd,
        )
        .unwrap();
        sitl.handle_inbound_frame(&cmd[..n]);
        assert!(sitl.is_armed());

        let n2 = encode_command_long(
            255,
            0,
            2,
            1,
            1,
            MAV_CMD_NAV_TAKEOFF,
            0,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 12.0],
            &mut cmd,
        )
        .unwrap();
        sitl.handle_inbound_frame(&cmd[..n2]);
        assert_eq!(sitl.mode(), FlightMode::Guided);

        // 3. 推进 10 秒仿真（5000 步）
        for _ in 0..5000 {
            sitl.step_once().unwrap();
        }
        let alt = sitl.altitude_rel_m();
        assert!(
            (alt - 12.0).abs() < 2.5,
            "expected SITL Guided takeoff near 12m, got {alt:.2}m (truth z={:.2})",
            sitl.truth_pos_ned()[2]
        );
        // 验证 DataFlash 黑匣子包含有效 FMT 魔数头
        assert_eq!(&sitl.blackbox.ram_bytes()[0..3], &[0xA3, 0x95, 0x80]);
    }

    #[test]
    fn common_offboard_messages_enter_quaternion_and_local_position_guidance() {
        let mut sitl = ArduSitl::new(
            1,
            SitlHome::default(),
            PhysicsBackend::Internal(RigidBodyPlant::on_ground_level()),
        );
        let mut payload = [0u8; 39];
        payload[0..4].copy_from_slice(&10u32.to_le_bytes());
        payload[4..8].copy_from_slice(&1.0f32.to_le_bytes());
        payload[8..12].copy_from_slice(&0.0f32.to_le_bytes());
        payload[12..16].copy_from_slice(&0.0f32.to_le_bytes());
        payload[16..20].copy_from_slice(&0.0f32.to_le_bytes());
        payload[32..36].copy_from_slice(&0.4f32.to_le_bytes());
        payload[36] = 1;
        payload[37] = 1;
        payload[38] = 0;
        let mut frame = [0u8; 80];
        let n = encode_mavlink_v2(
            255,
            190,
            1,
            MSG_ID_SET_ATTITUDE_TARGET,
            CRC_EXTRA_SET_ATTITUDE_TARGET,
            &payload,
            &mut frame,
        )
        .unwrap();
        sitl.handle_inbound_frame(&frame[..n]);
        assert_eq!(sitl.mode(), FlightMode::GuidedNoGps);
        sitl.step_once().unwrap();
        assert!((sitl.last_target.collective_thrust - 0.4).abs() < 0.05);

        let mut local = [0u8; 53];
        local[0..4].copy_from_slice(&20u32.to_le_bytes());
        local[4..8].copy_from_slice(&5.0f32.to_le_bytes());
        local[8..12].copy_from_slice(&(-2.0f32).to_le_bytes());
        local[12..16].copy_from_slice(&(-3.0f32).to_le_bytes());
        local[50] = 1;
        local[51] = 1;
        local[52] = 1;
        let n2 = encode_mavlink_v2(
            255,
            190,
            2,
            MSG_ID_SET_POSITION_TARGET_LOCAL_NED,
            CRC_EXTRA_SET_POSITION_TARGET_LOCAL_NED,
            &local,
            &mut frame,
        )
        .unwrap();
        sitl.handle_inbound_frame(&frame[..n2]);
        assert_eq!(sitl.mode(), FlightMode::Guided);
        let target = sitl.mode_mgr.guided_pose_se3().translation().raw;
        assert!((target[0] - 5.0).abs() < 1e-5);
        assert!((target[1] + 2.0).abs() < 1e-5);
        assert!((target[2] + 3.0).abs() < 1e-5);
    }
}
