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

mod actuators;
mod blackbox_log;
mod bridge;
mod calibration;
mod commands;
mod config;
mod framing;
mod init;
mod log_transfer;
mod mavlink_rx;
mod mavlink_tx;
mod physics_step;
mod rx_common;
mod rx_mission;
mod rx_params;
mod rx_service;
mod telemetry;
#[cfg(test)]
mod tests;
mod tx_nav;
mod tx_sensors;
mod tx_status;

use std::collections::VecDeque;

use rp_ap_compat::mavftp::MavFtpServer;
use rp_bus::FlightBus;
use rp_control::{AllocationStatus, AttitudeRateSetpoint, CascadedPidController, DynamicAllocator};
use rp_estimator::{EskfCore, ImuFrontend};
use rp_flight_core::{
    Armed, CameraTriggerScheduler, Disarmed, FailsafeArbiter, FlightModeManager,
    MotorTestController, SafetyOutputStage,
};
use rp_logger::BlackboxStore;
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::VehicleClass;

pub use config::{PhysicsBackend, SitlHome};
pub use framing::MavStreamParser;

const SITL_STEP_HZ: u16 = 500;
const SITL_DT_US: u64 = 2_000;
const SITL_DT_S: f32 = 0.002;

#[derive(Copy, Clone, Debug, Default)]
struct LogDownloadJob {
    active: bool,
    id: u16,
    next_ofs: u32,
    end_ofs: u32,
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
