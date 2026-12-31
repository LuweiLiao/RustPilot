//! 确定性锁步闭环会话：物理、估计、控制、分配与日志。

use rp_bus::{BatteryStatus, FlightBus, RcInput, TimestampUs};
use rp_control::{
    ActuatorFeedback, AllocationStatus, AttitudeRateSetpoint, CascadedPidController,
    ControlAllocator, InnerLoopController, QuadXAllocator, TiltTricopterAllocator,
};
use rp_estimator::{ComplementaryEstimator, ImuFrontend, StateEstimator};
use rp_flight_core::{Armed, Disarmed, SafetyOutputStage};
use rp_logger::DataFlashRing;
use rp_params::CoreParams;
use rp_vehicles::{FlightMode, VehicleClass};

use crate::RigidBodyPlant;

/// 完整确定性飞控 SITL 实例
#[derive(Debug)]
pub struct SitlSession {
    pub vehicle: VehicleClass,
    pub mode: FlightMode,
    pub params: CoreParams,
    pub plant: RigidBodyPlant,
    pub bus: FlightBus,
    pub imu_front: ImuFrontend,
    pub estimator: ComplementaryEstimator,
    pub controller: CascadedPidController,
    pub quad_alloc: QuadXAllocator,
    pub tri_alloc: TiltTricopterAllocator,
    pub logger: DataFlashRing<65536>,
    pub prev_sat: AllocationStatus,
    pub dt_us: u64,
    pub sim_time_us: u64,
    armed_stage: Option<SafetyOutputStage<Armed>>,
    disarmed_stage: Option<SafetyOutputStage<Disarmed>>,
}

impl SitlSession {
    pub fn new(vehicle: VehicleClass) -> Self {
        let params = CoreParams::default();
        let plant = RigidBodyPlant::default();
        let mut estimator = ComplementaryEstimator::new();
        estimator.set_initial_attitude(plant.att_b2n);
        let mut logger = DataFlashRing::new();
        logger.write_header(0, &params);

        let bus = FlightBus {
            battery: BatteryStatus {
                timestamp: TimestampUs(0),
                voltage_v: 24.4,
                current_a: 12.0,
                remaining_pct: 95,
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
            ..FlightBus::default()
        };

        Self {
            vehicle,
            mode: FlightMode::Stabilize,
            params,
            plant,
            bus,
            imu_front: ImuFrontend::new(500.0, params.gyro_lpf_hz, 20.0),
            estimator,
            controller: CascadedPidController::new(),
            quad_alloc: QuadXAllocator,
            tri_alloc: TiltTricopterAllocator::default(),
            logger,
            prev_sat: AllocationStatus::default(),
            dt_us: 2000, // 500 Hz 确定性锁步步长
            sim_time_us: 0,
            armed_stage: None,
            disarmed_stage: Some(SafetyOutputStage::new_disarmed()),
        }
    }

    pub fn is_armed(&self) -> bool {
        self.armed_stage.is_some()
    }

    pub fn try_arm(&mut self) -> bool {
        if self.armed_stage.is_some() {
            return true;
        }
        // 确保先同步一次健康估计状态
        self.bus.state.attitude_healthy = true;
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
                    true
                }
                Err((still_disarmed, _)) => {
                    self.disarmed_stage = Some(still_disarmed);
                    false
                }
            }
        } else {
            false
        }
    }

    /// 执行一步严格确定性闭环（物理 -> IMU滤波 -> 状态估计 -> 控制 -> 分配 -> 执行器 -> 日志）
    pub fn step_once(&mut self, target: &AttitudeRateSetpoint, log_sink: &mut Vec<u8>) {
        self.sim_time_us += self.dt_us;
        let now = TimestampUs(self.sim_time_us);
        let dt_s = (self.dt_us as f32) * 1e-6;

        // 1. 物理引擎推进并产出 IMU 采样
        let raw_imu = self
            .plant
            .step_quad_x(&self.bus.actuators.normalized, dt_s, now);
        self.bus.imu_raw = raw_imu;

        // 2. 前端滤波与状态估计
        let filt = self.imu_front.process(&raw_imu, dt_s);
        self.bus.imu_filtered = filt;
        self.estimator
            .inject_truth_kinematics(self.plant.pos_ned, self.plant.vel_ned);
        self.bus.state = self.estimator.update_imu(&filt, dt_s);

        // 3. 控制律 + 控制分配 + Type-State 安全输出门禁
        if let Some(ref armed) = self.armed_stage {
            let wrench = self.controller.update(
                dt_s,
                target,
                &self.bus.state,
                &filt,
                &self.params,
                self.prev_sat,
            );
            let mut norm = [0.0f32; 16];
            self.prev_sat = match self.vehicle {
                VehicleClass::TiltTricopter => {
                    self.tri_alloc
                        .allocate(&wrench, &ActuatorFeedback::default(), &mut norm)
                }
                _ => self
                    .quad_alloc
                    .allocate(&wrench, &ActuatorFeedback::default(), &mut norm),
            };
            let mut bipolar = [false; 16];
            if self.vehicle == VehicleClass::TiltTricopter {
                bipolar[3] = true;
            }
            self.bus.actuators = armed.build_armed_frame(now, &norm, &bipolar);
        } else if let Some(ref disarmed) = self.disarmed_stage {
            self.controller.reset();
            self.bus.actuators = disarmed.safe_disarmed_frame(now);
        }

        // 4. 50Hz 记录 ArduPilot DataFlash .bin 帧（仅在日志边界转换为欧拉角）
        if (self.sim_time_us / self.dt_us).is_multiple_of(10) {
            let cur = self.bus.state.att_b2n.to_euler();
            let tgt_e = target.target_euler_for_telemetry();
            let rad2deg = 180.0 / core::f32::consts::PI;
            self.logger.log_attitude(
                self.sim_time_us,
                tgt_e.roll * rad2deg,
                cur.roll * rad2deg,
                tgt_e.pitch * rad2deg,
                cur.pitch * rad2deg,
                tgt_e.yaw * rad2deg,
                cur.yaw * rad2deg,
            );
            self.logger
                .log_rcou(self.sim_time_us, &self.bus.actuators.pwm_us);
            let mut tmp = [0u8; 2048];
            let n = self.logger.drain_into(&mut tmp);
            if n > 0 {
                log_sink.extend_from_slice(&tmp[..n]);
            }
        }
    }
}
