#![forbid(unsafe_code)]

//! RustPilot 确定性锁步 SITL 引擎（Bit-Exact Lockstep Simulation）。
//!
//! 直接复用与 STM32/i.MX RT/GD32 相同的 `no_std` 估计器、控制器、控制分配器、安全解锁门禁与日志编码器，
//! 在主机 PC / Linux CI 上实现千倍速确定性回归测试与 MAVLink v2 UDP 实时联调。

pub mod ardu_sitl;
pub mod json_backend;

use rp_bus::{BatteryStatus, FlightBus, ImuSample, RcInput, TimestampUs};
use rp_control::{
    ActuatorFeedback, AllocationStatus, AttitudeRateSetpoint, CascadedPidController,
    ControlAllocator, InnerLoopController, QuadXAllocator, TiltTricopterAllocator,
};
use rp_estimator::{ComplementaryEstimator, ImuFrontend, StateEstimator};
use rp_flight_core::{Armed, Disarmed, SafetyOutputStage};
use rp_logger::DataFlashRing;
use rp_math::{clamp_f32, BodyFrd, EulerRpy, Mps, Mps2, Meters, Quat, RadPerSec, Vec3, WorldNed};
use rp_params::CoreParams;
use rp_vehicles::{FlightMode, VehicleClass};

/// 简化确定性 6-DOF 刚体动力学模型（用于 Phase 1 姿态/角速率/分配器闭环回归）
#[derive(Clone, Debug)]
pub struct RigidBodyPlant {
    pub att_b2n: Quat<BodyFrd, WorldNed>,
    pub omega_body: Vec3<BodyFrd, RadPerSec>,
    pub pos_ned: Vec3<WorldNed, Meters>,
    pub vel_ned: Vec3<WorldNed, Mps>,
    pub mass_kg: f32,
    pub inertia_diag: [f32; 3],
    pub max_total_thrust_n: f32,
    pub max_torque_nm: [f32; 3],
}

impl Default for RigidBodyPlant {
    fn default() -> Self {
        Self {
            att_b2n: Quat::from_euler(EulerRpy {
                roll: 0.25,  // 初始带 14.3° 横滚扰动，验证闭环收敛
                pitch: -0.20, // 初始带 -11.5° 俯仰扰动
                yaw: 0.0,
            }),
            omega_body: Vec3::zero(),
            pos_ned: Vec3::zero(),
            vel_ned: Vec3::zero(),
            mass_kg: 1.5,
            inertia_diag: [0.025, 0.025, 0.045],
            max_total_thrust_n: 30.0,
            max_torque_nm: [2.4, 2.4, 1.2],
        }
    }
}

impl RigidBodyPlant {
    /// 水平停放于地面原点的初始状态（用于 ArduPilot SITL 与 Renode 联合仿真）
    pub fn on_ground_level() -> Self {
        Self {
            att_b2n: Quat::identity(),
            omega_body: Vec3::zero(),
            pos_ned: Vec3::zero(),
            vel_ned: Vec3::zero(),
            ..Self::default()
        }
    }

    /// 带线形空气阻尼的 6-DOF Quad-X 刚体动力学步进（用于 Guided/Auto/RTL 导航与 JSON 物理服务）
    pub fn step_quad_x_with_drag(
        &mut self,
        motors: &[f32; 16],
        dt_s: f32,
        now: TimestampUs,
    ) -> ImuSample {
        let m1 = clamp_f32(motors[0], 0.0, 1.0); // FR
        let m2 = clamp_f32(motors[1], 0.0, 1.0); // RL
        let m3 = clamp_f32(motors[2], 0.0, 1.0); // FL
        let m4 = clamp_f32(motors[3], 0.0, 1.0); // RR

        let avg_t = 0.25 * (m1 + m2 + m3 + m4);
        let total_thrust_n = avg_t * self.max_total_thrust_n;

        let roll_cmd = 0.5 * ((m3 + m2) - (m1 + m4));
        let pitch_cmd = 0.5 * ((m1 + m3) - (m2 + m4));
        let yaw_cmd = 0.5 * ((m1 + m2) - (m3 + m4));

        // 地面摩擦阻尼：着陆低油门时快速收敛姿态角速度，防止地面抖动
        let on_ground_now = self.pos_ned.z() >= -1e-3 && total_thrust_n < self.mass_kg * 9.80665;
        let damp = if on_ground_now { 0.40 } else { 0.12 };
        let alpha = [
            (roll_cmd * self.max_torque_nm[0] - damp * self.omega_body.x()) / self.inertia_diag[0],
            (pitch_cmd * self.max_torque_nm[1] - damp * self.omega_body.y()) / self.inertia_diag[1],
            (yaw_cmd * self.max_torque_nm[2] - damp * self.omega_body.z()) / self.inertia_diag[2],
        ];
        if on_ground_now {
            // 停放地面时保持水平接触
            let e = self.att_b2n.to_euler();
            self.omega_body = Vec3::zero();
            self.att_b2n = Quat::from_euler(EulerRpy {
                roll: 0.0,
                pitch: 0.0,
                yaw: e.yaw,
            });
        } else {
            self.omega_body = Vec3::new(
                self.omega_body.x() + alpha[0] * dt_s,
                self.omega_body.y() + alpha[1] * dt_s,
                self.omega_body.z() + alpha[2] * dt_s,
            );
            self.att_b2n = self.att_b2n.integrate_body_rate(self.omega_body, dt_s);
        }

        let thrust_body: Vec3<BodyFrd, Mps2> = Vec3::new(0.0, 0.0, -total_thrust_n / self.mass_kg);
        let specific_ned = self.att_b2n.transform(thrust_body);
        let gravity_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, 9.80665);
        // 线性气动阻力（使水平速度/悬停阻尼自然真实）
        let drag_coeff = 0.45 / self.mass_kg;
        let acc_ned = Vec3::<WorldNed, Mps2>::new(
            specific_ned.x() + gravity_ned.x() - drag_coeff * self.vel_ned.x(),
            specific_ned.y() + gravity_ned.y() - drag_coeff * self.vel_ned.y(),
            specific_ned.z() + gravity_ned.z() - drag_coeff * self.vel_ned.z(),
        );

        self.vel_ned = Vec3::new(
            self.vel_ned.x() + acc_ned.x() * dt_s,
            self.vel_ned.y() + acc_ned.y() * dt_s,
            self.vel_ned.z() + acc_ned.z() * dt_s,
        );
        self.pos_ned = Vec3::new(
            self.pos_ned.x() + self.vel_ned.x() * dt_s,
            self.pos_ned.y() + self.vel_ned.y() * dt_s,
            self.pos_ned.z() + self.vel_ned.z() * dt_s,
        );

        if self.pos_ned.z() > 0.0 {
            self.pos_ned = Vec3::new(self.pos_ned.x(), self.pos_ned.y(), 0.0);
            if self.vel_ned.z() > 0.0 {
                self.vel_ned = Vec3::new(self.vel_ned.x() * 0.7, self.vel_ned.y() * 0.7, 0.0);
            }
        }

        let on_ground = self.pos_ned.z() >= -1e-4 && total_thrust_n < self.mass_kg * 9.80665;
        let measured_specific_body = if on_ground {
            self.att_b2n
                .inverse()
                .transform(Vec3::<WorldNed, Mps2>::new(0.0, 0.0, -9.80665))
        } else {
            thrust_body
        };

        ImuSample {
            imu_id: 0,
            sample_time: now,
            gyro: self.omega_body,
            accel: measured_specific_body,
            temp_c: 36.5,
            accel_clipped: false,
        }
    }

    /// 根据 4 路 Quad-X 标准化推力指令推进物理状态并生成合成 IMU 读数
    pub fn step_quad_x(&mut self, motors: &[f32; 16], dt_s: f32, now: TimestampUs) -> ImuSample {
        let m1 = clamp_f32(motors[0], 0.0, 1.0); // FR
        let m2 = clamp_f32(motors[1], 0.0, 1.0); // RL
        let m3 = clamp_f32(motors[2], 0.0, 1.0); // FL
        let m4 = clamp_f32(motors[3], 0.0, 1.0); // RR

        let avg_t = 0.25 * (m1 + m2 + m3 + m4);
        let total_thrust_n = avg_t * self.max_total_thrust_n;

        // 对应 QuadXAllocator 的力矩方向：M3+M2 产生正滚转，M1+M3 产生正俯仰，M1+M2 产生正偏航
        let roll_cmd = 0.5 * ((m3 + m2) - (m1 + m4));
        let pitch_cmd = 0.5 * ((m1 + m3) - (m2 + m4));
        let yaw_cmd = 0.5 * ((m1 + m2) - (m3 + m4));

        // 一阶阻尼 + 刚体力矩角加速度
        let damp = 0.08;
        let alpha = [
            (roll_cmd * self.max_torque_nm[0] - damp * self.omega_body.x()) / self.inertia_diag[0],
            (pitch_cmd * self.max_torque_nm[1] - damp * self.omega_body.y()) / self.inertia_diag[1],
            (yaw_cmd * self.max_torque_nm[2] - damp * self.omega_body.z()) / self.inertia_diag[2],
        ];
        self.omega_body = Vec3::new(
            self.omega_body.x() + alpha[0] * dt_s,
            self.omega_body.y() + alpha[1] * dt_s,
            self.omega_body.z() + alpha[2] * dt_s,
        );
        self.att_b2n = self.att_b2n.integrate_body_rate(self.omega_body, dt_s);

        let thrust_body: Vec3<BodyFrd, Mps2> = Vec3::new(0.0, 0.0, -total_thrust_n / self.mass_kg);
        let specific_ned = self.att_b2n.transform(thrust_body);
        let gravity_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, 9.80665);
        let acc_ned = specific_ned + gravity_ned;

        self.vel_ned = Vec3::new(
            self.vel_ned.x() + acc_ned.x() * dt_s,
            self.vel_ned.y() + acc_ned.y() * dt_s,
            self.vel_ned.z() + acc_ned.z() * dt_s,
        );
        self.pos_ned = Vec3::new(
            self.pos_ned.x() + self.vel_ned.x() * dt_s,
            self.pos_ned.y() + self.vel_ned.y() * dt_s,
            self.pos_ned.z() + self.vel_ned.z() * dt_s,
        );

        // 地面接触简易约束（z <= 0 为地面以上，NED 向下为正）
        if self.pos_ned.z() > 0.0 {
            self.pos_ned = Vec3::new(self.pos_ned.x(), self.pos_ned.y(), 0.0);
            if self.vel_ned.z() > 0.0 {
                self.vel_ned = Vec3::new(self.vel_ned.x(), self.vel_ned.y(), 0.0);
            }
        }

        // 加速度计测量机体比力（当平放地面支撑时比力为 -g）
        let on_ground = self.pos_ned.z() >= -1e-4 && total_thrust_n < self.mass_kg * 9.80665;
        let measured_specific_body = if on_ground {
            self.att_b2n
                .inverse()
                .transform(Vec3::<WorldNed, Mps2>::new(0.0, 0.0, -9.80665))
        } else {
            thrust_body
        };

        ImuSample {
            imu_id: 0,
            sample_time: now,
            gyro: self.omega_body,
            accel: measured_specific_body,
            temp_c: 38.0,
            accel_clipped: false,
        }
    }
}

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
        estimator.set_initial_euler(plant.att_b2n.to_euler());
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
        let raw_imu = self.plant.step_quad_x(&self.bus.actuators.normalized, dt_s, now);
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

        // 4. 50Hz 记录 ArduPilot DataFlash .bin 帧
        if (self.sim_time_us / self.dt_us).is_multiple_of(10) {
            let cur = self.bus.state.att_b2n.to_euler();
            let rad2deg = 180.0 / core::f32::consts::PI;
            self.logger.log_attitude(
                self.sim_time_us,
                target.target_euler.roll * rad2deg,
                cur.roll * rad2deg,
                target.target_euler.pitch * rad2deg,
                cur.pitch * rad2deg,
                target.target_euler.yaw * rad2deg,
                cur.yaw * rad2deg,
            );
            self.logger.log_rcou(self.sim_time_us, &self.bus.actuators.pwm_us);
            let mut tmp = [0u8; 2048];
            let n = self.logger.drain_into(&mut tmp);
            if n > 0 {
                log_sink.extend_from_slice(&tmp[..n]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sitl_is_bit_exact_deterministic_and_stabilizes_attitude() {
        let run = || {
            let mut sim = SitlSession::new(VehicleClass::QuadCopter);
            assert!(sim.try_arm());
            let mut bin = Vec::new();
            let target = AttitudeRateSetpoint {
                target_euler: EulerRpy {
                    roll: 0.0,
                    pitch: 0.0,
                    yaw: 0.0,
                },
                target_rate_ff: [0.0; 3],
                collective_thrust: 0.50,
                forward_thrust: 0.0,
                tilt_angle_rad: 0.0,
            };
            for _ in 0..1500 {
                sim.step_once(&target, &mut bin);
            }
            (sim.bus.state.att_b2n.to_euler(), bin)
        };

        let (rpy1, bin1) = run();
        let (rpy2, bin2) = run();

        // 1. 严格位级确定性：两次运行输出的姿态比特与整个 DataFlash .bin 字节流完全一致
        assert_eq!(rpy1.roll.to_bits(), rpy2.roll.to_bits());
        assert_eq!(rpy1.pitch.to_bits(), rpy2.pitch.to_bits());
        assert_eq!(bin1, bin2);

        // 2. 初始 14.3° / -11.5° 姿态扰动在 3 秒内收敛至 < 1.5°
        assert!(rpy1.roll.abs() < 0.03, "roll failed to stabilize: {}", rpy1.roll);
        assert!(rpy1.pitch.abs() < 0.03, "pitch failed to stabilize: {}", rpy1.pitch);
        assert!(bin1.len() > 1024);
    }
}
