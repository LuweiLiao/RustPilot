//! 时间戳与飞控核心强类型 Topic 消息定义（供录制与确定性回放共享）。

use rp_math::{BodyFrd, DualQuat, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

/// 系统全局单调微秒时间戳（从上电起计数，永不回退）
#[repr(transparent)]
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct TimestampUs(pub u64);

impl TimestampUs {
    #[inline(always)]
    pub const fn as_u64(self) -> u64 {
        self.0
    }

    #[inline(always)]
    pub const fn saturating_sub(self, earlier: Self) -> u64 {
        self.0.saturating_sub(earlier.0)
    }

    #[inline(always)]
    pub fn dt_seconds(self, earlier: Self) -> f32 {
        (self.saturating_sub(earlier) as f32) * 1e-6
    }
}

/// 原始 IMU 采样帧（带硬件采样时间戳与削波标记）
#[derive(Copy, Clone, Debug, Default)]
pub struct ImuSample {
    pub imu_id: u8,
    pub sample_time: TimestampUs,
    pub gyro: Vec3<BodyFrd, RadPerSec>,
    pub accel: Vec3<BodyFrd, Mps2>,
    pub temp_c: f32,
    pub accel_clipped: bool,
}

/// 经标定与动态陷波滤波后的高频 IMU 状态
#[derive(Copy, Clone, Debug, Default)]
pub struct ImuFiltered {
    pub sample_time: TimestampUs,
    pub gyro: Vec3<BodyFrd, RadPerSec>,
    pub accel: Vec3<BodyFrd, Mps2>,
    pub delta_angle_rad: [f32; 3],
    pub delta_vel_mps: [f32; 3],
    pub delta_dt_s: f32,
    pub healthy: bool,
}

/// 刚体 6-DOF $SE(3)$ 统一位姿与机体旋量快照（对偶四元数 + 机体角速度/线速度）
#[derive(Copy, Clone, Debug, Default)]
pub struct RigidBodyPose6D {
    pub pose_b2n: DualQuat<BodyFrd, WorldNed>,
    pub omega_body: Vec3<BodyFrd, RadPerSec>,
    pub vel_body: Vec3<BodyFrd, Mps>,
}

/// 估计器输出的载具全状态快照（内部原生采用单位四元数 $SO(3)$ 与对偶四元数 $SE(3)$，零欧拉角奇点）
#[derive(Copy, Clone, Debug, Default)]
pub struct VehicleState {
    pub timestamp: TimestampUs,
    pub att_b2n: Quat<BodyFrd, WorldNed>,
    pub gyro_body: Vec3<BodyFrd, RadPerSec>,
    pub pos_ned: Vec3<WorldNed, Meters>,
    pub vel_ned: Vec3<WorldNed, Mps>,
    pub airspeed_mps: Option<f32>,
    pub active_ekf_lane: u8,
    pub attitude_healthy: bool,
    pub position_healthy: bool,
}

impl VehicleState {
    /// 获取载具当前 $SE(3)$ 单位对偶四元数位姿（`BodyFrd -> WorldNed`）
    #[inline]
    pub fn pose_b2n(&self) -> DualQuat<BodyFrd, WorldNed> {
        DualQuat::from_rotation_translation(self.att_b2n, self.pos_ned)
    }

    /// 原子写入 $SE(3)$ 单位对偶四元数位姿，同步更新 `att_b2n` 与 `pos_ned`
    #[inline]
    pub fn set_pose_b2n(&mut self, pose: DualQuat<BodyFrd, WorldNed>) {
        let norm = pose.normalized();
        self.att_b2n = norm.rotation();
        self.pos_ned = norm.translation();
    }

    /// 机体坐标系线速度 $\mathbf{v}_b = R^T \mathbf{v}_{\text{ned}}$
    #[inline]
    pub fn vel_body(&self) -> Vec3<BodyFrd, Mps> {
        self.att_b2n.inverse().transform(self.vel_ned)
    }

    /// 机体 Z 轴（推力反方向）在 NED 世界系下的单位向量（无三角函数）
    #[inline(always)]
    pub fn body_z_ned(&self) -> [f32; 3] {
        self.att_b2n.body_z_in_to()
    }

    /// 构造完整的 6-DOF 刚体位姿与机体旋量快照（供 $SE(3)$ 控制器直接使用）
    #[inline]
    pub fn pose_6d(&self) -> RigidBodyPose6D {
        RigidBodyPose6D {
            pose_b2n: self.pose_b2n(),
            omega_body: self.gyro_body,
            vel_body: self.vel_body(),
        }
    }
}

/// 归一化遥控器输入（[-1.0, 1.0]，油门 [0.0, 1.0]）
#[derive(Copy, Clone, Debug, Default)]
pub struct RcInput {
    pub timestamp: TimestampUs,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub throttle: f32,
    pub aux: [f32; 12],
    pub failsafe: bool,
    pub link_quality: u8,
}

/// 16 路标准执行器输出指令（PWM 微秒或标准归一化值）
#[derive(Copy, Clone, Debug)]
pub struct ActuatorCommand {
    pub timestamp: TimestampUs,
    pub armed: bool,
    /// 标准化输出 [0.0..=1.0]（电机）或 [-1.0..=1.0]（舵面/倾转角）
    pub normalized: [f32; 16],
    /// 映射至 ArduPilot SERVO1..SERVO16 风格的 PWM 微秒值（1000..=2000）
    pub pwm_us: [u16; 16],
}

impl Default for ActuatorCommand {
    fn default() -> Self {
        Self {
            timestamp: TimestampUs(0),
            armed: false,
            normalized: [0.0; 16],
            pwm_us: [1000; 16],
        }
    }
}

/// 电池状态快照
#[derive(Copy, Clone, Debug, Default)]
pub struct BatteryStatus {
    pub timestamp: TimestampUs,
    pub voltage_v: f32,
    pub current_a: f32,
    pub remaining_pct: u8,
    pub healthy: bool,
}

/// 静态集中式飞控状态总线（Sans-I/O 确定性步进与回放载体）
#[derive(Clone, Debug, Default)]
pub struct FlightBus {
    pub imu_raw: ImuSample,
    pub imu_filtered: ImuFiltered,
    pub state: VehicleState,
    pub rc: RcInput,
    pub actuators: ActuatorCommand,
    pub battery: BatteryStatus,
}
