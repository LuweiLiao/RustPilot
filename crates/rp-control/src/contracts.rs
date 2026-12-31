//! 单一职责：内环控制器与控制分配器之间的公共契约（设定值、广义力、反馈、trait、电机怠速缩放）。

use rp_bus::{ImuFiltered, VehicleState};
use rp_math::{clamp_f32, BodyFrd, EulerRpy, Quat, WorldNed};
use rp_params::CoreParams;

/// 姿态外环控制律模式（全部原生运行于 $SO(3)$ 四元数流形，零欧拉角转换与万向节锁）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum AttitudeControlMode {
    /// 倾角优先解耦四元数控制（多旋翼/VTOL 默认：优先沿最短大圆弧对齐推力轴，大倾角/倒飞自动衰减偏航权重）
    #[default]
    TiltPrioritizedSo3,
    /// 全姿态几何 $SO(3)$ 李代数控制（尾座式/6-DOF/全姿态特技：三轴等权沿最短测地线收敛）
    GeometricSo3,
    /// 纯角速率控制（Acro 全姿态 360° 翻滚/筋斗：关闭角度外环，直接追踪机体角速率）
    RateOnly,
}

/// 统一姿态/角速率目标（制导层输出 -> 内环控制器输入，原生单位四元数 $SO(3)$）
#[derive(Copy, Clone, Debug)]
pub struct AttitudeRateSetpoint {
    /// 目标姿态单位四元数（`BodyFrd -> WorldNed`，无万向节锁）
    pub target_att: Quat<BodyFrd, WorldNed>,
    /// 机体三轴前馈角速率 `[wx, wy, wz]`（rad/s）
    pub target_rate_ff: [f32; 3],
    /// 姿态外环控制模式（默认 `TiltPrioritizedSo3`）
    pub attitude_mode: AttitudeControlMode,
    /// `TiltPrioritizedSo3` 偏航权重 `[0.0..=1.0]`（默认 `1.0`，大倾角下自动叠加 $\cos(\theta_{\text{tilt}}/2)$ 衰减）
    pub yaw_weight: f32,
    /// 集体升力推力 `[0.0..=1.0]`（多旋翼/直升机 `-body_z` 推力）
    pub collective_thrust: f32,
    /// 前向推力 `[0.0..=1.0]`（固定翼/VTOL/车船 `+body_x` 推力）
    pub forward_thrust: f32,
    /// 机体三轴直接力前馈 `[Fx(+前), Fy(+右), Fz(+上)]`（全驱动 6-DOF 载具使用）
    pub force_body_ff: [f32; 3],
    /// 倾转机构目标角度（弧度）或 VTOL 过渡权重
    pub tilt_angle_rad: f32,
}

impl AttitudeRateSetpoint {
    /// 零推力安全初始目标（可用于 `const static` 初始化）
    pub const fn zero() -> Self {
        Self {
            target_att: Quat::identity(),
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust: 0.0,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    /// 由期望单位四元数与集体推力快速构造目标
    pub const fn from_quat(target_att: Quat<BodyFrd, WorldNed>, collective_thrust: f32) -> Self {
        Self {
            target_att,
            target_rate_ff: [0.0; 3],
            attitude_mode: AttitudeControlMode::TiltPrioritizedSo3,
            yaw_weight: 1.0,
            collective_thrust,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    /// 构造纯角速率控制目标（Acro 模式）
    pub const fn rate_only(target_rate_ff: [f32; 3], collective_thrust: f32) -> Self {
        Self {
            target_att: Quat::identity(),
            target_rate_ff,
            attitude_mode: AttitudeControlMode::RateOnly,
            yaw_weight: 1.0,
            collective_thrust,
            forward_thrust: 0.0,
            force_body_ff: [0.0; 3],
            tilt_angle_rad: 0.0,
        }
    }

    /// 仅供外部遥测/黑匣子显示边界转换的等效欧拉角（禁止在控制环内部使用）
    #[inline]
    pub fn target_euler_for_telemetry(&self) -> EulerRpy {
        self.target_att.to_euler()
    }
}

impl Default for AttitudeRateSetpoint {
    fn default() -> Self {
        Self::zero()
    }
}

/// 机体坐标系广义力与力矩需求（内环控制器输出 -> 控制分配器输入）
#[derive(Copy, Clone, Debug, Default)]
pub struct ControlWrench {
    /// 机体三轴归一化期望力 `[Fx, Fy, Fz]`（常规旋翼主要使用 `Fz` 代表总推力）
    pub force_body: [f32; 3],
    /// 机体三轴归一化期望力矩 `[Roll, Pitch, Yaw]`，范围 `[-1.0..=1.0]`
    pub torque_body: [f32; 3],
    /// 附加自由度（如倾转角参考、襟翼、总距、起落架）
    pub aux: [f32; 4],
}

/// 执行器反馈与健康掩码（供动态效率矩阵 $B(\alpha)$ 与单发重构使用）
#[derive(Copy, Clone, Debug)]
pub struct ActuatorFeedback {
    pub tilt_angles_rad: [f32; 4],
    pub motor_rpm: [f32; 16],
    pub healthy_mask: u16,
}

impl Default for ActuatorFeedback {
    fn default() -> Self {
        Self {
            tilt_angles_rad: [0.0; 4],
            motor_rpm: [0.0; 16],
            healthy_mask: 0xFFFF,
        }
    }
}

/// 控制分配饱和状态标志（反馈给内环执行抗积分饱和 Anti-Windup）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AllocationStatus {
    pub thrust_saturated: bool,
    pub roll_saturated: bool,
    pub pitch_saturated: bool,
    pub yaw_saturated: bool,
}

/// 内环动力学控制器插槽（支持级联 PID / INDI / ADRC-ESO / DOB 无缝插拔）
pub trait InnerLoopController {
    fn reset(&mut self);
    fn update(
        &mut self,
        dt_s: f32,
        target: &AttitudeRateSetpoint,
        state: &VehicleState,
        imu: &ImuFiltered,
        params: &CoreParams,
        prev_sat: AllocationStatus,
    ) -> ControlWrench;
}

/// 广义控制分配器插槽（支持多旋翼矩阵、动态倾转、气动舵面、斜盘、6-DOF 水下、实时 QP）
pub trait ControlAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus;
}

/// 默认 ArduPilot 兼容电调解锁怠速（`MOT_SPIN_ARM` = 8%，对应 PWM ~1080 μs / DShot ~208）
pub const DEFAULT_MOT_SPIN_ARM: f32 = 0.08;

/// 默认 ArduPilot 兼容空中最小转速（`MOT_SPIN_MIN` = 12%，防止高机动时电机空中停转失步）
pub const DEFAULT_MOT_SPIN_MIN: f32 = 0.12;

/// 对多旋翼已解锁电机输出施加 ArduPilot 风格的地面怠速与空中最小推力缩放：
/// - 地面怠速（`collective_thrust < 0.05`）：所有电机平滑维持 `spin_arm` 怠速，避免机身在地面因倾斜打翻；
/// - 空中飞行（`collective_thrust >= 0.05`）：将 `[0.0..=1.0]` 线性映射至 `[spin_min..=1.0]`，防止空中停桨失步。
pub fn apply_multicopter_idle_scaling(
    motor_count: usize,
    collective_thrust: f32,
    out_actuators: &mut [f32; 16],
    spin_arm: f32,
    spin_min: f32,
) {
    apply_multicopter_idle_scaling_with_ground_state(
        motor_count,
        collective_thrust,
        out_actuators,
        spin_arm,
        spin_min,
        true,
    );
}

/// Apply idle scaling while preserving stabilization headroom in flight.
pub fn apply_multicopter_idle_scaling_with_ground_state(
    motor_count: usize,
    collective_thrust: f32,
    out_actuators: &mut [f32; 16],
    spin_arm: f32,
    spin_min: f32,
    on_ground: bool,
) {
    let n = motor_count.min(16);
    let arm_idle = clamp_f32(spin_arm, 0.0, 0.30);
    let min_fly = clamp_f32(spin_min.max(arm_idle), 0.0, 0.35);
    if on_ground && collective_thrust < 0.05 {
        for slot in out_actuators.iter_mut().take(n) {
            *slot = arm_idle;
        }
    } else {
        let span = 1.0 - min_fly;
        for slot in out_actuators.iter_mut().take(n) {
            let v = clamp_f32(*slot, 0.0, 1.0);
            *slot = min_fly + v * span;
        }
    }
}
