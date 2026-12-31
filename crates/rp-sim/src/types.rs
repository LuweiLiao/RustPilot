//! 刚体对象的状态、物理参数与初始工况。

use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Quat, RadPerSec, Vec3, WorldNed};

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
                roll: 0.25,   // 初始带 14.3° 横滚扰动，验证闭环收敛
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
}
