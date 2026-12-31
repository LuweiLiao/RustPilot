//! Quad-X 刚体动力学步进。

use rp_bus::{ImuSample, TimestampUs};
use rp_math::{clamp_f32, BodyFrd, Mps2, Vec3, WorldNed};

use crate::RigidBodyPlant;

impl RigidBodyPlant {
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
            // 停放地面时保持水平接触并保留水平航向（纯四元数，零欧拉角转换）
            self.omega_body = Vec3::zero();
            self.att_b2n = self.att_b2n.yaw_only();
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

        self.sense_imu(total_thrust_n, thrust_body, now, 36.5)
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

        self.sense_imu(total_thrust_n, thrust_body, now, 38.0)
    }
}
