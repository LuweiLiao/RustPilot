//! 多旋翼水平级联制导：位置 -> 速度 -> 推力矢量四元数 / 滚转俯仰倾角。

mod altitude;

use super::GRAVITY_MPS2;
use rp_math::{clamp_f32, BodyFrd, Quat, WorldNed};

/// 多旋翼导航与高度外环配置
#[derive(Copy, Clone, Debug)]
pub struct MulticopterNavConfig {
    pub pos_kp: f32,
    pub vel_kp: f32,
    pub vel_ki: f32,
    pub vel_kd: f32,
    pub max_tilt_rad: f32,
    pub alt_kp: f32,
    pub climb_kp: f32,
    pub climb_ki: f32,
    pub climb_kd: f32,
    pub max_climb_mps: f32,
    pub max_descent_mps: f32,
    pub hover_throttle_init: f32,
    pub hover_throttle_min: f32,
    pub hover_throttle_max: f32,
    pub hover_learn_tc_s: f32,
}

impl Default for MulticopterNavConfig {
    fn default() -> Self {
        Self {
            pos_kp: 1.0,
            vel_kp: 1.8,
            vel_ki: 0.25,
            vel_kd: 0.12,
            max_tilt_rad: 0.52, // ~30 deg
            alt_kp: 1.2,
            climb_kp: 0.22,
            climb_ki: 0.08,
            climb_kd: 0.02,
            max_climb_mps: 3.0,
            max_descent_mps: 2.0,
            hover_throttle_init: 0.50,
            hover_throttle_min: 0.20,
            hover_throttle_max: 0.80,
            hover_learn_tc_s: 5.0,
        }
    }
}

/// 多旋翼级联位置/速度/高度控制器（支持悬停油门在线自适应与抗饱和）
#[derive(Copy, Clone, Debug)]
pub struct MulticopterNavController {
    pub config: MulticopterNavConfig,
    vel_int_ne: [f32; 2],
    prev_vel_ne: [f32; 2],
    vel_init: bool,
    climb_int: f32,
    prev_climb: f32,
    climb_init: bool,
    hover_throttle: f32,
}

impl Default for MulticopterNavController {
    fn default() -> Self {
        Self::new(MulticopterNavConfig::default())
    }
}

impl MulticopterNavController {
    pub fn new(config: MulticopterNavConfig) -> Self {
        let hover = clamp_f32(
            config.hover_throttle_init,
            config.hover_throttle_min,
            config.hover_throttle_max,
        );
        Self {
            config,
            vel_int_ne: [0.0; 2],
            prev_vel_ne: [0.0; 2],
            vel_init: false,
            climb_int: 0.0,
            prev_climb: 0.0,
            climb_init: false,
            hover_throttle: hover,
        }
    }

    pub fn reset(&mut self) {
        self.vel_int_ne = [0.0; 2];
        self.prev_vel_ne = [0.0; 2];
        self.vel_init = false;
        self.climb_int = 0.0;
        self.prev_climb = 0.0;
        self.climb_init = false;
    }

    #[inline(always)]
    pub const fn hover_throttle(&self) -> f32 {
        self.hover_throttle
    }

    /// 无欧拉角水平位置环（Pos -> Vel -> NED 期望水平加速度 `[acc_n, acc_e]`，圆锥倾角饱和 + 抗积分饱和）
    pub fn update_horizontal_pos_accel_ned(
        &mut self,
        dt_s: f32,
        target_ne: [f32; 2],
        pos_ne: [f32; 2],
        vel_ne: [f32; 2],
        max_speed_mps: f32,
    ) -> [f32; 2] {
        let err_n = target_ne[0] - pos_ne[0];
        let err_e = target_ne[1] - pos_ne[1];
        let mut vn_des = err_n * self.config.pos_kp;
        let mut ve_des = err_e * self.config.pos_kp;
        let speed = libm::sqrtf(vn_des * vn_des + ve_des * ve_des);
        let vmax = max_speed_mps.max(0.5);
        if speed > vmax {
            let s = vmax / speed;
            vn_des *= s;
            ve_des *= s;
        }
        self.update_horizontal_vel_accel_ned(dt_s, [vn_des, ve_des], vel_ne)
    }

    /// 无欧拉角水平速度环（Vel -> NED 期望水平加速度 `[acc_n, acc_e]`，圆锥推力倾角限幅）
    pub fn update_horizontal_vel_accel_ned(
        &mut self,
        dt_s: f32,
        vel_des_ne: [f32; 2],
        vel_ne: [f32; 2],
    ) -> [f32; 2] {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let err_n = vel_des_ne[0] - vel_ne[0];
        let err_e = vel_des_ne[1] - vel_ne[1];

        let (dv_n, dv_e) = if self.vel_init {
            (
                (vel_ne[0] - self.prev_vel_ne[0]) / dt,
                (vel_ne[1] - self.prev_vel_ne[1]) / dt,
            )
        } else {
            (0.0, 0.0)
        };
        self.prev_vel_ne = vel_ne;
        self.vel_init = true;

        let mut acc_n = self.config.vel_kp * err_n + self.vel_int_ne[0] - self.config.vel_kd * dv_n;
        let mut acc_e = self.config.vel_kp * err_e + self.vel_int_ne[1] - self.config.vel_kd * dv_e;

        let max_tilt = clamp_f32(self.config.max_tilt_rad, 0.05, 1.35);
        let max_acc = GRAVITY_MPS2 * libm::tanf(max_tilt);
        let acc_mag = libm::sqrtf(acc_n * acc_n + acc_e * acc_e);
        if acc_mag > max_acc {
            let s = max_acc / acc_mag;
            acc_n *= s;
            acc_e *= s;
        } else {
            self.vel_int_ne[0] = clamp_f32(
                self.vel_int_ne[0] + err_n * self.config.vel_ki * dt,
                -3.5,
                3.5,
            );
            self.vel_int_ne[1] = clamp_f32(
                self.vel_int_ne[1] + err_e * self.config.vel_ki * dt,
                -3.5,
                3.5,
            );
        }
        [acc_n, acc_e]
    }

    /// 全姿态无欧拉角水平位置环：直接由 NED 推力向量与期望航向向量 `[hn, he]` 构造目标四元数 $q_d \in SO(3)$
    pub fn update_horizontal_pos_quat(
        &mut self,
        dt_s: f32,
        target_ne: [f32; 2],
        pos_ne: [f32; 2],
        vel_ne: [f32; 2],
        heading_ne: [f32; 2],
        max_speed_mps: f32,
    ) -> Quat<BodyFrd, WorldNed> {
        let acc_ne =
            self.update_horizontal_pos_accel_ned(dt_s, target_ne, pos_ne, vel_ne, max_speed_mps);
        Quat::from_thrust_and_heading(
            [acc_ne[0], acc_ne[1], -GRAVITY_MPS2],
            [heading_ne[0], heading_ne[1], 0.0],
        )
    }

    /// 全姿态无欧拉角水平速度环：直接由 NED 推力向量与期望航向向量 `[hn, he]` 构造目标四元数 $q_d \in SO(3)$
    pub fn update_horizontal_vel_quat(
        &mut self,
        dt_s: f32,
        vel_des_ne: [f32; 2],
        vel_ne: [f32; 2],
        heading_ne: [f32; 2],
    ) -> Quat<BodyFrd, WorldNed> {
        let acc_ne = self.update_horizontal_vel_accel_ned(dt_s, vel_des_ne, vel_ne);
        Quat::from_thrust_and_heading(
            [acc_ne[0], acc_ne[1], -GRAVITY_MPS2],
            [heading_ne[0], heading_ne[1], 0.0],
        )
    }

    /// 水平位置环（兼容接口：Pos -> Vel -> Tilt，返回 `(roll_rad, pitch_rad)`）
    pub fn update_horizontal_pos(
        &mut self,
        dt_s: f32,
        target_ne: [f32; 2],
        pos_ne: [f32; 2],
        vel_ne: [f32; 2],
        yaw_rad: f32,
        max_speed_mps: f32,
    ) -> (f32, f32) {
        let err_n = target_ne[0] - pos_ne[0];
        let err_e = target_ne[1] - pos_ne[1];
        let mut vn_des = err_n * self.config.pos_kp;
        let mut ve_des = err_e * self.config.pos_kp;
        let speed = libm::sqrtf(vn_des * vn_des + ve_des * ve_des);
        let vmax = max_speed_mps.max(0.5);
        if speed > vmax {
            let s = vmax / speed;
            vn_des *= s;
            ve_des *= s;
        }
        self.update_horizontal_vel(dt_s, [vn_des, ve_des], vel_ne, yaw_rad)
    }

    /// 水平速度环（Vel -> 加速度 -> 航向旋转 -> Roll/Pitch 倾角限幅）
    pub fn update_horizontal_vel(
        &mut self,
        dt_s: f32,
        vel_des_ne: [f32; 2],
        vel_ne: [f32; 2],
        yaw_rad: f32,
    ) -> (f32, f32) {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let err_n = vel_des_ne[0] - vel_ne[0];
        let err_e = vel_des_ne[1] - vel_ne[1];

        let (dv_n, dv_e) = if self.vel_init {
            (
                (vel_ne[0] - self.prev_vel_ne[0]) / dt,
                (vel_ne[1] - self.prev_vel_ne[1]) / dt,
            )
        } else {
            (0.0, 0.0)
        };
        self.prev_vel_ne = vel_ne;
        self.vel_init = true;

        let acc_n = self.config.vel_kp * err_n + self.vel_int_ne[0] - self.config.vel_kd * dv_n;
        let acc_e = self.config.vel_kp * err_e + self.vel_int_ne[1] - self.config.vel_kd * dv_e;

        // 旋转 NED 水平加速度至航向坐标系 (Forward, Right)
        let (sin_y, cos_y) = libm::sincosf(yaw_rad);
        let acc_fwd = cos_y * acc_n + sin_y * acc_e;
        let acc_right = -sin_y * acc_n + cos_y * acc_e;

        // FRD 约定：前飞加速需低头（pitch < 0），右飞加速需右倾（roll > 0）
        let mut target_roll = libm::atan2f(acc_right, GRAVITY_MPS2);
        let mut target_pitch = libm::atan2f(-acc_fwd, GRAVITY_MPS2);

        let tilt_mag = libm::sqrtf(target_roll * target_roll + target_pitch * target_pitch);
        let max_tilt = clamp_f32(self.config.max_tilt_rad, 0.05, 1.0);
        let saturated = tilt_mag > max_tilt;
        if saturated {
            let s = max_tilt / tilt_mag;
            target_roll *= s;
            target_pitch *= s;
        } else {
            self.vel_int_ne[0] = clamp_f32(
                self.vel_int_ne[0] + err_n * self.config.vel_ki * dt,
                -3.5,
                3.5,
            );
            self.vel_int_ne[1] = clamp_f32(
                self.vel_int_ne[1] + err_e * self.config.vel_ki * dt,
                -3.5,
                3.5,
            );
        }

        (target_roll, target_pitch)
    }
}
