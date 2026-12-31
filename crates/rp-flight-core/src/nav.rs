//! 全机型制导与外环导航控制器（纯 `no_std`，零堆分配）：
//! - `MulticopterNavController` + `LandingDetector`：多旋翼位置->速度->倾角、高度->爬升率->油门（含悬停油门自适应）与着陆检测
//! - `L1Controller`：Park-Deyst-How / ArduPilot 非线性 L1 横侧向航线/盘旋/航向跟踪制导
//! - `TecsController`：NASA Lambregts / ArduPilot 总能量控制系统（比总能 E -> 油门，比能平衡 B -> 俯仰角）
//! - `VtolTransitionManager`：VTOL 悬停/前飞平滑倾转与权重过渡状态机

use core::f32::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI};
use rp_math::{clamp_f32, wrap_pi, BodyFrd, Quat, WorldNed};

const GRAVITY_MPS2: f32 = 9.80665;

// ============================================================================
// 1. 多旋翼位置 / 高度级联控制器 + 着陆检测器
// ============================================================================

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

/// 接地着陆检测器（低垂速 + 低油门持续确认，防止空中误判停桨）
#[derive(Copy, Clone, Debug)]
pub struct LandingDetector {
    pub max_abs_vz_mps: f32,
    pub throttle_ratio: f32,
    pub confirm_time_s: f32,
    persist_s: f32,
    landed: bool,
}

impl Default for LandingDetector {
    fn default() -> Self {
        Self {
            max_abs_vz_mps: 0.15,
            throttle_ratio: 0.65,
            confirm_time_s: 1.0,
            persist_s: 0.0,
            landed: false,
        }
    }
}

impl LandingDetector {
    pub fn reset(&mut self) {
        self.persist_s = 0.0;
        self.landed = false;
    }

    /// 更新着陆判据（`vel_down_mps` 为 NED 向下速度，`throttle` 为当前输出油门）
    pub fn update(
        &mut self,
        dt_s: f32,
        vel_down_mps: f32,
        throttle: f32,
        hover_throttle: f32,
    ) -> bool {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let low_vz = libm::fabsf(vel_down_mps) <= self.max_abs_vz_mps;
        let low_thr = throttle <= hover_throttle.max(0.15) * self.throttle_ratio;
        if low_vz && low_thr {
            self.persist_s += dt;
            if self.persist_s >= self.confirm_time_s {
                self.landed = true;
            }
        } else {
            self.persist_s = 0.0;
            self.landed = false;
        }
        self.landed
    }

    #[inline(always)]
    pub const fn is_landed(&self) -> bool {
        self.landed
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

    /// 高度环（Alt -> ClimbRate -> Collective Throttle，上向为正高度）
    pub fn update_altitude(
        &mut self,
        dt_s: f32,
        target_alt_m: f32,
        current_alt_m: f32,
        current_climb_mps: f32,
        tilt_cos: f32,
    ) -> f32 {
        let alt_err = target_alt_m - current_alt_m;
        let target_climb = clamp_f32(
            alt_err * self.config.alt_kp,
            -self.config.max_descent_mps,
            self.config.max_climb_mps,
        );
        self.update_climb_rate(dt_s, target_climb, current_climb_mps, tilt_cos)
    }

    /// 爬升率内环（带倾角推力补偿与悬停油门慢速自适应）
    pub fn update_climb_rate(
        &mut self,
        dt_s: f32,
        target_climb_mps: f32,
        current_climb_mps: f32,
        tilt_cos: f32,
    ) -> f32 {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let climb_err = target_climb_mps - current_climb_mps;
        let d_climb = if self.climb_init {
            (current_climb_mps - self.prev_climb) / dt
        } else {
            0.0
        };
        self.prev_climb = current_climb_mps;
        self.climb_init = true;

        let cos_safe = clamp_f32(tilt_cos, 0.5, 1.0);
        let base_hover = self.hover_throttle / cos_safe;
        let raw_thr = base_hover + self.config.climb_kp * climb_err + self.climb_int
            - self.config.climb_kd * d_climb;
        let throttle = clamp_f32(raw_thr, 0.0, 1.0);

        // 抗积分饱和
        let sat_high = raw_thr > 1.0 && climb_err > 0.0;
        let sat_low = raw_thr < 0.0 && climb_err < 0.0;
        if !sat_high && !sat_low {
            self.climb_int = clamp_f32(
                self.climb_int + climb_err * self.config.climb_ki * dt,
                -0.35,
                0.35,
            );
        }

        // 近悬停稳态下缓慢自适应学习真实悬停油门
        if libm::fabsf(target_climb_mps) < 0.25
            && libm::fabsf(current_climb_mps) < 0.25
            && throttle > self.config.hover_throttle_min
            && throttle < self.config.hover_throttle_max
        {
            let alpha = clamp_f32(dt / self.config.hover_learn_tc_s.max(0.5), 0.0, 0.2);
            let observed_hover = throttle * cos_safe;
            self.hover_throttle = clamp_f32(
                self.hover_throttle + alpha * (observed_hover - self.hover_throttle),
                self.config.hover_throttle_min,
                self.config.hover_throttle_max,
            );
        }

        throttle
    }
}

// ============================================================================
// 2. 固定翼非线性 L1 横侧向制导控制器（Park-Deyst-How / ArduPilot AP_L1_Control）
// ============================================================================

/// L1 制导参数配置
#[derive(Copy, Clone, Debug)]
pub struct L1Config {
    /// L1 自然周期（秒，对应 `NAVL1_PERIOD`）
    pub period_s: f32,
    /// 阻尼比（对应 `NAVL1_DAMPING`，典型 0.75）
    pub damping: f32,
    /// 最大滚转坡度限幅（弧度，默认 45°）
    pub max_bank_rad: f32,
    /// 最小地速保护（m/s）
    pub min_groundspeed_mps: f32,
}

impl Default for L1Config {
    fn default() -> Self {
        Self {
            period_s: 18.0,
            damping: 0.75,
            max_bank_rad: FRAC_PI_4, // 45 deg
            min_groundspeed_mps: 3.0,
        }
    }
}

/// Park-Deyst-How / ArduPilot L1 非线性横侧向航线控制器
#[derive(Copy, Clone, Debug)]
pub struct L1Controller {
    pub config: L1Config,
    last_crosstrack_m: f32,
    last_nav_bearing_rad: f32,
    last_lat_acc_mps2: f32,
}

impl Default for L1Controller {
    fn default() -> Self {
        Self::new(L1Config::default())
    }
}

impl L1Controller {
    pub const fn new(config: L1Config) -> Self {
        Self {
            config,
            last_crosstrack_m: 0.0,
            last_nav_bearing_rad: 0.0,
            last_lat_acc_mps2: 0.0,
        }
    }

    #[inline(always)]
    pub const fn cross_track_error_m(&self) -> f32 {
        self.last_crosstrack_m
    }

    #[inline(always)]
    pub const fn nav_bearing_rad(&self) -> f32 {
        self.last_nav_bearing_rad
    }

    #[inline(always)]
    pub const fn lateral_accel_mps2(&self) -> f32 {
        self.last_lat_acc_mps2
    }

    /// 航段 A -> B 跟踪制导：输出期望滚转角 `roll_rad`（正值右坡度）
    pub fn update_waypoint(
        &mut self,
        prev_ne: [f32; 2],
        next_ne: [f32; 2],
        pos_ne: [f32; 2],
        vel_ne: [f32; 2],
    ) -> f32 {
        let vg = libm::sqrtf(vel_ne[0] * vel_ne[0] + vel_ne[1] * vel_ne[1])
            .max(self.config.min_groundspeed_mps);
        let k_l1 = 4.0 * self.config.damping * self.config.damping;
        let l1_dist = ((1.0 / PI) * self.config.damping * self.config.period_s * vg).max(2.0);

        let ab_n = next_ne[0] - prev_ne[0];
        let ab_e = next_ne[1] - prev_ne[1];
        let ab_len = libm::sqrtf(ab_n * ab_n + ab_e * ab_e);

        let vel_heading = if vel_ne[0] * vel_ne[0] + vel_ne[1] * vel_ne[1] > 0.25 {
            libm::atan2f(vel_ne[1], vel_ne[0])
        } else {
            libm::atan2f(next_ne[1] - pos_ne[1], next_ne[0] - pos_ne[0])
        };

        let (eta, nav_bearing, xtrack) = if ab_len < 1.0 {
            // 退化为直飞目标点
            let to_n = next_ne[0] - pos_ne[0];
            let to_e = next_ne[1] - pos_ne[1];
            let bearing = libm::atan2f(to_e, to_n);
            (wrap_pi(bearing - vel_heading), bearing, 0.0)
        } else {
            let u_n = ab_n / ab_len;
            let u_e = ab_e / ab_len;
            let ap_n = pos_ne[0] - prev_ne[0];
            let ap_e = pos_ne[1] - prev_ne[1];

            // 带符号横偏距（NED 航向右侧为正）
            let xtrack_m = u_n * ap_e - u_e * ap_n;
            let path_bearing = libm::atan2f(u_e, u_n);

            // Park-Deyst-How 航向角误差 eta1 + 横偏收敛角 eta2
            let eta1 = wrap_pi(path_bearing - vel_heading);
            let sin_eta2 = clamp_f32(-xtrack_m / l1_dist, -FRAC_1_SQRT_2, FRAC_1_SQRT_2);
            let eta2 = libm::asinf(sin_eta2);
            let eta = clamp_f32(eta1 + eta2, -FRAC_PI_2, FRAC_PI_2);
            (eta, wrap_pi(path_bearing + eta2), xtrack_m)
        };

        let lat_acc = k_l1 * vg * vg / l1_dist * libm::sinf(eta);
        self.last_crosstrack_m = xtrack;
        self.last_nav_bearing_rad = nav_bearing;
        self.last_lat_acc_mps2 = lat_acc;

        clamp_f32(
            libm::atan2f(lat_acc, GRAVITY_MPS2),
            -self.config.max_bank_rad,
            self.config.max_bank_rad,
        )
    }

    /// 盘旋圆弧制导（支持顺/逆时针盘旋）：输出期望滚转角 `roll_rad`
    pub fn update_loiter(
        &mut self,
        center_ne: [f32; 2],
        radius_m: f32,
        clockwise: bool,
        pos_ne: [f32; 2],
        vel_ne: [f32; 2],
    ) -> f32 {
        let r = radius_m.max(10.0);
        let dir = if clockwise { 1.0f32 } else { -1.0f32 };
        let vg = libm::sqrtf(vel_ne[0] * vel_ne[0] + vel_ne[1] * vel_ne[1])
            .max(self.config.min_groundspeed_mps);
        let k_l1 = 4.0 * self.config.damping * self.config.damping;
        let l1_dist = ((1.0 / PI) * self.config.damping * self.config.period_s * vg).max(2.0);

        let rel_n = pos_ne[0] - center_ne[0];
        let rel_e = pos_ne[1] - center_ne[1];
        let dist = libm::sqrtf(rel_n * rel_n + rel_e * rel_e).max(0.5);

        // 顺时针盘旋切线方向 = 径向角 + pi/2
        let radial_angle = libm::atan2f(rel_e, rel_n);
        let tangent_bearing = wrap_pi(radial_angle + dir * FRAC_PI_2);
        let vel_heading = if vel_ne[0] * vel_ne[0] + vel_ne[1] * vel_ne[1] > 0.25 {
            libm::atan2f(vel_ne[1], vel_ne[0])
        } else {
            tangent_bearing
        };

        // 径向偏差（顺时针时位于圆外需向右转向内收）
        let radial_err = dist - r;
        let xtrack_m = -dir * radial_err;
        let eta1 = wrap_pi(tangent_bearing - vel_heading);
        let sin_eta2 = clamp_f32(-xtrack_m / l1_dist, -FRAC_1_SQRT_2, FRAC_1_SQRT_2);
        let eta = clamp_f32(eta1 + libm::asinf(sin_eta2), -FRAC_PI_2, FRAC_PI_2);

        // 叠加圆周向心加速度前馈
        let ff_acc = dir * vg * vg / r;
        let pd_acc = k_l1 * vg * vg / l1_dist * libm::sinf(eta);
        let lat_acc = ff_acc + pd_acc;

        self.last_crosstrack_m = radial_err;
        self.last_nav_bearing_rad = tangent_bearing;
        self.last_lat_acc_mps2 = lat_acc;

        clamp_f32(
            libm::atan2f(lat_acc, GRAVITY_MPS2),
            -self.config.max_bank_rad,
            self.config.max_bank_rad,
        )
    }

    /// 航向保持制导（用于 CRUISE 模式）：输出期望滚转角 `roll_rad`
    pub fn update_heading_hold(&mut self, target_heading_rad: f32, vel_ne: [f32; 2]) -> f32 {
        let vg = libm::sqrtf(vel_ne[0] * vel_ne[0] + vel_ne[1] * vel_ne[1])
            .max(self.config.min_groundspeed_mps);
        let k_l1 = 4.0 * self.config.damping * self.config.damping;
        let l1_dist = ((1.0 / PI) * self.config.damping * self.config.period_s * vg).max(2.0);
        let vel_heading = if vel_ne[0] * vel_ne[0] + vel_ne[1] * vel_ne[1] > 0.25 {
            libm::atan2f(vel_ne[1], vel_ne[0])
        } else {
            target_heading_rad
        };
        let eta = clamp_f32(
            wrap_pi(target_heading_rad - vel_heading),
            -FRAC_PI_2,
            FRAC_PI_2,
        );
        let lat_acc = k_l1 * vg * vg / l1_dist * libm::sinf(eta);

        self.last_crosstrack_m = 0.0;
        self.last_nav_bearing_rad = target_heading_rad;
        self.last_lat_acc_mps2 = lat_acc;

        clamp_f32(
            libm::atan2f(lat_acc, GRAVITY_MPS2),
            -self.config.max_bank_rad,
            self.config.max_bank_rad,
        )
    }
}

// ============================================================================
// 3. 固定翼总能量控制系统（TECS: Total Energy Control System）
// ============================================================================

/// TECS 配置参数
#[derive(Copy, Clone, Debug)]
pub struct TecsConfig {
    pub cruise_airspeed_mps: f32,
    pub min_airspeed_mps: f32,
    pub max_airspeed_mps: f32,
    pub cruise_throttle: f32,
    pub min_throttle: f32,
    pub max_throttle: f32,
    pub min_pitch_rad: f32,
    pub max_pitch_rad: f32,
    pub max_climb_mps: f32,
    pub max_sink_mps: f32,
    pub time_const_s: f32,
    pub throttle_damping: f32,
    pub pitch_damping: f32,
    pub integrator_gain: f32,
    /// 速度-高度权重 `[0.0..=2.0]`（0=纯高度优先，1=均衡，2=纯空速优先）
    pub speed_weight: f32,
}

impl Default for TecsConfig {
    fn default() -> Self {
        Self {
            cruise_airspeed_mps: 16.0,
            min_airspeed_mps: 10.0,
            max_airspeed_mps: 26.0,
            cruise_throttle: 0.55,
            min_throttle: 0.0,
            max_throttle: 1.0,
            min_pitch_rad: -0.35,
            max_pitch_rad: 0.40,
            max_climb_mps: 5.0,
            max_sink_mps: 4.0,
            time_const_s: 5.0,
            throttle_damping: 0.45,
            pitch_damping: 0.30,
            integrator_gain: 0.12,
            speed_weight: 1.0,
        }
    }
}

/// TECS 单步输出（含比总能 E 与比能平衡 B 诊断量）
#[derive(Copy, Clone, Debug, Default)]
pub struct TecsOutput {
    pub throttle: f32,
    pub pitch_rad: f32,
    pub spe_err: f32,
    pub ske_err: f32,
    pub ste_err: f32,
    pub seb_err: f32,
}

/// 总能量控制系统（比总能 $E = gh + \frac{1}{2}V^2$ 驱动油门，比能平衡 $B = w_h gh - w_v \frac{1}{2}V^2$ 驱动俯仰角）
#[derive(Copy, Clone, Debug)]
pub struct TecsController {
    pub config: TecsConfig,
    thr_int: f32,
    pitch_int: f32,
    prev_airspeed: f32,
    initialized: bool,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FixedWingLandingPhase {
    Approach,
    Flare,
    Rollout,
    Complete,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingConfig {
    pub approach_airspeed_mps: f32,
    pub flare_airspeed_mps: f32,
    pub flare_altitude_m: f32,
    pub flare_time_s: f32,
    pub rollout_time_s: f32,
    pub flare_pitch_rad: f32,
    pub min_airspeed_mps: f32,
    pub max_sink_mps: f32,
}

impl Default for FixedWingLandingConfig {
    fn default() -> Self {
        Self {
            approach_airspeed_mps: 14.0,
            flare_airspeed_mps: 11.0,
            flare_altitude_m: 5.0,
            flare_time_s: 3.0,
            rollout_time_s: 8.0,
            flare_pitch_rad: 0.08,
            min_airspeed_mps: 9.0,
            max_sink_mps: 3.0,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingOutput {
    pub phase: FixedWingLandingPhase,
    pub target_airspeed_mps: f32,
    pub target_altitude_m: f32,
    pub pitch_rad: f32,
    pub throttle: f32,
    pub flare_progress: f32,
    pub complete: bool,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FixedWingLandingController {
    pub config: FixedWingLandingConfig,
    pub phase: FixedWingLandingPhase,
    pub elapsed_s: f32,
}

impl Default for FixedWingLandingController {
    fn default() -> Self {
        Self {
            config: FixedWingLandingConfig::default(),
            phase: FixedWingLandingPhase::Approach,
            elapsed_s: 0.0,
        }
    }
}

impl FixedWingLandingController {
    pub fn reset(&mut self) {
        self.phase = FixedWingLandingPhase::Approach;
        self.elapsed_s = 0.0;
    }

    pub fn update(
        &mut self,
        dt_s: f32,
        altitude_m: f32,
        airspeed_mps: f32,
        distance_to_runway_m: f32,
    ) -> FixedWingLandingOutput {
        self.elapsed_s += clamp_f32(dt_s, 0.0, 0.5);
        let cfg = self.config;
        match self.phase {
            FixedWingLandingPhase::Approach => {
                if altitude_m <= cfg.flare_altitude_m || distance_to_runway_m < 30.0 {
                    self.phase = FixedWingLandingPhase::Flare;
                    self.elapsed_s = 0.0;
                }
            }
            FixedWingLandingPhase::Flare => {
                if self.elapsed_s >= cfg.flare_time_s {
                    self.phase = FixedWingLandingPhase::Rollout;
                    self.elapsed_s = 0.0;
                }
            }
            FixedWingLandingPhase::Rollout => {
                if self.elapsed_s >= cfg.rollout_time_s || airspeed_mps < cfg.min_airspeed_mps {
                    self.phase = FixedWingLandingPhase::Complete;
                    self.elapsed_s = 0.0;
                }
            }
            FixedWingLandingPhase::Complete => {}
        }
        let flare_progress = if cfg.flare_time_s > 0.0 {
            clamp_f32(self.elapsed_s / cfg.flare_time_s, 0.0, 1.0)
        } else {
            1.0
        };
        match self.phase {
            FixedWingLandingPhase::Approach => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: cfg.approach_airspeed_mps.max(cfg.min_airspeed_mps),
                target_altitude_m: 0.0,
                pitch_rad: 0.0,
                throttle: 0.45,
                flare_progress: 0.0,
                complete: false,
            },
            FixedWingLandingPhase::Flare => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: cfg.flare_airspeed_mps.max(cfg.min_airspeed_mps),
                target_altitude_m: 0.0,
                pitch_rad: cfg.flare_pitch_rad * flare_progress,
                throttle: 0.45 * (1.0 - flare_progress),
                flare_progress,
                complete: false,
            },
            FixedWingLandingPhase::Rollout => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: cfg.min_airspeed_mps,
                target_altitude_m: 0.0,
                pitch_rad: 0.0,
                throttle: 0.0,
                flare_progress: 1.0,
                complete: false,
            },
            FixedWingLandingPhase::Complete => FixedWingLandingOutput {
                phase: self.phase,
                target_airspeed_mps: 0.0,
                target_altitude_m: 0.0,
                pitch_rad: 0.0,
                throttle: 0.0,
                flare_progress: 1.0,
                complete: true,
            },
        }
    }
}

impl Default for TecsController {
    fn default() -> Self {
        Self::new(TecsConfig::default())
    }
}

impl TecsController {
    pub const fn new(config: TecsConfig) -> Self {
        Self {
            config,
            thr_int: 0.0,
            pitch_int: 0.0,
            prev_airspeed: config.cruise_airspeed_mps,
            initialized: false,
        }
    }

    pub fn reset(&mut self) {
        self.thr_int = 0.0;
        self.pitch_int = 0.0;
        self.prev_airspeed = self.config.cruise_airspeed_mps;
        self.initialized = false;
    }

    /// 执行一步 TECS 能量分配更新（`alt_m`、`climb_mps` 均以向上为正）
    pub fn update(
        &mut self,
        dt_s: f32,
        dem_alt_m: f32,
        dem_airspeed_mps: f32,
        alt_m: f32,
        climb_mps: f32,
        airspeed_mps: f32,
    ) -> TecsOutput {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let tc = self.config.time_const_s.max(0.5);

        let v_dem = clamp_f32(
            dem_airspeed_mps,
            self.config.min_airspeed_mps,
            self.config.max_airspeed_mps,
        );
        let v_cur = clamp_f32(airspeed_mps, 1.0, self.config.max_airspeed_mps * 2.0);
        let v_dot = if self.initialized {
            clamp_f32((v_cur - self.prev_airspeed) / dt, -10.0, 10.0)
        } else {
            0.0
        };
        self.prev_airspeed = v_cur;
        self.initialized = true;

        // 1. 比势能 (SPE = g*h) 与 比动能 (SKE = 0.5*V^2) 及其变化率
        let spe_err = GRAVITY_MPS2 * (dem_alt_m - alt_m);
        let ske_err = 0.5 * (v_dem * v_dem - v_cur * v_cur);

        let climb_dem = clamp_f32(
            (dem_alt_m - alt_m) / tc,
            -self.config.max_sink_mps,
            self.config.max_climb_mps,
        );
        let v_dot_dem = clamp_f32((v_dem - v_cur) / tc, -3.5, 3.5);

        let spe_dot_dem = GRAVITY_MPS2 * climb_dem;
        let ske_dot_dem = v_cur * v_dot_dem;
        let spe_dot = GRAVITY_MPS2 * climb_mps;
        let ske_dot = v_cur * v_dot;

        // 2. 比总能 (STE) -> 油门控制
        let ste_err = spe_err + ske_err;
        let ste_dot_dem = spe_dot_dem + ske_dot_dem;
        let ste_dot_err = ste_dot_dem - (spe_dot + ske_dot);
        let ste_rate_max = (GRAVITY_MPS2 * self.config.max_climb_mps).max(10.0);

        let thr_ff = self.config.cruise_throttle + ste_dot_dem / (2.0 * ste_rate_max);
        let thr_p = 0.5 * ste_err / (tc * ste_rate_max);
        let thr_d = self.config.throttle_damping * ste_dot_err / ste_rate_max;
        let thr_raw = thr_ff + thr_p + thr_d + self.thr_int;
        let throttle = clamp_f32(thr_raw, self.config.min_throttle, self.config.max_throttle);

        // 抗积分饱和
        let thr_sat_hi = thr_raw > self.config.max_throttle && ste_err > 0.0;
        let thr_sat_lo = thr_raw < self.config.min_throttle && ste_err < 0.0;
        if !thr_sat_hi && !thr_sat_lo {
            self.thr_int = clamp_f32(
                self.thr_int + (ste_err / (tc * ste_rate_max)) * self.config.integrator_gain * dt,
                -0.4,
                0.4,
            );
        }

        // 3. 比能平衡 (SEB) -> 俯仰角控制（含低空速失速保护：欠速时优先低头增速）
        let (ske_w, spe_w) = if v_cur < self.config.min_airspeed_mps * 1.05 {
            (2.0, 0.0)
        } else {
            let sw = clamp_f32(self.config.speed_weight, 0.0, 2.0);
            (sw, 2.0 - sw)
        };

        let seb_err = spe_w * spe_err - ske_w * ske_err;
        let seb_dot_err =
            (spe_w * spe_dot_dem - ske_w * ske_dot_dem) - (spe_w * spe_dot - ske_w * ske_dot);
        let energy_to_rad = (v_cur.max(self.config.min_airspeed_mps) * GRAVITY_MPS2).max(20.0);

        let pitch_p = seb_err / (tc * energy_to_rad);
        let pitch_d = self.config.pitch_damping * seb_dot_err / energy_to_rad;
        let pitch_raw = pitch_p + pitch_d + self.pitch_int;
        let pitch_rad = clamp_f32(
            pitch_raw,
            self.config.min_pitch_rad,
            self.config.max_pitch_rad,
        );

        let pitch_sat_hi = pitch_raw > self.config.max_pitch_rad && seb_err > 0.0;
        let pitch_sat_lo = pitch_raw < self.config.min_pitch_rad && seb_err < 0.0;
        if !pitch_sat_hi && !pitch_sat_lo {
            self.pitch_int = clamp_f32(
                self.pitch_int
                    + (seb_err / (tc * energy_to_rad)) * self.config.integrator_gain * dt,
                -0.25,
                0.25,
            );
        }

        TecsOutput {
            throttle,
            pitch_rad,
            spe_err,
            ske_err,
            ste_err,
            seb_err,
        }
    }
}

// ============================================================================
// 4. VTOL 悬停 <-> 前飞过渡状态机
// ============================================================================

/// VTOL 飞行模态阶段
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VtolPhase {
    Multicopter,
    TransitionToFw,
    FixedWing,
    TransitionToMc,
}

/// VTOL 过渡配置参数
#[derive(Copy, Clone, Debug)]
pub struct VtolTransitionConfig {
    /// 完成前向过渡所需空速（m/s）
    pub transition_airspeed_mps: f32,
    /// 完成回转悬停过渡的减速空速阈值（m/s）
    pub back_transition_airspeed_mps: f32,
    /// 过渡最大安全超时时间（s）
    pub transition_timeout_s: f32,
    /// 无空速计时的名义平滑过渡时长（s）
    pub nominal_transition_s: f32,
    /// 过渡权重变化速率上限（1/s，确保舵面与旋翼平滑衔接）
    pub max_blend_rate_per_s: f32,
}

impl Default for VtolTransitionConfig {
    fn default() -> Self {
        Self {
            transition_airspeed_mps: 14.0,
            back_transition_airspeed_mps: 8.0,
            transition_timeout_s: 8.0,
            nominal_transition_s: 3.0,
            max_blend_rate_per_s: 0.6,
        }
    }
}

/// VTOL 过渡混控输出
#[derive(Copy, Clone, Debug)]
pub struct VtolBlend {
    pub phase: VtolPhase,
    /// 固定翼气动权重 `[0.0=纯多旋翼 .. 1.0=纯固定翼]`
    pub fw_weight: f32,
    /// 多旋翼升力权重 `1.0 - fw_weight`
    pub mc_weight: f32,
    /// 倾转旋翼等效倾转角 `[0.0 .. PI/2]`
    pub tilt_rad: f32,
}

/// VTOL 模态过渡管理器
#[derive(Copy, Clone, Debug)]
pub struct VtolTransitionManager {
    pub config: VtolTransitionConfig,
    phase: VtolPhase,
    fw_weight: f32,
    elapsed_s: f32,
}

impl Default for VtolTransitionManager {
    fn default() -> Self {
        Self::new(VtolTransitionConfig::default())
    }
}

impl VtolTransitionManager {
    pub const fn new(config: VtolTransitionConfig) -> Self {
        Self {
            config,
            phase: VtolPhase::Multicopter,
            fw_weight: 0.0,
            elapsed_s: 0.0,
        }
    }

    /// 请求切换至固定翼前飞态
    pub fn request_fixed_wing(&mut self) {
        if matches!(
            self.phase,
            VtolPhase::Multicopter | VtolPhase::TransitionToMc
        ) {
            self.phase = VtolPhase::TransitionToFw;
            self.elapsed_s = 0.0;
        }
    }

    /// 请求回转至多旋翼悬停态
    pub fn request_multicopter(&mut self) {
        if matches!(self.phase, VtolPhase::FixedWing | VtolPhase::TransitionToFw) {
            self.phase = VtolPhase::TransitionToMc;
            self.elapsed_s = 0.0;
        }
    }

    #[inline(always)]
    pub const fn phase(&self) -> VtolPhase {
        self.phase
    }

    #[inline(always)]
    pub const fn fw_weight(&self) -> f32 {
        self.fw_weight
    }

    #[inline(always)]
    pub const fn mc_weight(&self) -> f32 {
        1.0 - self.fw_weight
    }

    /// 按控制步长与空速推进过渡状态机，输出平滑混控权重与倾转角
    pub fn update(&mut self, dt_s: f32, airspeed_mps: Option<f32>) -> VtolBlend {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let max_step = self.config.max_blend_rate_per_s.max(0.1) * dt;

        match self.phase {
            VtolPhase::Multicopter => {
                self.fw_weight = 0.0;
                self.elapsed_s = 0.0;
            }
            VtolPhase::FixedWing => {
                self.fw_weight = 1.0;
                self.elapsed_s = 0.0;
            }
            VtolPhase::TransitionToFw => {
                self.elapsed_s += dt;
                let target_w = match airspeed_mps {
                    Some(ias) if ias.is_finite() => {
                        clamp_f32(ias / self.config.transition_airspeed_mps.max(1.0), 0.0, 1.0)
                    }
                    _ => clamp_f32(
                        self.elapsed_s / self.config.nominal_transition_s.max(0.5),
                        0.0,
                        1.0,
                    ),
                };

                // 平滑单调逼近目标权重（防突变）
                let delta = clamp_f32(target_w - self.fw_weight, -max_step, max_step);
                self.fw_weight = clamp_f32(self.fw_weight + delta, 0.0, 1.0);

                match airspeed_mps {
                    Some(ias) if ias.is_finite() => {
                        if ias >= self.config.transition_airspeed_mps && self.fw_weight >= 0.98 {
                            self.fw_weight = 1.0;
                            self.phase = VtolPhase::FixedWing;
                            self.elapsed_s = 0.0;
                        } else if self.elapsed_s >= self.config.transition_timeout_s {
                            if ias >= self.config.transition_airspeed_mps * 0.75 {
                                self.fw_weight = 1.0;
                                self.phase = VtolPhase::FixedWing;
                            } else {
                                // 超时但空速不足：防失速安全退回多旋翼悬停
                                self.phase = VtolPhase::TransitionToMc;
                            }
                            self.elapsed_s = 0.0;
                        }
                    }
                    _ => {
                        if self.fw_weight >= 0.99
                            || self.elapsed_s >= self.config.nominal_transition_s
                        {
                            self.fw_weight = 1.0;
                            self.phase = VtolPhase::FixedWing;
                            self.elapsed_s = 0.0;
                        }
                    }
                }
            }
            VtolPhase::TransitionToMc => {
                self.elapsed_s += dt;
                self.fw_weight = clamp_f32(self.fw_weight - max_step, 0.0, 1.0);

                let speed_slow_enough = match airspeed_mps {
                    Some(ias) if ias.is_finite() => ias <= self.config.back_transition_airspeed_mps,
                    _ => true,
                };
                if (self.fw_weight <= 0.01 && speed_slow_enough)
                    || self.elapsed_s >= self.config.transition_timeout_s
                {
                    self.fw_weight = 0.0;
                    self.phase = VtolPhase::Multicopter;
                    self.elapsed_s = 0.0;
                }
            }
        }

        VtolBlend {
            phase: self.phase,
            fw_weight: self.fw_weight,
            mc_weight: 1.0 - self.fw_weight,
            tilt_rad: self.fw_weight * FRAC_PI_2,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn multicopter_nav_converges_position_and_altitude_and_detects_landing() {
        let mut nav = MulticopterNavController::default();
        let mut pos = [0.0f32, 0.0];
        let mut vel = [0.0f32, 0.0];
        let mut alt = 0.0f32;
        let mut climb = 0.0f32;
        let dt = 0.02f32;

        // 模拟飞往 (10m N, -6m E, 12m Alt)
        for _ in 0..600 {
            let (roll, pitch) = nav.update_horizontal_pos(dt, [10.0, -6.0], pos, vel, 0.0, 4.0);
            let thr =
                nav.update_altitude(dt, 12.0, alt, climb, libm::cosf(roll) * libm::cosf(pitch));

            // 简化质点运动学
            let acc_n = -GRAVITY_MPS2 * libm::tanf(pitch);
            let acc_e = GRAVITY_MPS2 * libm::tanf(roll);
            let acc_up = (thr / 0.55 - 1.0) * GRAVITY_MPS2; // 真实悬停油门为 0.55（验证自适应学习）
            vel[0] += acc_n * dt;
            vel[1] += acc_e * dt;
            pos[0] += vel[0] * dt;
            pos[1] += vel[1] * dt;
            climb += acc_up * dt;
            alt += climb * dt;
        }
        assert!(
            (pos[0] - 10.0).abs() < 0.3,
            "north pos failed to converge: {}",
            pos[0]
        );
        assert!(
            (pos[1] + 6.0).abs() < 0.3,
            "east pos failed to converge: {}",
            pos[1]
        );
        assert!(
            (alt - 12.0).abs() < 0.4,
            "altitude failed to converge: {alt}"
        );
        assert!(
            nav.hover_throttle() > 0.51,
            "hover throttle should adapt toward true 0.55, got {}",
            nav.hover_throttle()
        );

        // 着陆检测器：低垂速 + 低油门持续 > 1s 触发着陆
        let mut land = LandingDetector::default();
        for _ in 0..40 {
            assert!(!land.update(0.02, 0.05, 0.2, 0.5));
        }
        for _ in 0..20 {
            land.update(0.02, 0.05, 0.2, 0.5);
        }
        assert!(land.is_landed());
    }

    #[test]
    fn multicopter_nav_quaternion_thrust_vector_converges_without_euler() {
        let mut nav = MulticopterNavController::default();
        let mut pos = [0.0f32, 0.0];
        let mut vel = [0.0f32, 0.0];
        let mut alt = 0.0f32;
        let mut climb = 0.0f32;
        let dt = 0.02f32;
        // 机头朝向东南偏南 135°（验证任意航向无欧拉角解算精确性）
        let heading = [-FRAC_1_SQRT_2, FRAC_1_SQRT_2];

        for _ in 0..600 {
            let q_des = nav.update_horizontal_pos_quat(dt, [12.0, -8.0], pos, vel, heading, 4.5);
            let bz = q_des.body_z_in_to();
            let thr = nav.update_altitude(dt, 10.0, alt, climb, bz[2]);

            // 推力方向沿 -body_z，净推力加速度 = (thr / 0.5) * g * (-bz) + [0, 0, g]
            let thrust_accel = (thr / 0.5) * GRAVITY_MPS2;
            let acc_n = -bz[0] * thrust_accel;
            let acc_e = -bz[1] * thrust_accel;
            let acc_up = bz[2] * thrust_accel - GRAVITY_MPS2;
            vel[0] += acc_n * dt;
            vel[1] += acc_e * dt;
            pos[0] += vel[0] * dt;
            pos[1] += vel[1] * dt;
            climb += acc_up * dt;
            alt += climb * dt;
        }
        assert!((pos[0] - 12.0).abs() < 0.3, "north={}", pos[0]);
        assert!((pos[1] + 8.0).abs() < 0.3, "east={}", pos[1]);
        assert!((alt - 10.0).abs() < 0.3, "alt={alt}");
    }

    #[test]
    fn l1_controller_converges_cross_track_error_to_zero() {
        let mut l1 = L1Controller::default();
        // 航段正北方向 (0,0) -> (500,0)；飞机初始位于航线右侧 25m，向北以 18 m/s 飞行
        let mut pos = [0.0f32, 25.0];
        let mut heading = 0.0f32;
        let speed = 18.0f32;
        let dt = 0.05f32;

        // 初始应在航线右侧 -> 横偏距 > 0 -> 需求左坡度 (roll < 0)
        let init_roll = l1.update_waypoint([0.0, 0.0], [500.0, 0.0], pos, [speed, 0.0]);
        assert!(l1.cross_track_error_m() > 20.0);
        assert!(
            init_roll < -0.05,
            "expected left bank to rejoin track, got {init_roll}"
        );

        // 闭环协调转弯仿真 25 秒，验证横偏收敛至 < 1m
        for _ in 0..500 {
            let vel = [speed * libm::cosf(heading), speed * libm::sinf(heading)];
            let roll = l1.update_waypoint([0.0, 0.0], [1000.0, 0.0], pos, vel);
            let yaw_rate = GRAVITY_MPS2 * libm::tanf(roll) / speed;
            heading = wrap_pi(heading + yaw_rate * dt);
            pos[0] += speed * libm::cosf(heading) * dt;
            pos[1] += speed * libm::sinf(heading) * dt;
        }
        assert!(
            libm::fabsf(pos[1]) < 1.0,
            "L1 cross-track failed to converge: east={} m",
            pos[1]
        );
    }

    #[test]
    fn tecs_controls_altitude_and_airspeed_with_correct_energy_signs() {
        let mut tecs = TecsController::default();
        let dt = 0.05f32;

        // 1. 瞬态符号验证：高度过低且空速正常 -> 油门增加 + 抬头爬升
        let low_alt = tecs.update(dt, 100.0, 16.0, 80.0, 0.0, 16.0);
        assert!(
            low_alt.throttle > 0.65,
            "expected high throttle for climb: {}",
            low_alt.throttle
        );
        assert!(
            low_alt.pitch_rad > 0.05,
            "expected nose-up pitch for climb: {}",
            low_alt.pitch_rad
        );

        // 2. 欠速保护：空速低于安全下限时即使高度略低也优先低头增速
        let mut tecs_stall = TecsController::default();
        let slow = tecs_stall.update(dt, 100.0, 16.0, 95.0, 0.0, 9.5);
        assert!(
            slow.pitch_rad < -0.02,
            "underspeed must pitch nose down: {}",
            slow.pitch_rad
        );
        assert!(slow.throttle > 0.7);

        // 3. 闭环点质点固定翼仿真：从 (alt=60m, V=13m/s) 收敛至 (alt=100m, V=18m/s)
        let mut tecs_sim = TecsController::default();
        let mut alt = 60.0f32;
        let mut v = 13.0f32;
        let mut climb = 0.0f32;
        for _ in 0..800 {
            let out = tecs_sim.update(dt, 100.0, 18.0, alt, climb, v);
            let gamma = out.pitch_rad;
            // 推阻近似模型：巡航油门 0.55 平衡 16 m/s 阻力
            let thrust_acc = (out.throttle - 0.55 * (v / 16.0) * (v / 16.0)) * 5.0;
            let v_dot = thrust_acc - GRAVITY_MPS2 * libm::sinf(gamma);
            v = clamp_f32(v + v_dot * dt, 5.0, 40.0);
            climb = v * libm::sinf(gamma);
            alt += climb * dt;
        }
        assert!(
            (alt - 100.0).abs() < 2.5,
            "TECS altitude failed to converge: {alt}"
        );
        assert!(
            (v - 18.0).abs() < 1.2,
            "TECS airspeed failed to converge: {v}"
        );
    }

    #[test]
    fn fixed_wing_landing_runs_approach_flare_rollout_and_complete() {
        let mut landing = FixedWingLandingController {
            config: FixedWingLandingConfig {
                flare_altitude_m: 5.0,
                flare_time_s: 0.2,
                rollout_time_s: 0.2,
                ..FixedWingLandingConfig::default()
            },
            ..FixedWingLandingController::default()
        };
        assert_eq!(
            landing.update(0.05, 40.0, 14.0, 100.0).phase,
            FixedWingLandingPhase::Approach
        );
        assert_eq!(
            landing.update(0.05, 4.0, 12.0, 20.0).phase,
            FixedWingLandingPhase::Flare
        );
        let _ = landing.update(0.25, 1.0, 10.0, 5.0);
        assert_eq!(
            landing.update(0.25, 0.5, 8.0, 1.0).phase,
            FixedWingLandingPhase::Complete
        );
    }

    #[test]
    fn vtol_transition_manager_blends_smoothly_and_protects_against_stall() {
        let mut vtol = VtolTransitionManager::default();
        assert_eq!(vtol.phase(), VtolPhase::Multicopter);

        // 请求前飞过渡：空速逐步从 0 -> 16 m/s 加速，权重应平滑递增到 1.0 并进入 FixedWing
        vtol.request_fixed_wing();
        assert_eq!(vtol.phase(), VtolPhase::TransitionToFw);
        let mut prev_w = 0.0f32;
        for step in 0..60 {
            let ias = (step as f32) * 0.3;
            let b = vtol.update(0.05, Some(ias));
            assert!(b.fw_weight >= prev_w - 1e-5);
            assert!((b.fw_weight + b.mc_weight - 1.0).abs() < 1e-5);
            prev_w = b.fw_weight;
        }
        assert_eq!(vtol.phase(), VtolPhase::FixedWing);
        assert!((vtol.fw_weight() - 1.0).abs() < 1e-5);

        // 请求回转多旋翼：减速回悬停
        vtol.request_multicopter();
        assert_eq!(vtol.phase(), VtolPhase::TransitionToMc);
        for step in 0..80 {
            let ias = (16.0 - (step as f32) * 0.25).max(0.0);
            let _ = vtol.update(0.05, Some(ias));
        }
        assert_eq!(vtol.phase(), VtolPhase::Multicopter);
        assert!(vtol.fw_weight() < 1e-5);

        // 失速保护：过渡超时但空速始终停留在 5 m/s -> 自动退回多旋翼
        vtol.request_fixed_wing();
        for _ in 0..200 {
            let _ = vtol.update(0.05, Some(5.0));
        }
        assert!(matches!(
            vtol.phase(),
            VtolPhase::TransitionToMc | VtolPhase::Multicopter
        ));
    }
}
