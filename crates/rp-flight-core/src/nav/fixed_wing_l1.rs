//! 固定翼非线性 L1 横侧向制导（Park-Deyst-How / ArduPilot AP_L1_Control）：航线/盘旋/航向保持。

use super::GRAVITY_MPS2;
use core::f32::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI};
use rp_math::{clamp_f32, wrap_pi};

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
