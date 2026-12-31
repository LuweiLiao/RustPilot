//! 多旋翼垂直通道：高度 -> 爬升率 -> 总距油门（含悬停油门在线自适应）。

use super::MulticopterNavController;
use rp_math::clamp_f32;

impl MulticopterNavController {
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
