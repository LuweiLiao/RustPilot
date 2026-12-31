//! 接地着陆检测器：由垂速与油门持续判据确认是否已接地。

use rp_math::clamp_f32;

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
