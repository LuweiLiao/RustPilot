//! VTOL 悬停 <-> 前飞过渡状态机：平滑混控权重、倾转角与超时失速保护。

use core::f32::consts::FRAC_PI_2;
use rp_math::clamp_f32;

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
