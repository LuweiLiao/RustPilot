//! 飞控内环 PID 自动整定状态机（AutoTune，纯 `no_std`，零堆分配）。
//!
//! 工作机制（对齐 ArduPilot AutoTune 思路）：
//! 1. 先滚转轴（`TestingRoll`）、后俯仰轴（`TestingPitch`）正负交替注入有界角速率脉冲激励（Twitch）
//! 2. 实时测量阶跃峰值超调量与 90% 上升时间，在安全边界内迭代调节 `rate_kp` / `rate_kd` / `angle_kp`
//! 3. 连续正反双向满足目标超调与响应速度门限时进入 `Converged` 并输出整定增益；若检测到超限或发散则回滚基线增益并进入 `Failed`

use rp_math::clamp_f32;
use rp_params::CoreParams;

/// AutoTune 状态机阶段
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AutoTuneState {
    Idle,
    TestingRoll,
    TestingPitch,
    Converged,
    Failed,
}

/// 单轴整定增益结果
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TunedAxisGains {
    pub rate_kp: f32,
    pub rate_ki: f32,
    pub rate_kd: f32,
    pub angle_kp: f32,
}

/// Roll / Pitch 双轴整定增益快照
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AutoTuneGains {
    pub roll: TunedAxisGains,
    pub pitch: TunedAxisGains,
}

impl AutoTuneGains {
    /// 从现有 `CoreParams` 提取初始基线增益
    pub fn from_params(params: &CoreParams) -> Self {
        Self {
            roll: TunedAxisGains {
                rate_kp: params.roll_rate_kp,
                rate_ki: params.roll_rate_ki,
                rate_kd: params.roll_rate_kd,
                angle_kp: params.roll_angle_kp,
            },
            pitch: TunedAxisGains {
                rate_kp: params.pitch_rate_kp,
                rate_ki: params.pitch_rate_ki,
                rate_kd: params.pitch_rate_kd,
                angle_kp: params.pitch_angle_kp,
            },
        }
    }

    /// 将整定增益写回 `CoreParams`
    pub fn apply_to_params(&self, params: &mut CoreParams) {
        params.roll_rate_kp = self.roll.rate_kp;
        params.roll_rate_ki = self.roll.rate_ki;
        params.roll_rate_kd = self.roll.rate_kd;
        params.roll_angle_kp = self.roll.angle_kp;
        params.pitch_rate_kp = self.pitch.rate_kp;
        params.pitch_rate_ki = self.pitch.rate_ki;
        params.pitch_rate_kd = self.pitch.rate_kd;
        params.pitch_angle_kp = self.pitch.angle_kp;
    }
}

/// AutoTune 配置参数（包含严格安全边界）
#[derive(Copy, Clone, Debug)]
pub struct AutoTuneConfig {
    /// 脉冲激励目标角速率幅值（rad/s）
    pub twitch_rate_rad_s: f32,
    /// 单次脉冲最长持续时间（s）
    pub max_twitch_duration_s: f32,
    /// 两次脉冲之间的静置回归时间（s）
    pub settle_duration_s: f32,
    /// 单轴最大迭代轮数
    pub max_iterations_per_axis: u8,
    /// 目标超调率（如 `0.10` 代表允许 ~10% 超调，对应 `AUTOTUNE_AGGR`）
    pub aggressiveness: f32,
    /// 目标最大上升时间（s）
    pub target_rise_time_s: f32,
    pub min_rate_kp: f32,
    pub max_rate_kp: f32,
    pub min_rate_kd: f32,
    pub max_rate_kd: f32,
    pub min_angle_kp: f32,
    pub max_angle_kp: f32,
    /// 安全倾角护栏（超出即中止整定）
    pub max_safe_angle_rad: f32,
    /// 安全角速率护栏（超出即中止整定）
    pub max_safe_rate_rad_s: f32,
}

impl Default for AutoTuneConfig {
    fn default() -> Self {
        Self {
            twitch_rate_rad_s: 1.2,
            max_twitch_duration_s: 0.45,
            settle_duration_s: 0.25,
            max_iterations_per_axis: 18,
            aggressiveness: 0.10,
            target_rise_time_s: 0.16,
            min_rate_kp: 0.02,
            max_rate_kp: 0.65,
            min_rate_kd: 0.0005,
            max_rate_kd: 0.035,
            min_angle_kp: 2.0,
            max_angle_kp: 10.0,
            max_safe_angle_rad: 0.65,
            max_safe_rate_rad_s: 5.5,
        }
    }
}

/// AutoTune 单步输出：当前状态、有界激励前馈角速率以及当前试验增益
#[derive(Copy, Clone, Debug)]
pub struct AutoTuneOutput {
    pub state: AutoTuneState,
    pub rate_twitch_rad_s: [f32; 3],
    pub active_gains: AutoTuneGains,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum TwitchPhase {
    Settling,
    Exciting,
}

/// AutoTune 控制器状态机
#[derive(Clone, Debug)]
pub struct AutoTuneController {
    config: AutoTuneConfig,
    state: AutoTuneState,
    phase: TwitchPhase,
    baseline_gains: AutoTuneGains,
    candidate_gains: AutoTuneGains,
    phase_timer_s: f32,
    twitch_sign: f32,
    peak_rate: f32,
    post_peak_timer_s: f32,
    rise_time_s: Option<f32>,
    iteration: u8,
    stable_hits: u8,
    step_scale: f32,
    last_dir: i8,
}

impl Default for AutoTuneController {
    fn default() -> Self {
        Self::new(AutoTuneConfig::default())
    }
}

impl AutoTuneController {
    pub fn new(config: AutoTuneConfig) -> Self {
        let defaults = AutoTuneGains::from_params(&CoreParams::default());
        Self {
            config,
            state: AutoTuneState::Idle,
            phase: TwitchPhase::Settling,
            baseline_gains: defaults,
            candidate_gains: defaults,
            phase_timer_s: 0.0,
            twitch_sign: 1.0,
            peak_rate: 0.0,
            post_peak_timer_s: 0.0,
            rise_time_s: None,
            iteration: 0,
            stable_hits: 0,
            step_scale: 0.28,
            last_dir: 0,
        }
    }

    /// 启动自动整定（保存初始基线增益供异常回滚）
    pub fn start(&mut self, initial_params: &CoreParams) {
        let base = AutoTuneGains::from_params(initial_params);
        self.baseline_gains = base;
        self.candidate_gains = base;
        self.clamp_candidate_gains();
        self.state = AutoTuneState::TestingRoll;
        self.reset_axis_progress();
    }

    /// 主动中止并回滚到初始基线增益
    pub fn abort(&mut self) {
        self.candidate_gains = self.baseline_gains;
        self.state = AutoTuneState::Idle;
        self.reset_axis_progress();
    }

    #[inline(always)]
    pub const fn state(&self) -> AutoTuneState {
        self.state
    }

    /// 若整定已收敛，返回最终整定增益
    pub const fn tuned_gains(&self) -> Option<AutoTuneGains> {
        if matches!(self.state, AutoTuneState::Converged) {
            Some(self.candidate_gains)
        } else {
            None
        }
    }

    /// 返回当前生效增益（试验中为候选增益，失败/空闲时为安全基线增益）
    pub const fn active_gains(&self) -> AutoTuneGains {
        self.candidate_gains
    }

    /// 以控制周期 `dt_s` 推进 AutoTune 状态机
    pub fn update(
        &mut self,
        dt_s: f32,
        gyro_rad_s: [f32; 3],
        euler_rad: [f32; 3],
    ) -> AutoTuneOutput {
        let dt = clamp_f32(dt_s, 1e-4, 0.05);

        let axis = match self.state {
            AutoTuneState::TestingRoll => 0usize,
            AutoTuneState::TestingPitch => 1usize,
            AutoTuneState::Idle | AutoTuneState::Converged | AutoTuneState::Failed => {
                return AutoTuneOutput {
                    state: self.state,
                    rate_twitch_rad_s: [0.0; 3],
                    active_gains: self.candidate_gains,
                };
            }
        };

        // 实时安全护栏：角速率发散或姿态过倾立即中止并回滚基线增益
        if !gyro_rad_s[axis].is_finite()
            || !euler_rad[axis].is_finite()
            || libm::fabsf(gyro_rad_s[axis]) > self.config.max_safe_rate_rad_s
            || libm::fabsf(euler_rad[axis]) > self.config.max_safe_angle_rad
        {
            self.candidate_gains = self.baseline_gains;
            self.state = AutoTuneState::Failed;
            return AutoTuneOutput {
                state: self.state,
                rate_twitch_rad_s: [0.0; 3],
                active_gains: self.candidate_gains,
            };
        }

        let mut twitch = [0.0f32; 3];
        self.phase_timer_s += dt;

        match self.phase {
            TwitchPhase::Settling => {
                if self.phase_timer_s >= self.config.settle_duration_s
                    && libm::fabsf(gyro_rad_s[axis]) < 0.25
                {
                    self.phase = TwitchPhase::Exciting;
                    self.phase_timer_s = 0.0;
                    self.peak_rate = 0.0;
                    self.post_peak_timer_s = 0.0;
                    self.rise_time_s = None;
                }
            }
            TwitchPhase::Exciting => {
                let target_mag = self.config.twitch_rate_rad_s.max(0.2);
                let signed_rate = gyro_rad_s[axis] * self.twitch_sign;

                if signed_rate > self.peak_rate {
                    self.peak_rate = signed_rate;
                    self.post_peak_timer_s = 0.0;
                } else if self.peak_rate >= target_mag * 0.85 && signed_rate < self.peak_rate * 0.96
                {
                    self.post_peak_timer_s += dt;
                }

                if self.rise_time_s.is_none() && signed_rate >= target_mag * 0.90 {
                    self.rise_time_s = Some(self.phase_timer_s);
                }

                let angle_limit_reached =
                    libm::fabsf(euler_rad[axis]) >= self.config.max_safe_angle_rad * 0.55;
                let peak_settled = self.post_peak_timer_s >= 0.04;
                let timed_out = self.phase_timer_s >= self.config.max_twitch_duration_s;

                if peak_settled || angle_limit_reached || timed_out {
                    self.evaluate_twitch(axis);
                    self.phase = TwitchPhase::Settling;
                    self.phase_timer_s = 0.0;
                    self.twitch_sign = -self.twitch_sign;
                } else {
                    twitch[axis] = self.twitch_sign * target_mag;
                }
            }
        }

        AutoTuneOutput {
            state: self.state,
            rate_twitch_rad_s: twitch,
            active_gains: self.candidate_gains,
        }
    }

    fn evaluate_twitch(&mut self, axis: usize) {
        self.iteration = self.iteration.saturating_add(1);
        let target = self.config.twitch_rate_rad_s.max(0.2);
        let overshoot = (self.peak_rate - target) / target;
        let rise_t = self
            .rise_time_s
            .unwrap_or(self.config.max_twitch_duration_s);

        let aggr = clamp_f32(self.config.aggressiveness, 0.02, 0.35);
        let os_high = aggr * 1.6;
        let os_low = -0.08;

        let gains = if axis == 0 {
            &mut self.candidate_gains.roll
        } else {
            &mut self.candidate_gains.pitch
        };

        let dir: i8;
        if overshoot > os_high {
            // 超调过大（欠阻尼）：增加微分阻尼并适度回调比例增益
            dir = -1;
            if self.last_dir == 1 {
                self.step_scale = (self.step_scale * 0.72).max(0.06);
            }
            gains.rate_kd *= 1.0 + self.step_scale;
            gains.rate_kp *= 1.0 - 0.35 * self.step_scale;
            self.stable_hits = 0;
        } else if overshoot < os_low || rise_t > self.config.target_rise_time_s {
            // 响应迟钝或未达到目标角速率（过阻尼/低增益）：提升比例增益并微减阻尼
            dir = 1;
            if self.last_dir == -1 {
                self.step_scale = (self.step_scale * 0.72).max(0.06);
            }
            gains.rate_kp *= 1.0 + self.step_scale;
            gains.rate_kd *= 1.0 - 0.25 * self.step_scale;
            self.stable_hits = 0;
        } else {
            // 命中目标超调带与响应速度要求
            dir = 0;
            self.stable_hits = self.stable_hits.saturating_add(1);
        }

        self.last_dir = dir;
        // 同步更新积分项与外环角度 P（rise_t 越快允许更高角度 P）
        gains.rate_ki = gains.rate_kp;
        let suggested_ang_kp = 0.75 / rise_t.max(0.06);
        gains.angle_kp = clamp_f32(
            suggested_ang_kp,
            self.config.min_angle_kp,
            self.config.max_angle_kp,
        );
        self.clamp_candidate_gains();

        // 正反两次通过即收敛；若达最大轮数且当前表现合理也接受收敛，否则标记失败
        let converged_axis = self.stable_hits >= 2
            || (self.iteration >= self.config.max_iterations_per_axis
                && self.peak_rate >= target * 0.85
                && overshoot <= aggr * 2.5);

        if converged_axis {
            self.advance_axis();
        } else if self.iteration >= self.config.max_iterations_per_axis {
            self.candidate_gains = self.baseline_gains;
            self.state = AutoTuneState::Failed;
        }
    }

    fn advance_axis(&mut self) {
        match self.state {
            AutoTuneState::TestingRoll => {
                self.state = AutoTuneState::TestingPitch;
                self.reset_axis_progress();
            }
            AutoTuneState::TestingPitch => {
                self.state = AutoTuneState::Converged;
            }
            _ => {}
        }
    }

    fn reset_axis_progress(&mut self) {
        self.phase = TwitchPhase::Settling;
        self.phase_timer_s = 0.0;
        self.twitch_sign = 1.0;
        self.peak_rate = 0.0;
        self.post_peak_timer_s = 0.0;
        self.rise_time_s = None;
        self.iteration = 0;
        self.stable_hits = 0;
        self.step_scale = 0.28;
        self.last_dir = 0;
    }

    fn clamp_candidate_gains(&mut self) {
        for g in [
            &mut self.candidate_gains.roll,
            &mut self.candidate_gains.pitch,
        ] {
            g.rate_kp = clamp_f32(g.rate_kp, self.config.min_rate_kp, self.config.max_rate_kp);
            g.rate_ki = clamp_f32(g.rate_ki, self.config.min_rate_kp, self.config.max_rate_kp);
            g.rate_kd = clamp_f32(g.rate_kd, self.config.min_rate_kd, self.config.max_rate_kd);
            g.angle_kp = clamp_f32(
                g.angle_kp,
                self.config.min_angle_kp,
                self.config.max_angle_kp,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 简化二阶执行器+刚体角速率仿真器，验证 AutoTune 在真实闭环下的收敛性
    fn simulate_autotune(
        initial: CoreParams,
        motor_tau: f32,
    ) -> (AutoTuneState, Option<AutoTuneGains>) {
        let mut tuner = AutoTuneController::new(AutoTuneConfig::default());
        tuner.start(&initial);

        let dt = 0.002f32; // 500 Hz
        let mut euler = [0.0f32; 3];
        let mut omega = [0.0f32; 3];
        let mut prev_omega = [0.0f32; 3];
        let mut act_torque = [0.0f32; 3];
        let mut rate_int = [0.0f32; 3];

        // 刚体参数（含电调/电机一阶惯性滞后）
        let inertia = [0.024f32, 0.028, 0.045];
        let max_torque = [2.6f32, 2.6, 1.2];
        let damp = 0.06f32;

        for _ in 0..20_000 {
            let out = tuner.update(dt, omega, euler);
            if matches!(out.state, AutoTuneState::Converged | AutoTuneState::Failed) {
                return (out.state, tuner.tuned_gains());
            }

            let kp = [
                out.active_gains.roll.rate_kp,
                out.active_gains.pitch.rate_kp,
                0.18,
            ];
            let kd = [
                out.active_gains.roll.rate_kd,
                out.active_gains.pitch.rate_kd,
                0.0,
            ];
            let ki = [
                out.active_gains.roll.rate_ki * 0.5,
                out.active_gains.pitch.rate_ki * 0.5,
                0.02,
            ];

            for i in 0..2 {
                // 静置期间通过弱角度回正控制让机身回平；激励期间追踪目标角速率脉冲
                let target_rate = if libm::fabsf(out.rate_twitch_rad_s[i]) > 1e-3 {
                    out.rate_twitch_rad_s[i]
                } else {
                    -4.5 * euler[i]
                };
                let err = target_rate - omega[i];
                rate_int[i] = clamp_f32(rate_int[i] + err * ki[i] * dt, -0.2, 0.2);
                let d_omega = (omega[i] - prev_omega[i]) / dt;
                let cmd = clamp_f32(kp[i] * err + rate_int[i] - kd[i] * d_omega, -1.0, 1.0);
                act_torque[i] += (dt / motor_tau) * (cmd * max_torque[i] - act_torque[i]);
                let alpha = (act_torque[i] - damp * omega[i]) / inertia[i];
                prev_omega[i] = omega[i];
                omega[i] += alpha * dt;
                euler[i] += omega[i] * dt;
            }
        }
        (tuner.state(), tuner.tuned_gains())
    }

    #[test]
    fn autotune_converges_from_sluggish_initial_gains() {
        let sluggish = CoreParams {
            roll_rate_kp: 0.04,
            roll_rate_kd: 0.001,
            pitch_rate_kp: 0.045,
            pitch_rate_kd: 0.001,
            ..Default::default()
        };

        let (state, gains) = simulate_autotune(sluggish, 0.015);
        assert_eq!(state, AutoTuneState::Converged);
        let g = gains.expect("converged autotune must yield tuned gains");
        assert!(
            g.roll.rate_kp > sluggish.roll_rate_kp,
            "roll Kp should increase from sluggish"
        );
        assert!(
            g.pitch.rate_kp > sluggish.pitch_rate_kp,
            "pitch Kp should increase from sluggish"
        );
        assert!(g.roll.angle_kp >= 2.0 && g.roll.angle_kp <= 10.0);
    }

    #[test]
    fn autotune_converges_from_underdamped_initial_gains() {
        let underdamped = CoreParams {
            roll_rate_kp: 0.60,
            roll_rate_kd: 0.0005,
            pitch_rate_kp: 0.60,
            pitch_rate_kd: 0.0005,
            ..Default::default()
        };

        let (state, gains) = simulate_autotune(underdamped, 0.045);
        assert_eq!(state, AutoTuneState::Converged);
        let g = gains.expect("converged autotune must yield tuned gains");
        assert!(
            g.roll.rate_kd > underdamped.roll_rate_kd && g.roll.rate_kp < underdamped.roll_rate_kp,
            "autotune should increase Kd and reduce Kp on underdamped roll axis: {:?}",
            g.roll
        );
    }

    #[test]
    fn autotune_aborts_safely_on_excessive_angle_or_rate() {
        let mut tuner = AutoTuneController::default();
        let initial = CoreParams::default();
        tuner.start(&initial);
        let out = tuner.update(0.002, [6.5, 0.0, 0.0], [0.0, 0.0, 0.0]);
        assert_eq!(out.state, AutoTuneState::Failed);
        assert!(tuner.tuned_gains().is_none());
        assert!((out.active_gains.roll.rate_kp - initial.roll_rate_kp).abs() < 1e-6);
    }
}
