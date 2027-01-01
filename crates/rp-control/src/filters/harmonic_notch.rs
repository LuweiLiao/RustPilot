//! 单一职责：三轴动态谐波陷波滤波器组（FFT / RPM / 油门模型 / 多电机 eRPM 遥测驱动）与电机失速检测。

use rp_math::clamp_f32;

use super::BiquadNotch;

/// 三轴动态谐波陷波滤波器组（默认 3 次谐波：基频 + 2× + 3×）
#[derive(Copy, Clone, Debug)]
pub struct HarmonicNotchBank<const HARMONICS: usize = 3> {
    notches: [[BiquadNotch; HARMONICS]; 3],
    sample_hz: f32,
    bandwidth_hz: f32,
    attenuation_db: f32,
    min_freq_hz: f32,
    max_freq_hz: f32,
    center_hz: f32,
    freq_smoothing_alpha: f32,
    harmonic_mask: u32,
}

impl<const HARMONICS: usize> HarmonicNotchBank<HARMONICS> {
    /// 创建三轴谐波陷波滤波器组并立即配置基频及各次谐波
    pub fn new(sample_hz: f32, center_hz: f32, bandwidth_hz: f32, attenuation_db: f32) -> Self {
        let safe_fs = if sample_hz.is_finite() && sample_hz > 10.0 {
            sample_hz
        } else {
            1000.0
        };
        let min_freq_hz = 45.0;
        let max_freq_hz = safe_fs * 0.45;
        let init_center = clamp_f32(center_hz, min_freq_hz, max_freq_hz);
        let mut bank = Self {
            notches: [[BiquadNotch::passthrough(); HARMONICS]; 3],
            sample_hz: safe_fs,
            bandwidth_hz: clamp_f32(bandwidth_hz, 0.5, safe_fs * 0.25),
            attenuation_db: clamp_f32(attenuation_db, 0.0, 80.0),
            min_freq_hz,
            max_freq_hz,
            center_hz: init_center,
            freq_smoothing_alpha: 1.0,
            harmonic_mask: if HARMONICS >= 32 {
                u32::MAX
            } else {
                (1u32 << HARMONICS) - 1
            },
        };
        bank.reconfigure_all(init_center);
        bank
    }

    /// 配置中心频率跟踪的合法范围 `[min_hz, max_hz]`
    pub fn set_freq_bounds(&mut self, min_hz: f32, max_hz: f32) {
        let safe_max = clamp_f32(max_hz, 1.0, self.sample_hz * 0.47);
        let safe_min = clamp_f32(min_hz.max(45.0), 45.0, safe_max);
        self.min_freq_hz = safe_min;
        self.max_freq_hz = safe_max;
    }

    /// Configure enabled harmonics using the ArduPilot INS_HNTCH_HMNCS mask.
    pub fn set_harmonic_mask(&mut self, mask: u32) {
        self.harmonic_mask = mask;
        self.reconfigure_all(self.center_hz);
    }

    /// 设置中心频率更新的一阶平滑系数 `alpha`（`(0.0..=1.0]`，1.0 表示无滞后立即更新）
    pub fn set_freq_smoothing(&mut self, alpha: f32) {
        self.freq_smoothing_alpha = clamp_f32(alpha, 0.01, 1.0);
    }

    /// 按基频（来自 FFT 主频、电调 RPM 或油门模型）平滑更新基频 + 2× + 3× ... 谐波陷波
    pub fn update_center_freq(&mut self, base_hz: f32) {
        if !base_hz.is_finite() || base_hz <= 0.0 {
            return;
        }
        let target = clamp_f32(base_hz, self.min_freq_hz, self.max_freq_hz);
        let smoothed = self.center_hz + self.freq_smoothing_alpha * (target - self.center_hz);
        self.center_hz = clamp_f32(smoothed, self.min_freq_hz, self.max_freq_hz);
        self.reconfigure_all(self.center_hz);
    }

    /// 按电机转速 RPM 更新谐波陷波（`base_hz = rpm / 60.0`）
    pub fn update_from_rpm(&mut self, rpm: f32) {
        if rpm.is_finite() && rpm > 0.0 {
            self.update_center_freq(rpm / 60.0);
        }
    }

    /// 按 ArduPilot 悬停油门模型更新谐波陷波（`base_hz * sqrt(throttle / ref_throttle)`）
    pub fn update_from_throttle(&mut self, throttle: f32, ref_throttle: f32, ref_freq_hz: f32) {
        if !throttle.is_finite() || !ref_throttle.is_finite() || !ref_freq_hz.is_finite() {
            return;
        }
        let denom = ref_throttle.max(0.05);
        let ratio = clamp_f32(throttle / denom, 0.05, 4.0);
        self.update_center_freq(ref_freq_hz * libm::sqrtf(ratio));
    }

    fn reconfigure_all(&mut self, base_hz: f32) {
        for h in 0..HARMONICS {
            if (self.harmonic_mask & (1u32 << h)) == 0 {
                for axis in 0..3 {
                    self.notches[axis][h] = BiquadNotch::passthrough();
                }
                continue;
            }
            let mult = (h + 1) as f32;
            let harmonic_hz = base_hz * mult;
            // 等 Q 值缩放各次谐波带宽（与 ArduPilot HarmonicNotchFilter 一致）
            let harmonic_bw = self.bandwidth_hz * mult;
            for axis in 0..3 {
                self.notches[axis][h].reconfigure(
                    self.sample_hz,
                    harmonic_hz,
                    harmonic_bw,
                    self.attenuation_db,
                );
            }
        }
    }

    /// 对三轴陀螺仪采样执行级联谐波陷波滤波
    #[inline]
    pub fn apply(&mut self, gyro: [f32; 3]) -> [f32; 3] {
        let mut out = gyro;
        for (axis, slot) in out.iter_mut().enumerate() {
            let mut v = *slot;
            for h in 0..HARMONICS {
                v = self.notches[axis][h].apply(v);
            }
            *slot = v;
        }
        out
    }

    /// 将所有通道滤波状态复位
    pub fn reset(&mut self, gyro: [f32; 3]) {
        for (axis, &g) in gyro.iter().enumerate() {
            for h in 0..HARMONICS {
                self.notches[axis][h].reset(g);
            }
        }
    }

    /// 读取当前基频中心频率（Hz）
    #[inline(always)]
    pub const fn center_hz(&self) -> f32 {
        self.center_hz
    }

    /// 查询第 `harmonic_idx`（0 表示基频，1 表示 2× 谐波）是否处于有效工作区间（未超 Nyquist）
    pub fn harmonic_enabled(&self, harmonic_idx: usize) -> bool {
        harmonic_idx < HARMONICS && self.notches[0][harmonic_idx].is_enabled()
    }
}

/// 判定电机"正在旋转"所需的最低机械转速（rpm），低于此值的遥测视为无效
pub const ERPM_MIN_VALID_RPM: f32 = 300.0;
/// 失速检测：指令油门超过该值才检查转速
pub const STALL_CMD_THRESHOLD: f32 = 0.25;
/// 失速检测：指令油门超阈值时转速低于该值判定为失速/失步
pub const STALL_RPM_THRESHOLD: f32 = 1000.0;

impl<const HARMONICS: usize> HarmonicNotchBank<HARMONICS> {
    // --- 双向 DShot eRPM 遥测驱动（多电机基频跟踪、INS_HNTCH_HMNCS 谐波选择） ---

    /// 由多电机 eRPM 遥测更新谐波陷波，返回跟踪到的基频 Hz。
    ///
    /// - 基频取所有健康（`healthy_mask` 对应位为 1）且转速 `>= ERPM_MIN_VALID_RPM` 的电机 `rpm / 60` 的平均值；
    /// - 基频夹在 `[min_hz, max_hz]`，且上限不超过 `0.45 * sample_rate_hz`（Nyquist 保护）；
    /// - `slew_alpha` 为本次更新的一阶平滑系数（`(0, 1]`，1 表示立即跳变）；
    /// - 没有有效遥测时不改动陷波并返回 `0.0`，调用方可据此回退到 FFT 峰值跟踪。
    pub fn update_from_erpm(
        &mut self,
        motor_rpm: &[f32],
        healthy_mask: u16,
        min_hz: f32,
        max_hz: f32,
        slew_alpha: f32,
    ) -> f32 {
        let mut sum_hz = 0.0f32;
        let mut count = 0u32;
        for (i, &rpm) in motor_rpm.iter().enumerate().take(16) {
            if (healthy_mask & (1u16 << i)) == 0 || !rpm.is_finite() {
                continue;
            }
            let rpm = libm::fabsf(rpm);
            if rpm >= ERPM_MIN_VALID_RPM {
                sum_hz += rpm / 60.0;
                count += 1;
            }
        }
        if count == 0 || !min_hz.is_finite() || !max_hz.is_finite() {
            return 0.0;
        }
        let nyquist_guard = self.sample_hz * 0.45;
        let hi = max_hz.min(nyquist_guard);
        let lo = clamp_f32(min_hz, 1.0, hi);
        let target = clamp_f32(sum_hz / count as f32, lo, hi);

        let alpha = if slew_alpha.is_finite() {
            clamp_f32(slew_alpha, 0.01, 1.0)
        } else {
            1.0
        };
        let smoothed = clamp_f32(self.center_hz + alpha * (target - self.center_hz), lo, hi);
        self.center_hz = smoothed;
        self.reconfigure_all(smoothed);
        smoothed
    }

    /// 按 ArduPilot `INS_HNTCH_HMNCS` 位掩码选择启用的谐波（bit0 = 基频，bit1 = 2×，bit2 = 3× ...）
    pub fn update_harmonic_mask(&mut self, hmncs_bitmask: u8) {
        self.set_harmonic_mask(hmncs_bitmask as u32);
    }
}

/// 由指令油门与 eRPM 遥测推断电机健康掩码（bit k = 1 表示电机 k 健康）。
///
/// 已解锁且指令 `> STALL_CMD_THRESHOLD` 但转速 `< STALL_RPM_THRESHOLD`（或遥测非有限值）的电机判为失速/失步；
/// 上锁时不做判断，`motor_count` 内全部视为健康。`motor_count` 以外的位恒为 0。
pub fn motor_health_from_erpm(
    cmd: &[f32],
    erpm_rpm: &[f32],
    motor_count: usize,
    armed: bool,
) -> u16 {
    let n = motor_count.min(16);
    let mut mask = 0u16;
    for i in 0..n {
        let c = cmd.get(i).copied().unwrap_or(0.0);
        let rpm = erpm_rpm.get(i).copied().unwrap_or(0.0);
        let commanded = c.is_finite() && c > STALL_CMD_THRESHOLD;
        let stalled =
            armed && commanded && !(rpm.is_finite() && libm::fabsf(rpm) >= STALL_RPM_THRESHOLD);
        if !stalled {
            mask |= 1u16 << i;
        }
    }
    mask
}
