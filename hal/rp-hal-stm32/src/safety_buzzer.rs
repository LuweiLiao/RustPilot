#[cfg(not(feature = "stm32h743"))]
mod host {
    pub const SAFETY_POLL_MS: u64 = 50;
    pub const SAFETY_HOLD_TICKS: u8 = 20;
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum TonePattern {
        Startup,
        Arming,
        Disarm,
        CalSuccess,
        CalFail,
        SafetyToggle,
        FailsafeWarn,
    }
}
#[cfg(not(feature = "stm32h743"))]
pub use host::*;

#[cfg(feature = "stm32h743")]
mod hw {
    //! CUAV X7+ 硬件安全开关、安全指示灯与 `TIM15` 蜂鸣器旋律驱动（ArduPilot `AP_Notify` 兼容）。
    //!
    //! ## 硬件引脚映射（严格对齐 `CUAV-X7/hwdef.dat` & STM32H743BI）
    //! - `PE10` = `SAFETY_IN`：物理安全开关按键输入（`Pull::Down`，按下为高电平；长按 `>= 1.0 s` 切换安全锁）
    //! - `PE12` = `LED_SAFETY`：安全开关红色指示灯（`Output` 推挽输出；安全锁定双闪，安全解除常亮）
    //! - `PE5`  = `TIM15_CH1` (`ALARM`)：无源蜂鸣器 PWM 驱动（`SimplePwm`, `EdgeAlignedUp`, 50% 占空比发声，空闲 0% 静音）
    //!
    //! ## 安全设计原则
    //! 1. 上电默认 `SAFETY_ENGAGED = true`（安全锁定态），未长按解锁或参数关闭安全开关前禁止电机起转。
    //! 2. 安全按键采用 20 Hz 采样 + 1.0 s 连续长按去抖，单次长按仅翻转一次，松开后复位防误触发。
    //! 3. 蜂鸣器每次旋律播完或被 `NTF_BUZZ_TYPES == 0` 静音时无条件切回 `set_duty_cycle_fully_off()`，
    //!    防止蜂鸣器驱动管长期导通发热或持续鸣响。

    #![allow(dead_code)]

    use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

    use embassy_stm32::gpio::{Input, Level, Output, OutputType, Pull, Speed};
    use embassy_stm32::peripherals::{PE10, PE12, PE5, TIM15};
    use embassy_stm32::time::Hertz;
    use embassy_stm32::timer::low_level::CountingMode;
    use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
    use embassy_stm32::timer::Ch1;
    use embassy_stm32::Peri;
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::signal::Signal;
    use embassy_time::{Duration, Timer};

    /// 安全开关轮询周期（50 ms = 20 Hz）
    pub const SAFETY_POLL_MS: u64 = 50;

    /// 长按切换安全开关所需连续高电平拍数（20 × 50 ms = 1.0 s）
    pub const SAFETY_HOLD_TICKS: u8 = 20;

    /// 安全灯闪烁周期拍数（20 × 50 ms = 1.0 s，用于双闪节拍）
    const SAFETY_LED_CYCLE_TICKS: u8 = 20;

    /// 蜂鸣器允许驱动的安全音频范围（Hz）
    const BUZZER_MIN_FREQ_HZ: u32 = 100;
    const BUZZER_MAX_FREQ_HZ: u32 = 10_000;

    /// 蜂鸣器默认初始化载波频率（Hz）
    const BUZZER_INIT_FREQ_HZ: u32 = 2_000;

    /// ArduPilot `AP_Notify` 风格蜂鸣器提示音型
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum TonePattern {
        /// 上电启动完成和弦（Pixhawk/ArduPilot 经典开机音）
        Startup,
        /// 解锁起飞警示长音
        Arming,
        /// 上锁降落确认下行音
        Disarm,
        /// 传感器校准/预检成功提示音
        CalSuccess,
        /// 传感器校准失败或解锁预检拒绝低沉双音
        CalFail,
        /// 物理安全开关状态切换确认音
        SafetyToggle,
        /// 失控保护/低电压紧急告警音
        FailsafeWarn,
    }

    /// 单音符定义：`(频率 Hz, 持续时间 ms)`；`freq_hz == 0` 表示休止符（静音）
    type Note = (u32, u64);

    // --- ArduPilot AP_Notify 风格标准旋律表 ---
    const TONE_STARTUP: &[Note] = &[
        (523, 80),
        (0, 20),
        (659, 80),
        (0, 20),
        (784, 80),
        (0, 20),
        (1047, 160),
        (0, 40),
        (784, 80),
        (0, 20),
        (1047, 240),
    ];

    const TONE_ARMING: &[Note] = &[(1976, 120), (0, 40), (2637, 420)];

    const TONE_DISARM: &[Note] = &[(1568, 100), (0, 30), (1175, 100), (0, 30), (784, 220)];

    const TONE_CAL_SUCCESS: &[Note] = &[(1047, 90), (0, 25), (1319, 90), (0, 25), (1568, 180)];

    const TONE_CAL_FAIL: &[Note] = &[(440, 140), (0, 50), (330, 260)];

    const TONE_SAFETY_TOGGLE: &[Note] = &[(1760, 70), (0, 30), (2093, 110)];

    const TONE_FAILSAFE_WARN: &[Note] = &[
        (2400, 120),
        (0, 40),
        (1200, 120),
        (0, 40),
        (2400, 120),
        (0, 40),
        (1200, 180),
    ];

    // ============================================================================
    // 全局无锁安全状态与蜂鸣器事件信号
    // ============================================================================

    /// 全局物理安全开关状态：`true` = 安全锁定（SAFE），`false` = 安全解除（允许解锁起转）
    pub static SAFETY_ENGAGED: AtomicBool = AtomicBool::new(true);
    /// 系统已解锁时，物理安全键不能重新锁定电机。
    pub static SYSTEM_ARMED: AtomicBool = AtomicBool::new(false);

    /// `NTF_BUZZ_TYPES` 掩码缓存（默认 `1` = 启用板载蜂鸣器；设为 `0` 时全程静音）
    static BUZZER_TYPES: AtomicU8 = AtomicU8::new(1);

    /// 蜂鸣器旋律单槽最新事件信号（非阻塞触发，零堆分配）
    static TONE_SIGNAL: Signal<CriticalSectionRawMutex, TonePattern> = Signal::new();

    /// 查询当前安全开关是否处于锁定（SAFE）状态
    #[inline]
    pub fn is_safety_engaged() -> bool {
        SAFETY_ENGAGED.load(Ordering::Acquire)
    }

    /// 编程方式设置安全开关状态（例如依据 `BRD_SAFETYENABLE` 参数或地面站安全命令）
    #[inline]
    pub fn set_system_armed(armed: bool) {
        SYSTEM_ARMED.store(armed, Ordering::Release);
    }

    #[inline]
    pub fn set_safety_engaged(engaged: bool) {
        SAFETY_ENGAGED.store(engaged, Ordering::Release);
    }

    /// 同步 `NTF_BUZZ_TYPES` 参数掩码（`0` = 静音，非 `0` = 允许发声）
    #[inline]
    pub fn set_buzzer_types(types_mask: u8) {
        BUZZER_TYPES.store(types_mask, Ordering::Relaxed);
    }

    /// 读取当前 `NTF_BUZZ_TYPES` 掩码
    #[inline]
    pub fn buzzer_types() -> u8 {
        BUZZER_TYPES.load(Ordering::Relaxed)
    }

    /// 判断蜂鸣器当前是否允许发声（`NTF_BUZZ_TYPES != 0`）
    #[inline]
    pub fn is_buzzer_enabled() -> bool {
        buzzer_types() != 0
    }

    /// 非阻塞请求播放指定 ArduPilot 提示旋律（可安全从任意上下文调用）
    #[inline]
    pub fn play_tone(pattern: TonePattern) {
        TONE_SIGNAL.signal(pattern);
    }

    /// 返回指定音型对应的音符序列
    #[inline]
    pub const fn pattern_notes(pattern: TonePattern) -> &'static [Note] {
        match pattern {
            TonePattern::Startup => TONE_STARTUP,
            TonePattern::Arming => TONE_ARMING,
            TonePattern::Disarm => TONE_DISARM,
            TonePattern::CalSuccess => TONE_CAL_SUCCESS,
            TonePattern::CalFail => TONE_CAL_FAIL,
            TonePattern::SafetyToggle => TONE_SAFETY_TOGGLE,
            TonePattern::FailsafeWarn => TONE_FAILSAFE_WARN,
        }
    }

    // ============================================================================
    // 异步后台任务：安全开关与指示灯 / `TIM15` 蜂鸣器旋律播放
    // ============================================================================

    /// CUAV X7+ 安全开关与安全 LED 任务（20 Hz 轮询 `PE10` 长按 1.0 s 翻转 + 驱动 `PE12`）
    ///
    /// - `SAFETY_ENGAGED == true`（安全锁定）：`PE12` 按 ArduPilot 标准 1 Hz 双闪
    /// - `SAFETY_ENGAGED == false`（已解除/就绪）：`PE12` 常亮
    pub async fn run_safety_switch_loop(
        safety_in_pe10: Peri<'static, PE10>,
        led_safety_pe12: Peri<'static, PE12>,
    ) -> ! {
        let safety_btn = Input::new(safety_in_pe10, Pull::Down);
        let mut safety_led = Output::new(led_safety_pe12, Level::Low, Speed::Low);

        let mut hold_ticks: u8 = 0;
        let mut toggled_this_press = false;
        let mut led_phase: u8 = 0;

        loop {
            if safety_btn.is_high() {
                if !toggled_this_press {
                    hold_ticks = hold_ticks.saturating_add(1);
                    if hold_ticks >= SAFETY_HOLD_TICKS {
                        let next_engaged = !is_safety_engaged();
                        // ArduPilot 安全键只允许在未解锁状态下重新锁定。
                        if !(SYSTEM_ARMED.load(Ordering::Acquire) && next_engaged) {
                            set_safety_engaged(next_engaged);
                            play_tone(TonePattern::SafetyToggle);
                        }
                        toggled_this_press = true;
                    }
                }
            } else {
                hold_ticks = 0;
                toggled_this_press = false;
            }

            // ArduPilot 安全灯规范：锁定态 1 Hz 双闪（0..100ms 亮, 100..200ms 灭, 200..300ms 亮, 300..1000ms 灭），解除态常亮
            let led_on = if is_safety_engaged() {
                matches!(led_phase, 0 | 1 | 4 | 5)
            } else {
                true
            };
            safety_led.set_level(if led_on { Level::High } else { Level::Low });

            led_phase = (led_phase + 1) % SAFETY_LED_CYCLE_TICKS;
            Timer::after(Duration::from_millis(SAFETY_POLL_MS)).await;
        }
    }

    /// CUAV X7+ `TIM15_CH1` (`PE5`) 蜂鸣器旋律播放任务
    ///
    /// 响应 [`play_tone`] 信号；仅在 `NTF_BUZZ_TYPES != 0` 时以 50% 占空比驱动无源蜂鸣器，
    /// 每段旋律结束后严格恢复 `set_duty_cycle_fully_off()`（0% 占空比静音）。
    pub async fn run_buzzer_tone_loop(
        tim15: Peri<'static, TIM15>,
        alarm_pe5: Peri<'static, PE5>,
    ) -> ! {
        let ch1_pin: PwmPin<'static, TIM15, Ch1> = PwmPin::new(alarm_pe5, OutputType::PushPull);
        let mut pwm = SimplePwm::new(
            tim15,
            Some(ch1_pin),
            None,
            None,
            None,
            Hertz(BUZZER_INIT_FREQ_HZ),
            CountingMode::EdgeAlignedUp,
        );

        // 关键安全初始化：先将占空比置 0 再使能通道，保证上电全程静音
        pwm.ch1().set_duty_cycle_fully_off();
        pwm.ch1().enable();

        loop {
            let pattern = TONE_SIGNAL.wait().await;
            if !is_buzzer_enabled() {
                pwm.ch1().set_duty_cycle_fully_off();
                continue;
            }

            for &(freq_hz, duration_ms) in pattern_notes(pattern) {
                if freq_hz == 0 || !is_buzzer_enabled() {
                    pwm.ch1().set_duty_cycle_fully_off();
                } else {
                    let clamped_hz = freq_hz.clamp(BUZZER_MIN_FREQ_HZ, BUZZER_MAX_FREQ_HZ);
                    // 切频前先清零占空比，防止旧比较值瞬间大于新周期 ARR
                    pwm.ch1().set_duty_cycle_fully_off();
                    pwm.set_frequency(Hertz(clamped_hz));
                    pwm.ch1().set_duty_cycle_percent(50);
                }
                Timer::after(Duration::from_millis(duration_ms)).await;
            }

            // 旋律结束无条件归零静音
            pwm.ch1().set_duty_cycle_fully_off();
        }
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
