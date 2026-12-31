#[cfg(not(feature = "stm32h743"))]
mod host {
    pub const PWM_MIN_US: u16 = 1000;
    pub const PWM_MAX_US: u16 = 2000;
    pub const PWM_MOTOR_DISARMED_US: u16 = 1000;
    pub const PWM_SERVO_DISARMED_US: u16 = 1500;
    pub const DEFAULT_GROUP0_FREQ_HZ: u32 = 400;
    pub const DEFAULT_GROUP1_FREQ_HZ: u32 = 50;
    pub const MIN_PWM_FREQ_HZ: u32 = 50;
    pub const MAX_PWM_FREQ_HZ: u32 = 490;
    pub const PWM_CHANNEL_COUNT: usize = 8;
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum ChannelRole {
        Motor,
        Servo,
    }
    impl ChannelRole {
        pub const fn disarmed_us(self) -> u16 {
            match self {
                Self::Motor => 1000,
                Self::Servo => 1500,
            }
        }
    }
    pub const fn pulse_us_to_duty(p: u16, max: u32, f: u32) -> u32 {
        let p = if p < 1000 {
            1000
        } else if p > 2000 {
            2000
        } else {
            p
        } as u32;
        p * max / (1_000_000 / f)
    }
}
#[cfg(not(feature = "stm32h743"))]
pub use host::*;

#[cfg(feature = "stm32h743")]
mod hw {
    //! CUAV X7+ 8 路硬件 PWM 输出驱动（`TIM5` 400Hz 旋翼电机组 + `TIM4` 50Hz 舵机/辅助组）。
    //!
    //! ## 硬件引脚映射（严格对齐 `boards/cuav-x7plus/board.toml` & CUAV-X7 `hwdef.dat`）
    //! - Group 0 (`TIM5`, 默认 400 Hz, 周期 2500 μs):
    //!   * `CH1 = PH10` (M1 / SERVO1)
    //!   * `CH2 = PH11` (M2 / SERVO2)
    //!   * `CH3 = PH12` (M3 / SERVO3)
    //!   * `CH4 = PI0`  (M4 / SERVO4)
    //! - Group 1 (`TIM4`, 默认 50 Hz, 周期 20000 μs):
    //!   * `CH1 = PD12` (M5 / SERVO5)
    //!   * `CH2 = PD13` (M6 / SERVO6)
    //!   * `CH3 = PD14` (M7 / SERVO7)
    //!   * `CH4 = PD15` (M8 / SERVO8)
    //!
    //! ## 硬安全红线
    //! 1. 上电初始化时，先向全部 8 路比较寄存器写入安全未解锁脉宽（电机 1000 μs、舵机 1500 μs），
    //!    再使能定时通道输出（`CCxE = 1`），杜绝上电瞬间输出 0 μs 或异常脉宽。
    //! 2. `apply_command(&ActuatorCommand)` 在 `!cmd.armed` 时**无条件忽略** `cmd.pwm_us`，
    //!    强制输出未解锁安全脉宽（电机 1000 μs / 舵机 1500 μs）。
    //! 3. 仅在 `cmd.armed == true` 时将 `cmd.pwm_us[0..8]` 严格限幅至 `[1000..=2000] μs` 后写入硬件 CCR。

    use embassy_stm32::gpio::OutputType;
    use embassy_stm32::peripherals::{PD12, PD13, PD14, PD15, PH10, PH11, PH12, PI0, TIM4, TIM5};
    use embassy_stm32::time::Hertz;
    use embassy_stm32::timer::low_level::CountingMode;
    use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
    use embassy_stm32::timer::{Ch1, Ch2, Ch3, Ch4, Channel};
    use embassy_stm32::Peri;
    use rp_bus::ActuatorCommand;

    /// 标准 PWM 脉宽下限（微秒）
    pub const PWM_MIN_US: u16 = 1000;
    /// 标准 PWM 脉宽上限（微秒）
    pub const PWM_MAX_US: u16 = 2000;
    /// 未解锁状态下电机通道强制安全脉宽（1000 μs 停转）
    pub const PWM_MOTOR_DISARMED_US: u16 = 1000;
    /// 未解锁状态下舵机/辅助通道强制安全脉宽（1500 μs 中立位）
    pub const PWM_SERVO_DISARMED_US: u16 = 1500;

    /// Group 0 (`TIM5`, M1..M4) 默认刷新率：400 Hz（旋翼电调）
    pub const DEFAULT_GROUP0_FREQ_HZ: u32 = 400;
    /// Group 1 (`TIM4`, M5..M8) 默认刷新率：50 Hz（舵机/倾转机构/辅助）
    pub const DEFAULT_GROUP1_FREQ_HZ: u32 = 50;

    /// 允许设置的硬件 PWM 频率安全范围（防止 >490 Hz 导致 2000 μs 脉宽溢出周期）
    pub const MIN_PWM_FREQ_HZ: u32 = 50;
    pub const MAX_PWM_FREQ_HZ: u32 = 490;

    /// 本驱动管理的硬件通道总数（M1..M8）
    pub const PWM_CHANNEL_COUNT: usize = 8;

    /// 通道安全角色（决定 `!armed` 时的硬件强制安全输出脉宽）
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum ChannelRole {
        /// 推进电机电调：未解锁强制 1000 μs
        Motor,
        /// 舵面/倾转舵机/辅助：未解锁强制 1500 μs
        Servo,
    }

    impl ChannelRole {
        #[inline(always)]
        pub const fn disarmed_us(self) -> u16 {
            match self {
                Self::Motor => PWM_MOTOR_DISARMED_US,
                Self::Servo => PWM_SERVO_DISARMED_US,
            }
        }
    }

    /// CUAV X7+ 8 路硬件 PWM 输出驱动
    #[allow(missing_debug_implementations)]
    pub struct Stm32PwmOutputs<'d> {
        group0: SimplePwm<'d, TIM5>,
        group1: SimplePwm<'d, TIM4>,
        group0_freq_hz: u32,
        group1_freq_hz: u32,
        group0_max_duty: u32,
        group1_max_duty: u32,
        roles: [ChannelRole; PWM_CHANNEL_COUNT],
        last_us: [u16; PWM_CHANNEL_COUNT],
    }

    impl<'d> Stm32PwmOutputs<'d> {
        /// 初始化 CUAV X7+ M1..M8 硬件 PWM 输出（默认全未解锁安全态并使能通道输出）
        /// - Group 0 (`TIM5`, 400 Hz): `PH10 (M1)`, `PH11 (M2)`, `PH12 (M3)`, `PI0 (M4)` -> `Motor` (1000 μs)
        /// - Group 1 (`TIM4`, 50 Hz):  `PD12 (M5)`, `PD13 (M6)`, `PD14 (M7)`, `PD15 (M8)` -> `Servo` (1500 μs)
        #[allow(clippy::too_many_arguments)]
        pub fn new(
            tim5: Peri<'d, TIM5>,
            m1_ph10: Peri<'d, PH10>,
            m2_ph11: Peri<'d, PH11>,
            m3_ph12: Peri<'d, PH12>,
            m4_pi0: Peri<'d, PI0>,
            tim4: Peri<'d, TIM4>,
            m5_pd12: Peri<'d, PD12>,
            m6_pd13: Peri<'d, PD13>,
            m7_pd14: Peri<'d, PD14>,
            m8_pd15: Peri<'d, PD15>,
        ) -> Self {
            let g0_ch1: PwmPin<'d, TIM5, Ch1> = PwmPin::new(m1_ph10, OutputType::PushPull);
            let g0_ch2: PwmPin<'d, TIM5, Ch2> = PwmPin::new(m2_ph11, OutputType::PushPull);
            let g0_ch3: PwmPin<'d, TIM5, Ch3> = PwmPin::new(m3_ph12, OutputType::PushPull);
            let g0_ch4: PwmPin<'d, TIM5, Ch4> = PwmPin::new(m4_pi0, OutputType::PushPull);

            let g1_ch1: PwmPin<'d, TIM4, Ch1> = PwmPin::new(m5_pd12, OutputType::PushPull);
            let g1_ch2: PwmPin<'d, TIM4, Ch2> = PwmPin::new(m6_pd13, OutputType::PushPull);
            let g1_ch3: PwmPin<'d, TIM4, Ch3> = PwmPin::new(m7_pd14, OutputType::PushPull);
            let g1_ch4: PwmPin<'d, TIM4, Ch4> = PwmPin::new(m8_pd15, OutputType::PushPull);

            let group0 = SimplePwm::new(
                tim5,
                Some(g0_ch1),
                Some(g0_ch2),
                Some(g0_ch3),
                Some(g0_ch4),
                Hertz(DEFAULT_GROUP0_FREQ_HZ),
                CountingMode::EdgeAlignedUp,
            );
            let group1 = SimplePwm::new(
                tim4,
                Some(g1_ch1),
                Some(g1_ch2),
                Some(g1_ch3),
                Some(g1_ch4),
                Hertz(DEFAULT_GROUP1_FREQ_HZ),
                CountingMode::EdgeAlignedUp,
            );

            let group0_max_duty = group0.max_duty_cycle();
            let group1_max_duty = group1.max_duty_cycle();

            let roles = [
                ChannelRole::Motor,
                ChannelRole::Motor,
                ChannelRole::Motor,
                ChannelRole::Motor,
                ChannelRole::Servo,
                ChannelRole::Servo,
                ChannelRole::Servo,
                ChannelRole::Servo,
            ];

            let mut this = Self {
                group0,
                group1,
                group0_freq_hz: DEFAULT_GROUP0_FREQ_HZ,
                group1_freq_hz: DEFAULT_GROUP1_FREQ_HZ,
                group0_max_duty,
                group1_max_duty,
                roles,
                last_us: [
                    PWM_MOTOR_DISARMED_US,
                    PWM_MOTOR_DISARMED_US,
                    PWM_MOTOR_DISARMED_US,
                    PWM_MOTOR_DISARMED_US,
                    PWM_SERVO_DISARMED_US,
                    PWM_SERVO_DISARMED_US,
                    PWM_SERVO_DISARMED_US,
                    PWM_SERVO_DISARMED_US,
                ],
            };

            // 关键安全顺序：先预装载全部安全未解锁脉宽，再使能 8 路硬件输出通道
            this.force_disarmed_safe();
            this.enable_all();
            this
        }

        /// 配置单个通道的角色（例如倾转三旋翼/六旋翼自定义电机与舵机分配）
        pub fn set_channel_role(&mut self, index: usize, role: ChannelRole) {
            if index < PWM_CHANNEL_COUNT {
                self.roles[index] = role;
            }
        }

        /// 调整 Group 0 (`TIM5`, M1..M4) PWM 频率（限幅 `[50..=490] Hz`），并按新周期重写当前脉宽
        pub fn set_group0_frequency(&mut self, freq_hz: u32) {
            let clamped = freq_hz.clamp(MIN_PWM_FREQ_HZ, MAX_PWM_FREQ_HZ);
            self.group0.set_frequency(Hertz(clamped));
            self.group0_freq_hz = clamped;
            self.group0_max_duty = self.group0.max_duty_cycle();
            for ch in 0..4 {
                let us = self.last_us[ch];
                self.write_channel_us(ch, us);
            }
        }

        /// 调整 Group 1 (`TIM4`, M5..M8) PWM 频率（限幅 `[50..=490] Hz`），并按新周期重写当前脉宽
        pub fn set_group1_frequency(&mut self, freq_hz: u32) {
            let clamped = freq_hz.clamp(MIN_PWM_FREQ_HZ, MAX_PWM_FREQ_HZ);
            self.group1.set_frequency(Hertz(clamped));
            self.group1_freq_hz = clamped;
            self.group1_max_duty = self.group1.max_duty_cycle();
            for ch in 4..8 {
                let us = self.last_us[ch];
                self.write_channel_us(ch, us);
            }
        }

        /// 严格按安全红线将执行器指令写入 8 路硬件 PWM 比较寄存器：
        /// - `!cmd.armed`：忽略 `cmd.pwm_us`，强制所有电机通道输出 `1000 μs`、舵机通道输出 `1500 μs`
        /// - `cmd.armed`：将 `cmd.pwm_us[0..8]` 限幅到 `[1000..=2000] μs` 后写入硬件 CCR
        #[inline]
        pub fn apply_command(&mut self, cmd: &ActuatorCommand) {
            if !cmd.armed {
                self.force_disarmed_safe();
                return;
            }
            for i in 0..PWM_CHANNEL_COUNT {
                let us = cmd.pwm_us[i].clamp(PWM_MIN_US, PWM_MAX_US);
                self.write_channel_us(i, us);
            }
        }

        /// 仅供已通过 `MotorTestController` 安全门禁的未解锁电机测试写入测试脉宽
        #[inline]
        pub fn apply_motor_test_us(&mut self, pwm_us: &[u16; PWM_CHANNEL_COUNT]) {
            for (i, &us) in pwm_us.iter().enumerate() {
                self.write_channel_us(i, us);
            }
        }

        /// 立即强制全部 8 路输出进入未解锁安全脉宽（电机 1000 μs / 舵机 1500 μs）
        #[inline]
        pub fn force_disarmed_safe(&mut self) {
            for i in 0..PWM_CHANNEL_COUNT {
                let safe_us = self.roles[i].disarmed_us();
                self.write_channel_us(i, safe_us);
            }
        }

        /// 使能全部 8 路定时器比较输出通道
        pub fn enable_all(&mut self) {
            for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
                self.group0.channel(ch).enable();
                self.group1.channel(ch).enable();
            }
        }

        /// 关闭全部 8 路定时器比较输出通道（紧急硬关断）
        pub fn disable_all(&mut self) {
            for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
                self.group0.channel(ch).disable();
                self.group1.channel(ch).disable();
            }
        }

        /// 返回最近一次实际写入硬件寄存器的 8 路脉宽（微秒，供遥测 `SERVO_OUTPUT_RAW`）
        #[inline]
        pub const fn last_applied_us(&self) -> [u16; PWM_CHANNEL_COUNT] {
            self.last_us
        }

        #[inline]
        fn write_channel_us(&mut self, index: usize, pulse_us: u16) {
            let clamped_us = pulse_us.clamp(PWM_MIN_US, PWM_MAX_US);
            self.last_us[index] = clamped_us;

            match index {
                0 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group0_freq_hz, self.group0_max_duty);
                    self.group0.ch1().set_duty_cycle(duty);
                }
                1 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group0_freq_hz, self.group0_max_duty);
                    self.group0.ch2().set_duty_cycle(duty);
                }
                2 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group0_freq_hz, self.group0_max_duty);
                    self.group0.ch3().set_duty_cycle(duty);
                }
                3 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group0_freq_hz, self.group0_max_duty);
                    self.group0.ch4().set_duty_cycle(duty);
                }
                4 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group1_freq_hz, self.group1_max_duty);
                    self.group1.ch1().set_duty_cycle(duty);
                }
                5 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group1_freq_hz, self.group1_max_duty);
                    self.group1.ch2().set_duty_cycle(duty);
                }
                6 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group1_freq_hz, self.group1_max_duty);
                    self.group1.ch3().set_duty_cycle(duty);
                }
                7 => {
                    let duty =
                        pulse_us_to_duty(clamped_us, self.group1_freq_hz, self.group1_max_duty);
                    self.group1.ch4().set_duty_cycle(duty);
                }
                _ => {}
            }
        }
    }

    /// 紧急硬件停机。该函数只访问 PAC 寄存器，不分配、不等待，也不使用锁或异步运行时。
    /// 调用方应在进入 panic/HardFault 后先屏蔽中断。
    #[allow(clippy::missing_safety_doc)]
    pub unsafe fn emergency_kill_all_outputs() {
        use embassy_stm32::pac;
        // 先停 DMA 和定时器 DMA 请求，避免 DMA 在 GPIO 改为低电平后再次写回 CCR。
        for i in 0..8 {
            let st = pac::DMA1.st(i);
            st.cr().modify(|w| w.0 &= !1);
            for _ in 0..1024 {
                if !st.cr().read().en() {
                    break;
                }
            }
        }
        pac::TIM5.dier().write(|w| w.0 = 0);
        pac::TIM5.ccr(0).write(|w| *w = 0);
        pac::TIM5.ccr(1).write(|w| *w = 0);
        pac::TIM5.ccr(2).write(|w| *w = 0);
        pac::TIM5.ccr(3).write(|w| *w = 0);
        pac::TIM5.ccer().write(|w| w.0 = 0);
        pac::TIM5.cr1().modify(|w| w.0 &= !1);
        pac::TIM4.dier().write(|w| w.0 = 0);
        for i in 0..4 {
            pac::TIM4.ccr(i).write(|w| w.0 = 0);
        }
        pac::TIM4.ccer().write(|w| w.0 = 0);
        pac::TIM4.cr1().modify(|w| w.0 &= !1);
        pac::TIM1.dier().write(|w| w.0 = 0);
        for i in 0..4 {
            pac::TIM1.ccr(i).write(|w| w.0 = 0);
        }
        pac::TIM1.bdtr().modify(|w| w.0 &= !(1 << 15));
        pac::TIM1.cr1().modify(|w| w.0 &= !1);
        for (port, pin) in [
            (pac::GPIOH, 10usize),
            (pac::GPIOH, 11),
            (pac::GPIOH, 12),
            (pac::GPIOI, 0),
            (pac::GPIOD, 12),
            (pac::GPIOD, 13),
            (pac::GPIOD, 14),
            (pac::GPIOD, 15),
            (pac::GPIOE, 9),
            (pac::GPIOE, 11),
            (pac::GPIOA, 10),
            (pac::GPIOE, 14),
        ] {
            port.bsrr().write(|w| w.set_br(pin, true));
            port.otyper()
                .modify(|w| w.set_ot(pin, pac::gpio::vals::Ot::PUSH_PULL));
            port.moder()
                .modify(|w| w.set_moder(pin, pac::gpio::vals::Moder::OUTPUT));
        }
        cortex_m::asm::dsb();
    }

    /// 将微秒脉宽按四舍五入精准换算为定时器 CCR 计数值（无浮点、无溢出、保证 `<= max_duty`）
    #[inline]
    fn pulse_us_to_duty(pulse_us: u16, freq_hz: u32, max_duty: u32) -> u32 {
        let clamped_us = pulse_us.clamp(PWM_MIN_US, PWM_MAX_US) as u64;
        let numer = clamped_us
            .saturating_mul(freq_hz as u64)
            .saturating_mul(max_duty as u64)
            .saturating_add(500_000);
        let duty = (numer / 1_000_000) as u32;
        duty.min(max_duty)
    }

    /// 独立 Group 1 (`TIM4`, M5..M8 @ 50 Hz) 辅助舵机 PWM 输出（供 `TIM5` 切换为硬件 DShot DMA 时配套使用）
    #[allow(missing_debug_implementations)]
    pub struct Stm32AuxPwm<'d> {
        group1: SimplePwm<'d, TIM4>,
        freq_hz: u32,
        max_duty: u32,
        last_us: [u16; 4],
    }

    impl<'d> Stm32AuxPwm<'d> {
        pub fn new(
            tim4: Peri<'d, TIM4>,
            m5_pd12: Peri<'d, PD12>,
            m6_pd13: Peri<'d, PD13>,
            m7_pd14: Peri<'d, PD14>,
            m8_pd15: Peri<'d, PD15>,
        ) -> Self {
            let g1_ch1: PwmPin<'d, TIM4, Ch1> = PwmPin::new(m5_pd12, OutputType::PushPull);
            let g1_ch2: PwmPin<'d, TIM4, Ch2> = PwmPin::new(m6_pd13, OutputType::PushPull);
            let g1_ch3: PwmPin<'d, TIM4, Ch3> = PwmPin::new(m7_pd14, OutputType::PushPull);
            let g1_ch4: PwmPin<'d, TIM4, Ch4> = PwmPin::new(m8_pd15, OutputType::PushPull);
            let group1 = SimplePwm::new(
                tim4,
                Some(g1_ch1),
                Some(g1_ch2),
                Some(g1_ch3),
                Some(g1_ch4),
                Hertz(DEFAULT_GROUP1_FREQ_HZ),
                CountingMode::EdgeAlignedUp,
            );
            let max_duty = group1.max_duty_cycle();
            let mut this = Self {
                group1,
                freq_hz: DEFAULT_GROUP1_FREQ_HZ,
                max_duty,
                last_us: [PWM_SERVO_DISARMED_US; 4],
            };
            this.apply_us([PWM_SERVO_DISARMED_US; 4]);
            for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
                this.group1.channel(ch).enable();
            }
            this
        }

        pub fn apply_us(&mut self, us: [u16; 4]) {
            for (i, &val) in us.iter().enumerate() {
                let clamped = val.clamp(PWM_MIN_US, PWM_MAX_US);
                self.last_us[i] = clamped;
                let duty = pulse_us_to_duty(clamped, self.freq_hz, self.max_duty);
                match i {
                    0 => self.group1.ch1().set_duty_cycle(duty),
                    1 => self.group1.ch2().set_duty_cycle(duty),
                    2 => self.group1.ch3().set_duty_cycle(duty),
                    _ => self.group1.ch4().set_duty_cycle(duty),
                }
            }
        }

        pub const fn last_us(&self) -> [u16; 4] {
            self.last_us
        }
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
