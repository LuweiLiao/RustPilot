#[cfg(not(feature = "stm32h743"))]
mod host {
    pub const DSHOT_FRAME_BITS: usize = 16;
    pub const DSHOT_RESET_SLOTS: usize = 2;
    pub const DSHOT_TOTAL_SLOTS: usize = 18;
    pub const DSHOT_MOTOR_CHANNELS: usize = 4;
    pub const DSHOT_DMA_WORDS: usize = 72;
    pub const DSHOT_CMD_MOTOR_STOP: u16 = 0;
    pub const DSHOT_CMD_BEACON1: u16 = 1;
    pub const DSHOT_CMD_BEACON2: u16 = 2;
    pub const DSHOT_CMD_BEACON3: u16 = 3;
    pub const DSHOT_CMD_BEACON4: u16 = 4;
    pub const DSHOT_CMD_BEACON5: u16 = 5;
    pub const AM32_CMD_SET_NORMAL_DIRECTION: u16 = 7;
    pub const AM32_CMD_SET_REVERSED_DIRECTION: u16 = 8;
    pub const AM32_CMD_SAVE_SETTINGS: u16 = 12;
    #[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
    pub enum DShotMode {
        #[default]
        Disabled,
        DShot150,
        DShot300,
        DShot600,
    }
    pub const fn compute_bit_duties(max: u32) -> (u32, u32) {
        (max * 3 / 8, max * 3 / 4)
    }
    pub fn encode_dshot_dma_burst(frames: [u16; 4], bit0: u32, bit1: u32, out: &mut [u32; 72]) {
        for i in 0..16 {
            for c in 0..4 {
                out[i * 4 + c] = if (frames[c] >> (15 - i)) & 1 != 0 {
                    bit1
                } else {
                    bit0
                };
            }
        }
        for x in &mut out[64..] {
            *x = 0;
        }
    }
}
#[cfg(not(feature = "stm32h743"))]
pub use host::*;
#[cfg(feature = "stm32h743")]
mod hw {
    //! CUAV X7+ 4 路硬件 DMA DShot150/300/600 数字电调输出驱动（`TIM5` + `DMA1_CH0` 突发传输）。
    //!
    //! ## 硬件引脚与 DMA 映射（严格对齐 `CUAV-X7/hwdef.dat` & `board.toml`）
    //! - `TIM5`（32-bit 通用定时器，STM32H743 @ 480 MHz 下内核时钟 = `240 MHz`）：
    //!   * `CH1 = PH10` (M1 / SERVO1)
    //!   * `CH2 = PH11` (M2 / SERVO2)
    //!   * `CH3 = PH12` (M3 / SERVO3)
    //!   * `CH4 = PI0`  (M4 / SERVO4)
    //! - `DMA1_CH0`（`DMAMUX1` 请求 59 = `TIM5_UP`，实现 `UpDma<TIM5>`）：
    //!   通过 `SimplePwm::waveform_up_multi_channel` 利用 `TIM5->DCR` (`DBA=CCR1, DBL=3`) + `TIM5->DMAR`
    //!   在每次定时器更新事件（UEV）同时刷新 4 路 `CCR1..CCR4`。
    //! - **中断绑定提示**：需在 `main.rs` 的 `bind_interrupts!` 中加入：
    //!   ```ignore
    //!   DMA1_STREAM0 => embassy_stm32::dma::InterruptHandler<peripherals::DMA1_CH0>;
    //!   ```
    //!
    //! ## 精确 DShot 时序与缓冲区布局（240 MHz TIM5 零误差整除）
    //! - `DShot150` (`150 kHz`): `max = 1600`, `T0H = 600` (37.5%), `T1H = 1200` (75.0%)
    //! - `DShot300` (`300 kHz`): `max = 800`,  `T0H = 300` (37.5%), `T1H = 600`  (75.0%)
    //! - `DShot600` (`600 kHz`): `max = 400`,  `T0H = 150` (37.5%), `T1H = 300`  (75.0%)
    //! - 突发缓冲共 `18 × 4 = 72` 个 `u32` 字（288 字节，位于 AXI SRAM，满足 `DMA1` `Incr4` 突发要求）：
    //!   * 槽位 `0..16`：按 MSB-first（bit 15 → bit 0）交错写入 `[M1, M2, M3, M4]` 的 `bit0_duty` / `bit1_duty`
    //!   * 槽位 `16..18`：全零复位帧（`0u32`），保证 16-bit 帧末尾立即拉低全部 4 路信号线至空闲低电平
    //!
    //! ## 硬安全红线
    //! - [`Stm32DShotTim5::send_motors`] 在 `armed == false` 时**无条件忽略** norm`，
    //!   强制对全部 4 路编码 DShot 命令 `0`（`DSHOT_CMD_MOTOR_STOP`），杜绝未解锁误转。

    #![allow(dead_code)]

    use embassy_stm32::dma::{self, ChannelInstance};
    use embassy_stm32::gpio::OutputType;
    use embassy_stm32::interrupt::typelevel::Binding;
    use embassy_stm32::peripherals::{DMA1_CH0, PH10, PH11, PH12, PI0, TIM5};
    use embassy_stm32::time::Hertz;
    use embassy_stm32::timer::low_level::CountingMode;
    use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
    use embassy_stm32::timer::{Ch1, Ch2, Ch3, Ch4, Channel};
    use embassy_stm32::Peri;

    use rp_drivers::ext_sensors::dshot::{encode_frame, throttle_from_normalized, DShotRate};

    /// 每帧 DShot 有效位宽（11-bit 油门 + 1-bit 遥测 + 4-bit CRC）
    pub const DSHOT_FRAME_BITS: usize = 16;

    /// 帧尾强制拉低复位槽位数（2 个比特周期全 0 占空比，确保空闲态电平可靠为低）
    pub const DSHOT_RESET_SLOTS: usize = 2;

    /// 单次 DMA 突发总比特周期数（`16 + 2 = 18`）
    pub const DSHOT_TOTAL_SLOTS: usize = DSHOT_FRAME_BITS + DSHOT_RESET_SLOTS;

    /// `TIM5` 并行驱动的旋翼电机路数（M1..M4）
    pub const DSHOT_MOTOR_CHANNELS: usize = 4;

    /// `TIM5` DMAR 交错突发缓冲总字数（`18 × 4 = 72` 个 `u32`）
    pub const DSHOT_DMA_WORDS: usize = DSHOT_TOTAL_SLOTS * DSHOT_MOTOR_CHANNELS;

    /// DShot 特殊命令常量（`0` = 停转，`1..=5` = 电调蜂鸣器信标）
    pub const DSHOT_CMD_MOTOR_STOP: u16 = 0;
    pub const DSHOT_CMD_BEACON1: u16 = 1;
    pub const DSHOT_CMD_BEACON2: u16 = 2;
    pub const DSHOT_CMD_BEACON3: u16 = 3;
    pub const DSHOT_CMD_BEACON4: u16 = 4;
    pub const DSHOT_CMD_BEACON5: u16 = 5;
    pub const AM32_CMD_SET_NORMAL_DIRECTION: u16 = 7;
    pub const AM32_CMD_SET_REVERSED_DIRECTION: u16 = 8;
    pub const AM32_CMD_SAVE_SETTINGS: u16 = 12;

    /// DShot 输出模式（与 ArduPilot `MOT_PWM_TYPE` 参数编号严格对齐）
    #[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
    pub enum DShotMode {
        /// 非 DShot（普通 PWM / OneShot 等），使用 `pwm::X7PwmOutputs`
        #[default]
        Disabled,
        /// `MOT_PWM_TYPE = 4` -> DShot150 (150 kbit/s)
        DShot150,
        /// `MOT_PWM_TYPE = 5` -> DShot300 (300 kbit/s)
        DShot300,
        /// `MOT_PWM_TYPE = 6` -> DShot600 (600 kbit/s)
        DShot600,
    }

    impl DShotMode {
        /// 按 ArduPilot 标准 `MOT_PWM_TYPE` 参数值解析 DShot 速率档位
        /// - `4` => `DShot150`
        /// - `5` => `DShot300`
        /// - `6` => `DShot600`
        /// - 其它值（`0`=Normal PWM 等）=> `Disabled`
        #[inline(always)]
        pub const fn from_mot_pwm_type(mot_pwm_type: u8) -> Self {
            match mot_pwm_type {
                4 => Self::DShot150,
                5 => Self::DShot300,
                6 => Self::DShot600,
                _ => Self::Disabled,
            }
        }

        /// 转换为 `rp_drivers::ext_sensors::dshot::DShotRate`（禁用态返回 `None`）
        #[inline(always)]
        pub const fn to_rate(self) -> Option<DShotRate> {
            match self {
                Self::Disabled => None,
                Self::DShot150 => Some(DShotRate::DShot150),
                Self::DShot300 => Some(DShotRate::DShot300),
                Self::DShot600 => Some(DShotRate::DShot600),
            }
        }

        /// 判断当前是否启用硬件 DShot 输出
        #[inline(always)]
        pub const fn is_enabled(self) -> bool {
            !matches!(self, Self::Disabled)
        }
    }

    /// 将 4 路 16-bit DShot 帧编码为 `TIM5` `18 × 4 = 72` 字交错 DMAR 突发缓冲
    /// 布局严格匹配 `SimplePwm::waveform_up_multi_channel(Ch1, Ch4)` 行主序要求：
    /// - `bit_idx = 0..16`（MSB-first，先发 bit 15 后发 bit 0）：
    ///   `out[bit_idx * 4 + ch] = bit1_duty`（位=1）或 `bit0_duty`（位=0）
    /// - `slot = 16..18`（2 个复位周期）：全部填 `0u32`，保证帧末信号线可靠保持低电平
    #[inline]
    pub fn encode_dshot_dma_burst(
        frames_16bit: [u16; DSHOT_MOTOR_CHANNELS],
        bit0_duty: u32,
        bit1_duty: u32,
        out: &mut [u32; DSHOT_DMA_WORDS],
    ) {
        for bit_idx in 0..DSHOT_FRAME_BITS {
            let shift = (DSHOT_FRAME_BITS - 1) - bit_idx;
            let row = bit_idx * DSHOT_MOTOR_CHANNELS;
            for ch in 0..DSHOT_MOTOR_CHANNELS {
                let bit_high = ((frames_16bit[ch] >> shift) & 1) != 0;
                out[row + ch] = if bit_high { bit1_duty } else { bit0_duty };
            }
        }

        // 末尾 2 个复位槽位全零：确保最后一个 bit 完成后全部 4 路 CCR 置 0（空闲低电平）
        let reset_start = DSHOT_FRAME_BITS * DSHOT_MOTOR_CHANNELS;
        for word in &mut out[reset_start..DSHOT_DMA_WORDS] {
            *word = 0;
        }
    }

    /// CUAV X7+ `TIM5` + `DMA1_CH0` 4 路硬件 DShot 输出驱动（M1..M4 = `PH10/PH11/PH12/PI0`）
    #[allow(missing_debug_implementations)]
    pub struct Stm32DShotTim5<'d> {
        pwm: SimplePwm<'d, TIM5>,
        dma: Peri<'d, DMA1_CH0>,
        rate: DShotRate,
        bit0_duty: u32,
        bit1_duty: u32,
        dma_buf: [u32; DSHOT_DMA_WORDS],
        last_frames: [u16; DSHOT_MOTOR_CHANNELS],
    }

    impl<'d> Stm32DShotTim5<'d> {
        /// 初始化 `TIM5` 四通道（`PH10/PH11/PH12/PI0`）与 `DMA1_CH0`，上电空闲保持 0% 低电平
        #[allow(clippy::too_many_arguments)]
        pub fn new(
            tim5: Peri<'d, TIM5>,
            m1_ph10: Peri<'d, PH10>,
            m2_ph11: Peri<'d, PH11>,
            m3_ph12: Peri<'d, PH12>,
            m4_pi0: Peri<'d, PI0>,
            dma: Peri<'d, DMA1_CH0>,
            rate: DShotRate,
        ) -> Self {
            let ch1: PwmPin<'d, TIM5, Ch1> = PwmPin::new(m1_ph10, OutputType::PushPull);
            let ch2: PwmPin<'d, TIM5, Ch2> = PwmPin::new(m2_ph11, OutputType::PushPull);
            let ch3: PwmPin<'d, TIM5, Ch3> = PwmPin::new(m3_ph12, OutputType::PushPull);
            let ch4: PwmPin<'d, TIM5, Ch4> = PwmPin::new(m4_pi0, OutputType::PushPull);

            let mut pwm = SimplePwm::new(
                tim5,
                Some(ch1),
                Some(ch2),
                Some(ch3),
                Some(ch4),
                Hertz(rate.bit_rate_hz()),
                CountingMode::EdgeAlignedUp,
            );

            let (bit0_duty, bit1_duty) = compute_bit_duties(pwm.max_duty_cycle());

            // 安全预装载：先清零全部 4 路 CCR 再使能输出，保证初始化瞬间无杂波脉冲
            pwm.ch1().set_duty_cycle(0);
            pwm.ch2().set_duty_cycle(0);
            pwm.ch3().set_duty_cycle(0);
            pwm.ch4().set_duty_cycle(0);
            for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
                pwm.channel(ch).enable();
            }

            let disarmed_frame = encode_frame(DSHOT_CMD_MOTOR_STOP, false, false);
            Self {
                pwm,
                dma,
                rate,
                bit0_duty,
                bit1_duty,
                dma_buf: [0u32; DSHOT_DMA_WORDS],
                last_frames: [disarmed_frame; DSHOT_MOTOR_CHANNELS],
            }
        }

        /// 返回当前配置的 DShot 速率档位
        #[inline(always)]
        pub const fn rate(&self) -> DShotRate {
            self.rate
        }

        /// 返回当前计算得到的 `(bit0_duty, bit1_duty)`（37.5% T0H 与 75.0% T1H 定时器计数值）
        #[inline(always)]
        pub const fn bit_duties(&self) -> (u32, u32) {
            (self.bit0_duty, self.bit1_duty)
        }

        /// 返回最近一次通过 DMA 发出的 4 路 16-bit DShot 原始帧（供遥测/诊断检查）
        #[inline(always)]
        pub const fn last_frames(&self) -> [u16; DSHOT_MOTOR_CHANNELS] {
            self.last_frames
        }

        /// 动态切换 DShot 速率档位并重新计算 T0H/T1H 占空比计数值
        pub fn set_rate(&mut self, rate: DShotRate) {
            self.pwm.ch1().set_duty_cycle(0);
            self.pwm.ch2().set_duty_cycle(0);
            self.pwm.ch3().set_duty_cycle(0);
            self.pwm.ch4().set_duty_cycle(0);
            self.pwm.set_frequency(Hertz(rate.bit_rate_hz()));
            self.rate = rate;
            let (bit0, bit1) = compute_bit_duties(self.pwm.max_duty_cycle());
            self.bit0_duty = bit0;
            self.bit1_duty = bit1;
        }

        /// 按归一化油门 `[0.0, 1.0]` 编码并通过 `TIM5` + `DMA1_CH0` 突发发送 4 路 DShot 帧
        /// **硬安全保护**：当 `armed == false` 时无条件忽略 norm`，强制发送 DShot 命令 `0`（停转）。
        pub async fn send_motors<'a>(
            &'a mut self,
            irq: impl Binding<<DMA1_CH0 as ChannelInstance>::Interrupt, dma::InterruptHandler<DMA1_CH0>>
                + 'a,
            norm: [f32; DSHOT_MOTOR_CHANNELS],
            armed: bool,
            request_telemetry: bool,
        ) {
            let mut frames = [0u16; DSHOT_MOTOR_CHANNELS];
            for i in 0..DSHOT_MOTOR_CHANNELS {
                let cmd = if armed {
                    throttle_from_normalized(norm[i], true)
                } else {
                    DSHOT_CMD_MOTOR_STOP
                };
                frames[i] = encode_frame(cmd, request_telemetry, false);
            }
            self.send_raw_frames(irq, frames).await;
        }

        /// 直接通过 `TIM5` + `DMA1_CH0` 突发发送 4 路已编码 16-bit DShot 帧
        /// 供电机测试（`MAV_CMD_DO_MOTOR_TEST`）与 DShot 特殊命令（如电调蜂鸣器信标 `BEACON1..5`）使用。
        pub async fn send_raw_frames<'a>(
            &'a mut self,
            irq: impl Binding<<DMA1_CH0 as ChannelInstance>::Interrupt, dma::InterruptHandler<DMA1_CH0>>
                + 'a,
            frames: [u16; DSHOT_MOTOR_CHANNELS],
        ) {
            self.last_frames = frames;
            encode_dshot_dma_burst(frames, self.bit0_duty, self.bit1_duty, &mut self.dma_buf);
            self.pwm
                .waveform_up_multi_channel(
                    self.dma.reborrow(),
                    irq,
                    Channel::Ch1,
                    Channel::Ch4,
                    &self.dma_buf,
                )
                .await;
        }

        /// 向选定电调发送 AM32 DShot 配置命令。命令由上层按多个 P1 周期重复发送，
        /// 这里保持其它电机为停止帧，避免配置过程中出现推进力。
        pub async fn send_am32_command<'a>(
            &'a mut self,
            irq: impl Binding<<DMA1_CH0 as ChannelInstance>::Interrupt, dma::InterruptHandler<DMA1_CH0>>
                + 'a,
            motor_mask: u8,
            command: u16,
        ) {
            let stop = encode_frame(DSHOT_CMD_MOTOR_STOP, false, false);
            // DShot 特殊命令 1..=47 按规范必须置 telemetry = true
            let cmd = encode_frame(command, command > 0, false);
            let mut frames = [stop; DSHOT_MOTOR_CHANNELS];
            for (idx, frame) in frames.iter_mut().enumerate() {
                if (motor_mask & (1u8 << idx)) != 0 {
                    *frame = cmd;
                }
            }
            self.send_raw_frames(irq, frames).await;
        }

        /// 便捷安全接口：向全部 4 路发送未解锁停转命令（DShot cmd `0`）
        pub async fn send_disarmed_stop<'a>(
            &'a mut self,
            irq: impl Binding<<DMA1_CH0 as ChannelInstance>::Interrupt, dma::InterruptHandler<DMA1_CH0>>
                + 'a,
        ) {
            let stop = encode_frame(DSHOT_CMD_MOTOR_STOP, false, false);
            self.send_raw_frames(irq, [stop; DSHOT_MOTOR_CHANNELS])
                .await;
        }

        /// 紧急硬关断：清零并禁用全部 4 路 `TIM5` 比较输出通道
        pub fn disable_outputs(&mut self) {
            self.pwm.ch1().set_duty_cycle(0);
            self.pwm.ch2().set_duty_cycle(0);
            self.pwm.ch3().set_duty_cycle(0);
            self.pwm.ch4().set_duty_cycle(0);
            for ch in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4] {
                self.pwm.channel(ch).disable();
            }
        }
    }

    /// 按官方 DShot 规范由定时器周期计数值计算 `(T0H = 37.5%, T1H = 75.0%)`
    #[inline(always)]
    const fn compute_bit_duties(max_duty: u32) -> (u32, u32) {
        let bit0 = (max_duty * 3) / 8;
        let bit1 = (max_duty * 3) / 4;
        (bit0, bit1)
    }

    /// PAC 级紧急停机入口，与 PWM 输出共享全部电机引脚。
    #[allow(clippy::missing_safety_doc)]
    pub unsafe fn emergency_kill_all_outputs() {
        crate::pwm::emergency_kill_all_outputs();
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
