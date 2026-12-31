//! 电机测试安全状态机：启动门禁、步进与安全输出。

use super::throttle::resolve_throttle_pwm;
use super::types::{
    MotorTestRejectReason, MotorTestRequest, MotorTestThrottleType, MAX_MOTOR_CHANNELS,
    MOTOR_TEST_MAX_PWM_US, MOTOR_TEST_MAX_TIMEOUT_S, MOTOR_TEST_MIN_PWM_US, MOTOR_TEST_ORDER_ALL,
    MOTOR_TEST_ORDER_BOARD, MOTOR_TEST_ORDER_DEFAULT, MOTOR_TEST_SERVO_NEUTRAL_US,
};

/// 安全电机测试状态机控制器（零堆分配）
#[derive(Copy, Clone, Debug)]
pub struct MotorTestController {
    active: bool,
    start_us: u64,
    per_motor_duration_us: u64,
    start_seq_1based: u8,
    total_steps: u8,
    current_step: u8,
    throttle_type: MotorTestThrottleType,
    target_pwm_us: u16,
    test_order: u8,
    all_motors: bool,
    is_servo: [bool; 16],
    servo_neutral_us: u16,
    /// 序列测试映射表：1-based 逻辑电机序号 -> 1-based 输出通道（默认恒等映射 1..=16）
    motor_order_map: [u8; 16],
}

impl MotorTestController {
    pub const fn new() -> Self {
        Self {
            active: false,
            start_us: 0,
            per_motor_duration_us: 0,
            start_seq_1based: 0,
            total_steps: 0,
            current_step: 0,
            throttle_type: MotorTestThrottleType::Percent,
            target_pwm_us: MOTOR_TEST_MIN_PWM_US,
            test_order: MOTOR_TEST_ORDER_DEFAULT,
            all_motors: false,
            is_servo: [false; 16],
            servo_neutral_us: MOTOR_TEST_SERVO_NEUTRAL_US,
            motor_order_map: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16],
        }
    }

    /// 配置各通道是否为双向舵机（测试期间未受测舵机保持 `1500 us` 中立，未受测电机保持 `1000 us` 关断）。
    pub const fn with_servo_channels(mut self, is_servo: [bool; 16]) -> Self {
        self.is_servo = is_servo;
        self
    }

    /// 运行时更新舵机通道掩码。
    pub fn set_servo_channels(&mut self, is_servo: [bool; 16]) {
        self.is_servo = is_servo;
    }

    /// 配置自定义电机测试顺序映射表（1-based 通道号 `1..=16`，用于 `MOTOR_TEST_ORDER_SEQUENCE`）。
    pub fn set_motor_order_map(&mut self, map: [u8; 16]) {
        for (dst, &ch) in self.motor_order_map.iter_mut().zip(map.iter()) {
            if (1..=MAX_MOTOR_CHANNELS).contains(&ch) {
                *dst = ch;
            }
        }
    }

    /// 若当前处于 `Pilot` 油门测试模式，实时更新飞行员归一化油门（钳位至 `0.0..=1.0`）。
    pub fn set_pilot_throttle(&mut self, throttle_01: f32) {
        if self.active
            && self.throttle_type == MotorTestThrottleType::Pilot
            && throttle_01.is_finite()
        {
            let clamped = throttle_01.clamp(0.0, 1.0);
            self.target_pwm_us =
                (MOTOR_TEST_MIN_PWM_US as f32 + libm::roundf(clamped * 1000.0)) as u16;
        }
    }

    /// 校验并启动电机测试序列。
    ///
    /// 任一安全条件不满足时严格拒绝（并在 `armed || safety_engaged` 时立即中止任何既有测试）。
    pub fn start(
        &mut self,
        req: MotorTestRequest,
        armed: bool,
        safety_engaged: bool,
        now_us: u64,
    ) -> Result<(), MotorTestRejectReason> {
        if armed {
            self.stop();
            return Err(MotorTestRejectReason::VehicleArmed);
        }
        if safety_engaged {
            self.stop();
            return Err(MotorTestRejectReason::SafetySwitchEngaged);
        }

        if req.motor_seq_1based == 0 || req.motor_seq_1based > MAX_MOTOR_CHANNELS {
            return Err(MotorTestRejectReason::InvalidMotorIndex);
        }

        let total_steps = if req.motor_count == 0 {
            1
        } else {
            req.motor_count
        };
        let all_motors = req.test_order == MOTOR_TEST_ORDER_ALL;
        if all_motors {
            if req.motor_seq_1based != 1 || total_steps != 4 {
                return Err(MotorTestRejectReason::InvalidMotorCount);
            }
            let safe = match req.throttle_type {
                MotorTestThrottleType::Percent => req.throttle_val <= 5.0,
                MotorTestThrottleType::PwmUs => req.throttle_val <= 1050.0,
                MotorTestThrottleType::Pilot => req.throttle_val <= 0.05,
            };
            if !safe {
                return Err(MotorTestRejectReason::UnsafeThrottle);
            }
        }
        let end_seq = (req.motor_seq_1based as u16) - 1 + (total_steps as u16);
        if total_steps > MAX_MOTOR_CHANNELS || end_seq > (MAX_MOTOR_CHANNELS as u16) {
            return Err(MotorTestRejectReason::InvalidMotorCount);
        }

        if !req.timeout_s.is_finite()
            || req.timeout_s <= 0.0
            || req.timeout_s > MOTOR_TEST_MAX_TIMEOUT_S
        {
            return Err(MotorTestRejectReason::InvalidTimeout);
        }

        let target_pwm_us = resolve_throttle_pwm(req.throttle_type, req.throttle_val)?;
        let duration_us = (libm::round((req.timeout_s as f64) * 1_000_000.0) as u64).max(1);

        self.active = true;
        self.start_us = now_us;
        self.per_motor_duration_us = duration_us;
        self.start_seq_1based = req.motor_seq_1based;
        self.total_steps = if all_motors { 1 } else { total_steps };
        self.current_step = 0;
        self.throttle_type = req.throttle_type;
        self.target_pwm_us = target_pwm_us;
        self.test_order = req.test_order;
        self.all_motors = all_motors;

        Ok(())
    }

    /// 立即中止当前电机测试（用于急停、解锁尝试或安全开关接通）。
    pub fn stop(&mut self) {
        self.active = false;
        self.current_step = 0;
        self.total_steps = 0;
        self.target_pwm_us = MOTOR_TEST_MIN_PWM_US;
        self.all_motors = false;
    }

    /// 当前是否处于电机测试激活状态。
    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    /// 返回当前正在测试的电机 1-based 输出通道号（未激活时返回 `None`）。
    #[inline]
    pub fn active_motor_1based(&self) -> Option<u8> {
        if !self.active || self.current_step >= self.total_steps {
            return None;
        }
        let seq_1based = self.start_seq_1based.saturating_add(self.current_step);
        self.resolve_channel_1based(seq_1based)
    }

    /// 周期性推进电机测试状态机并填充 16 路执行器 PWM 输出（微秒）。
    ///
    /// - 返回 `true`：测试激活且已安全写入 `out_pwm_us`（仅被测电机为目标 PWM，其余电机 `1000 us`、舵机 `1500 us`）；
    /// - 返回 `false`：当前未激活、已到期自动结束或因 `armed || safety_engaged` 立即中止（中止/到期当拍将输出归零至安全值）。
    pub fn update(
        &mut self,
        now_us: u64,
        armed: bool,
        safety_engaged: bool,
        out_pwm_us: &mut [u16; 16],
    ) -> bool {
        if !self.active {
            return false;
        }

        if armed || safety_engaged {
            self.stop();
            self.write_safe_idle(out_pwm_us);
            return false;
        }

        let elapsed_us = now_us.saturating_sub(self.start_us);
        let step = elapsed_us / self.per_motor_duration_us.max(1);
        if step >= (self.total_steps as u64) {
            self.stop();
            self.write_safe_idle(out_pwm_us);
            return false;
        }

        self.current_step = step as u8;
        self.write_safe_idle(out_pwm_us);
        let target = self
            .target_pwm_us
            .clamp(MOTOR_TEST_MIN_PWM_US, MOTOR_TEST_MAX_PWM_US);
        if self.all_motors {
            out_pwm_us[..4].fill(target);
        } else {
            let Some(active_ch_1based) = self.active_motor_1based() else {
                self.stop();
                self.write_safe_idle(out_pwm_us);
                return false;
            };
            let active_idx = (active_ch_1based - 1) as usize;
            out_pwm_us[active_idx] = target;
        }
        true
    }

    fn resolve_channel_1based(&self, seq_1based: u8) -> Option<u8> {
        if seq_1based == 0 || seq_1based > MAX_MOTOR_CHANNELS {
            return None;
        }
        let ch = if self.test_order == MOTOR_TEST_ORDER_BOARD {
            seq_1based
        } else {
            self.motor_order_map[(seq_1based - 1) as usize]
        };
        if (1..=MAX_MOTOR_CHANNELS).contains(&ch) {
            Some(ch)
        } else {
            None
        }
    }

    fn write_safe_idle(&self, out_pwm_us: &mut [u16; 16]) {
        for (dst, &is_servo) in out_pwm_us.iter_mut().zip(self.is_servo.iter()) {
            *dst = if is_servo {
                self.servo_neutral_us
            } else {
                MOTOR_TEST_MIN_PWM_US
            };
        }
    }
}

impl Default for MotorTestController {
    fn default() -> Self {
        Self::new()
    }
}
