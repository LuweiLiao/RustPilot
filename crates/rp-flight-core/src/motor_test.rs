//! ArduPilot `MAV_CMD_DO_MOTOR_TEST`（209）安全电机测试控制器（100% `#![no_std]`、`#![forbid(unsafe_code)]`、零堆分配）。
//!
//! 严格安全门禁：
//! - 仅允许在**未解锁（`!armed`）且安全开关已解除（`!safety_engaged`）**状态下启动与运行；
//! - 任意时刻检测到紧急停机、解锁尝试或安全开关重新接通，立即中止并归零至安全怠速/中立脉宽；
//! - 逐台顺序步进测试时，仅当前被测电机输出目标 PWM，其余所有电机强制锁定 `1000 us`、舵机保持中立 `1500 us`；
//! - 扩展的 `MOTOR_TEST_ORDER_ALL = 3` 只允许同时测试 M1..M4，且油门最高 5%，用于装桨前后的低速方向确认；
//! - 单台超时范围严格限定 `(0.0, 30.0]` 秒，全部序列结束后自动退出。

/// MAVLink `MAV_CMD_DO_MOTOR_TEST` 指令编号
pub const MAV_CMD_DO_MOTOR_TEST: u16 = 209;
/// 支持的最大执行器/电机通道数
pub const MAX_MOTOR_CHANNELS: u8 = 16;
/// 电机安全关断/最低 PWM 脉宽（微秒）
pub const MOTOR_TEST_MIN_PWM_US: u16 = 1000;
/// 电机最高允许 PWM 脉宽（微秒）
pub const MOTOR_TEST_MAX_PWM_US: u16 = 2000;
/// 舵机安全中立 PWM 脉宽（微秒）
pub const MOTOR_TEST_SERVO_NEUTRAL_US: u16 = 1500;
/// 单台电机最大允许测试时长（秒）
pub const MOTOR_TEST_MAX_TIMEOUT_S: f32 = 30.0;

/// ArduPilot `MOTOR_TEST_ORDER` 常量
pub const MOTOR_TEST_ORDER_DEFAULT: u8 = 0;
pub const MOTOR_TEST_ORDER_SEQUENCE: u8 = 1;
pub const MOTOR_TEST_ORDER_BOARD: u8 = 2;
/// RustPilot 安全扩展，四路主电机同时低速测试。
pub const MOTOR_TEST_ORDER_ALL: u8 = 3;

/// `DO_MOTOR_TEST` 油门输入类型（对应 MAVLink `MOTOR_TEST_THROTTLE_TYPE`）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum MotorTestThrottleType {
    /// 百分比油门：`0.0..=100.0`（线性映射至 `1000..=2000 us`）
    Percent = 0,
    /// 原始 PWM 脉宽：`1000.0..=2000.0 us`
    PwmUs = 1,
    /// 飞行员归一化油门：`0.0..=1.0`（映射至 `1000..=2000 us`）
    Pilot = 2,
}

impl MotorTestThrottleType {
    /// 从 MAVLink 枚举整数值解析
    pub const fn from_u8(val: u8) -> Option<Self> {
        match val {
            0 => Some(Self::Percent),
            1 => Some(Self::PwmUs),
            2 => Some(Self::Pilot),
            _ => None,
        }
    }
}

/// ArduPilot `DO_MOTOR_TEST`（MAV_CMD 209）请求参数
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MotorTestRequest {
    /// 起始电机序号（1-based，`1..=16`）
    pub motor_seq_1based: u8,
    /// 油门表示类型
    pub throttle_type: MotorTestThrottleType,
    /// 油门值（`Percent`: `0..=100`；`PwmUs`: `1000..=2000`；`Pilot`: `0..=1`）
    pub throttle_val: f32,
    /// 每台电机的持续测试时间（秒，须满足 `0.0 < timeout_s <= 30.0`）
    pub timeout_s: f32,
    /// 连续顺序测试的电机数量（`0` 或 `1` 表示仅测单台，`N > 1` 表示顺序测试 `N` 台）
    pub motor_count: u8,
    /// 测试顺序模式（`0 = DEFAULT`, `1 = SEQUENCE`, `2 = BOARD`）
    pub test_order: u8,
}

/// 拒绝启动电机测试的安全原因
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MotorTestRejectReason {
    /// 飞行器处于已解锁状态，严禁执行地面电机测试
    VehicleArmed,
    /// 硬件安全开关处于接通（锁定输出）状态，拒绝启动
    SafetySwitchEngaged,
    /// 起始电机序号不在 `1..=16` 合法范围内
    InvalidMotorIndex,
    /// 顺序测试电机数量越界（超出 16 通道上限）
    InvalidMotorCount,
    /// 测试超时不在 `(0.0, 30.0]` 秒安全范围内
    InvalidTimeout,
    /// 油门值越界或非有限值（如 `> 100%`、PWM 不在 `1000..=2000` 等）
    UnsafeThrottle,
}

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
        if self.active && self.throttle_type == MotorTestThrottleType::Pilot && throttle_01.is_finite() {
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

fn resolve_throttle_pwm(
    throttle_type: MotorTestThrottleType,
    val: f32,
) -> Result<u16, MotorTestRejectReason> {
    if !val.is_finite() {
        return Err(MotorTestRejectReason::UnsafeThrottle);
    }
    match throttle_type {
        MotorTestThrottleType::Percent => {
            if !(0.0..=100.0).contains(&val) {
                return Err(MotorTestRejectReason::UnsafeThrottle);
            }
            let pwm = (MOTOR_TEST_MIN_PWM_US as f32 + libm::roundf(val * 10.0)) as u16;
            Ok(pwm.clamp(MOTOR_TEST_MIN_PWM_US, MOTOR_TEST_MAX_PWM_US))
        }
        MotorTestThrottleType::PwmUs => {
            if !(MOTOR_TEST_MIN_PWM_US as f32..=MOTOR_TEST_MAX_PWM_US as f32).contains(&val) {
                return Err(MotorTestRejectReason::UnsafeThrottle);
            }
            let pwm = libm::roundf(val) as u16;
            Ok(pwm.clamp(MOTOR_TEST_MIN_PWM_US, MOTOR_TEST_MAX_PWM_US))
        }
        MotorTestThrottleType::Pilot => {
            if !(0.0..=1.0).contains(&val) {
                return Err(MotorTestRejectReason::UnsafeThrottle);
            }
            let pwm = (MOTOR_TEST_MIN_PWM_US as f32 + libm::roundf(val * 1000.0)) as u16;
            Ok(pwm.clamp(MOTOR_TEST_MIN_PWM_US, MOTOR_TEST_MAX_PWM_US))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_req() -> MotorTestRequest {
        MotorTestRequest {
            motor_seq_1based: 1,
            throttle_type: MotorTestThrottleType::Percent,
            throttle_val: 20.0,
            timeout_s: 2.0,
            motor_count: 1,
            test_order: MOTOR_TEST_ORDER_DEFAULT,
        }
    }

    #[test]
    fn safety_gate_rejects_armed_safety_switch_and_invalid_inputs() {
        let mut ctrl = MotorTestController::new();
        let req = valid_req();

        // 已解锁必须拒绝
        assert_eq!(
            ctrl.start(req, true, false, 1_000_000),
            Err(MotorTestRejectReason::VehicleArmed)
        );
        assert!(!ctrl.is_active());

        // 安全开关接通必须拒绝
        assert_eq!(
            ctrl.start(req, false, true, 1_000_000),
            Err(MotorTestRejectReason::SafetySwitchEngaged)
        );
        assert!(!ctrl.is_active());

        // 非法电机序号 0 或 17
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    motor_seq_1based: 0,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::InvalidMotorIndex)
        );
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    motor_seq_1based: 17,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::InvalidMotorIndex)
        );

        // 非法超时（<=0、>30、NaN）
        for bad_timeout in [0.0f32, -1.0, 30.1, f32::NAN, f32::INFINITY] {
            assert_eq!(
                ctrl.start(
                    MotorTestRequest {
                        timeout_s: bad_timeout,
                        ..req
                    },
                    false,
                    false,
                    1_000_000
                ),
                Err(MotorTestRejectReason::InvalidTimeout)
            );
        }

        // 非法油门（百分比 >100 / <0、PWM 越界、Pilot >1.0）
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    throttle_type: MotorTestThrottleType::Percent,
                    throttle_val: 100.1,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::UnsafeThrottle)
        );
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    throttle_type: MotorTestThrottleType::PwmUs,
                    throttle_val: 999.0,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::UnsafeThrottle)
        );
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    throttle_type: MotorTestThrottleType::PwmUs,
                    throttle_val: 2001.0,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::UnsafeThrottle)
        );
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    throttle_type: MotorTestThrottleType::Pilot,
                    throttle_val: 1.5,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::UnsafeThrottle)
        );

        // 连续计数越界（从 14 号起始测 4 台会超 16）
        assert_eq!(
            ctrl.start(
                MotorTestRequest {
                    motor_seq_1based: 14,
                    motor_count: 4,
                    ..req
                },
                false,
                false,
                1_000_000
            ),
            Err(MotorTestRejectReason::InvalidMotorCount)
        );
    }

    #[test]
    fn sequential_multi_motor_stepping_and_timeout_auto_stop() {
        // 假设 CH5、CH6 为三旋翼/VTOL 舵机，测试期间应保持中立 1500 us
        let mut is_servo = [false; 16];
        is_servo[4] = true;
        is_servo[5] = true;
        let mut ctrl = MotorTestController::new().with_servo_channels(is_servo);

        let req = MotorTestRequest {
            motor_seq_1based: 1,
            throttle_type: MotorTestThrottleType::Percent,
            throttle_val: 25.0, // -> 1250 us
            timeout_s: 2.0,
            motor_count: 4,
            test_order: MOTOR_TEST_ORDER_DEFAULT,
        };

        let t0 = 10_000_000u64;
        ctrl.start(req, false, false, t0).expect("should start");
        assert!(ctrl.is_active());
        assert_eq!(ctrl.active_motor_1based(), Some(1));

        let mut pwm = [0u16; 16];

        // 依次验证 4 台电机在 [0..2s), [2..4s), [4..6s), [6..8s) 的独立激励与安全隔离
        for expected_motor in 1u8..=4 {
            let t = t0 + ((expected_motor as u64) - 1) * 2_000_000 + 500_000;
            assert!(ctrl.update(t, false, false, &mut pwm));
            assert_eq!(ctrl.active_motor_1based(), Some(expected_motor));

            for (ch, &val) in pwm.iter().enumerate() {
                if ch == (expected_motor - 1) as usize {
                    assert_eq!(val, 1250, "active motor {} pwm mismatch", expected_motor);
                } else if is_servo[ch] {
                    assert_eq!(val, 1500, "servo channel {} must stay neutral", ch + 1);
                } else {
                    assert_eq!(val, 1000, "inactive motor channel {} must stay 1000", ch + 1);
                }
            }
        }

        // t0 + 8.0s：全部 4 台测试结束，必须自动停止并回落至安全空闲脉宽
        assert!(!ctrl.update(t0 + 8_000_000, false, false, &mut pwm));
        assert!(!ctrl.is_active());
        assert_eq!(ctrl.active_motor_1based(), None);
        for (ch, &val) in pwm.iter().enumerate() {
            let expected = if is_servo[ch] { 1500 } else { 1000 };
            assert_eq!(val, expected);
        }
    }

    #[test]
    fn all_motor_mode_drives_only_m1_to_m4_at_low_throttle() {
        let mut ctrl = MotorTestController::new();
        let req = MotorTestRequest {
            motor_seq_1based: 1,
            throttle_type: MotorTestThrottleType::Percent,
            throttle_val: 5.0,
            timeout_s: 2.0,
            motor_count: 4,
            test_order: MOTOR_TEST_ORDER_ALL,
        };
        ctrl.start(req, false, false, 0).unwrap();
        let mut pwm = [0u16; 16];
        assert!(ctrl.update(10, false, false, &mut pwm));
        assert_eq!(&pwm[..4], &[1050; 4]);
        assert!(pwm[4..].iter().all(|&v| v == MOTOR_TEST_MIN_PWM_US));
    }

    #[test]
    fn all_motor_mode_rejects_more_than_five_percent() {
        let mut ctrl = MotorTestController::new();
        let req = MotorTestRequest {
            motor_seq_1based: 1,
            throttle_type: MotorTestThrottleType::Percent,
            throttle_val: 5.1,
            timeout_s: 2.0,
            motor_count: 4,
            test_order: MOTOR_TEST_ORDER_ALL,
        };
        assert_eq!(
            ctrl.start(req, false, false, 0),
            Err(MotorTestRejectReason::UnsafeThrottle)
        );
    }

    #[test]
    fn mid_test_abort_on_arm_safety_or_stop() {
        let mut ctrl = MotorTestController::new();
        let req = MotorTestRequest {
            motor_seq_1based: 2,
            throttle_type: MotorTestThrottleType::PwmUs,
            throttle_val: 1350.0,
            timeout_s: 5.0,
            motor_count: 2,
            test_order: MOTOR_TEST_ORDER_BOARD,
        };

        let mut pwm = [0u16; 16];
        ctrl.start(req, false, false, 1_000).unwrap();
        assert!(ctrl.update(2_000, false, false, &mut pwm));
        assert_eq!(pwm[1], 1350);

        // 飞行中突发安全开关接通 -> 立即中止并清零全部电机输出
        assert!(!ctrl.update(3_000, false, true, &mut pwm));
        assert!(!ctrl.is_active());
        assert_eq!(pwm, [1000u16; 16]);

        // 再次启动并验证解锁瞬间中止
        ctrl.start(req, false, false, 10_000).unwrap();
        assert!(ctrl.update(11_000, false, false, &mut pwm));
        assert_eq!(pwm[1], 1350);
        assert!(!ctrl.update(12_000, true, false, &mut pwm));
        assert!(!ctrl.is_active());
        assert_eq!(pwm, [1000u16; 16]);

        // 再次启动并验证显式 stop()
        ctrl.start(req, false, false, 20_000).unwrap();
        ctrl.stop();
        assert!(!ctrl.is_active());
        assert_eq!(ctrl.active_motor_1based(), None);
        assert!(!ctrl.update(21_000, false, false, &mut pwm));
    }
}
