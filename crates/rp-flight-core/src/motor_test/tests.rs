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
                assert_eq!(
                    val,
                    1000,
                    "inactive motor channel {} must stay 1000",
                    ch + 1
                );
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
