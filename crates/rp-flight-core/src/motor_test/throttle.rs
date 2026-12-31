//! 油门输入到 PWM 脉宽的校验与换算。

use super::types::{
    MotorTestRejectReason, MotorTestThrottleType, MOTOR_TEST_MAX_PWM_US, MOTOR_TEST_MIN_PWM_US,
};

pub(super) fn resolve_throttle_pwm(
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
