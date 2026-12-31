//! ArduPilot `MAV_CMD_DO_MOTOR_TEST`（209）安全电机测试控制器（100% `#![no_std]`、`#![forbid(unsafe_code)]`、零堆分配）。
//!
//! 严格安全门禁：
//! - 仅允许在**未解锁（`!armed`）且安全开关已解除（`!safety_engaged`）**状态下启动与运行；
//! - 任意时刻检测到紧急停机、解锁尝试或安全开关重新接通，立即中止并归零至安全怠速/中立脉宽；
//! - 逐台顺序步进测试时，仅当前被测电机输出目标 PWM，其余所有电机强制锁定 `1000 us`、舵机保持中立 `1500 us`；
//! - 扩展的 `MOTOR_TEST_ORDER_ALL = 3` 只允许同时测试 M1..M4，且油门最高 5%，用于装桨前后的低速方向确认；
//! - 单台超时范围严格限定 `(0.0, 30.0]` 秒，全部序列结束后自动退出。

mod controller;
mod throttle;
mod types;

pub use controller::MotorTestController;
pub use types::{
    MotorTestRejectReason, MotorTestRequest, MotorTestThrottleType, MAV_CMD_DO_MOTOR_TEST,
    MAX_MOTOR_CHANNELS, MOTOR_TEST_MAX_PWM_US, MOTOR_TEST_MAX_TIMEOUT_S, MOTOR_TEST_MIN_PWM_US,
    MOTOR_TEST_ORDER_ALL, MOTOR_TEST_ORDER_BOARD, MOTOR_TEST_ORDER_DEFAULT,
    MOTOR_TEST_ORDER_SEQUENCE, MOTOR_TEST_SERVO_NEUTRAL_US,
};

#[cfg(test)]
mod tests;
