//! 电机测试的常量、请求参数与拒绝原因。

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
