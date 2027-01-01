//! 单一职责：ArduPilot `SERVOn_FUNCTION` 输出路由（归一化执行器 / RC 输入 -> 16 路 PWM 微秒）。
//!
//! 取值约定：
//! - `Motor(n)` 读取第 `n` 台电机的执行器（`normalized_actuators[n - 1]`），单极性 `[0, 1]` -> `min..max`；
//! - 其余受控功能沿用分配器原有的 1:1 通道布局，读取同序号执行器 `normalized_actuators[ch]`：
//!   油门/相机快门为单极性，舵面/云台/倾转为双极性 `[-1, 1]`（负半边 `trim..min`，正半边 `trim..max`）；
//! - `RcPassthrough` 透传同序号 RC 输入，`RcIn(n)` 透传第 `n` 路 RC 输入（无信号时输出 `trim`）；
//! - 上锁时：电机/油门输出 `min`，舵面/云台输出 `trim`，RC 透传保持透传，`Disabled` 输出 0（不发脉冲）。

use rp_math::clamp_f32;
use rp_params::CoreParams;

/// 输出路由通道数
pub const SERVO_CHANNELS: usize = 16;

/// ArduPilot 标准 `SERVOn_FUNCTION` 功能编号
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ServoFunction {
    Disabled,
    RcPassthrough,
    Aileron,
    Elevator,
    Rudder,
    FlaperonLeft,
    FlaperonRight,
    GroundSteering,
    /// 电机序号 `1..=12`（33..=40 对应 1..=8，82..=85 对应 9..=12）
    Motor(u8),
    Throttle,
    ThrottleLeft,
    ThrottleRight,
    TiltMotorFrontLeft,
    TiltMotorFrontRight,
    TiltMotorRear,
    /// RC 输入序号 `1..=16`（51..=66）
    RcIn(u8),
    CameraTrigger,
    MountPitch,
    MountRoll,
    MountYaw,
    /// 未单列的其他功能编号（原样保留，输出 `trim`）
    Custom(u16),
}

/// 输出的极性类别
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum OutputKind {
    Off,
    Unipolar,
    Bipolar,
    Passthrough(usize),
    Fixed,
}

impl ServoFunction {
    /// 由 ArduPilot 功能编号解析
    pub const fn from_id(id: u16) -> Self {
        match id {
            0 => Self::Disabled,
            1 => Self::RcPassthrough,
            4 => Self::Aileron,
            6 => Self::MountYaw,
            7 => Self::MountPitch,
            8 => Self::MountRoll,
            10 => Self::CameraTrigger,
            19 => Self::Elevator,
            21 => Self::Rudder,
            24 => Self::FlaperonLeft,
            25 => Self::FlaperonRight,
            26 => Self::GroundSteering,
            33..=40 => Self::Motor((id - 32) as u8),
            41 => Self::TiltMotorRear,
            51..=66 => Self::RcIn((id - 50) as u8),
            70 => Self::Throttle,
            73 => Self::ThrottleLeft,
            74 => Self::ThrottleRight,
            75 => Self::TiltMotorFrontLeft,
            76 => Self::TiltMotorFrontRight,
            82..=85 => Self::Motor((id - 73) as u8),
            other => Self::Custom(other),
        }
    }

    /// 转回 ArduPilot 功能编号（序号越界的 `Motor`/`RcIn` 返回 0）
    pub const fn id(self) -> u16 {
        match self {
            Self::Disabled => 0,
            Self::RcPassthrough => 1,
            Self::Aileron => 4,
            Self::MountYaw => 6,
            Self::MountPitch => 7,
            Self::MountRoll => 8,
            Self::CameraTrigger => 10,
            Self::Elevator => 19,
            Self::Rudder => 21,
            Self::FlaperonLeft => 24,
            Self::FlaperonRight => 25,
            Self::GroundSteering => 26,
            Self::Motor(n @ 1..=8) => 32 + n as u16,
            Self::Motor(n @ 9..=12) => 73 + n as u16,
            Self::TiltMotorRear => 41,
            Self::RcIn(n @ 1..=16) => 50 + n as u16,
            Self::Motor(_) | Self::RcIn(_) => 0,
            Self::Throttle => 70,
            Self::ThrottleLeft => 73,
            Self::ThrottleRight => 74,
            Self::TiltMotorFrontLeft => 75,
            Self::TiltMotorFrontRight => 76,
            Self::Custom(id) => id,
        }
    }

    /// 是否为推进类输出（上锁时必须输出 `min`）
    pub const fn is_motor_or_throttle(self) -> bool {
        matches!(
            self,
            Self::Motor(_) | Self::Throttle | Self::ThrottleLeft | Self::ThrottleRight
        )
    }

    const fn kind(self, channel: usize) -> OutputKind {
        match self {
            Self::Disabled | Self::Motor(0) | Self::Motor(13..) => OutputKind::Off,
            Self::RcPassthrough => OutputKind::Passthrough(channel),
            Self::RcIn(n @ 1..=16) => OutputKind::Passthrough(n as usize - 1),
            Self::RcIn(_) => OutputKind::Off,
            Self::Motor(_)
            | Self::Throttle
            | Self::ThrottleLeft
            | Self::ThrottleRight
            | Self::CameraTrigger => OutputKind::Unipolar,
            Self::Aileron
            | Self::Elevator
            | Self::Rudder
            | Self::FlaperonLeft
            | Self::FlaperonRight
            | Self::GroundSteering
            | Self::TiltMotorFrontLeft
            | Self::TiltMotorFrontRight
            | Self::TiltMotorRear
            | Self::MountPitch
            | Self::MountRoll
            | Self::MountYaw => OutputKind::Bipolar,
            Self::Custom(_) => OutputKind::Fixed,
        }
    }

    /// 该功能读取的执行器下标（`Motor(n)` 为 `n - 1`，其余为通道号）
    const fn source_index(self, channel: usize) -> usize {
        match self {
            Self::Motor(n @ 1..=12) => n as usize - 1,
            _ => channel,
        }
    }
}

/// 单个输出通道配置（`SERVOn_FUNCTION / MIN / TRIM / MAX / REVERSED`）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ServoChannelConfig {
    pub function: ServoFunction,
    pub min_us: u16,
    pub trim_us: u16,
    pub max_us: u16,
    pub reversed: bool,
}

impl Default for ServoChannelConfig {
    fn default() -> Self {
        Self::new(ServoFunction::Disabled, 1100, 1500, 1900, false)
    }
}

impl ServoChannelConfig {
    /// 构造并规整参数：`min/max` 限制在 800..=2200 us 且 `min <= max`，`trim` 夹在 `[min, max]`
    pub fn new(
        function: ServoFunction,
        min_us: u16,
        trim_us: u16,
        max_us: u16,
        reversed: bool,
    ) -> Self {
        let a = min_us.clamp(800, 2200);
        let b = max_us.clamp(800, 2200);
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        Self {
            function,
            min_us: lo,
            trim_us: trim_us.clamp(lo, hi),
            max_us: hi,
            reversed,
        }
    }

    fn lerp_us(a: u16, b: u16, t: f32) -> u16 {
        let v = a as f32 + (b as f32 - a as f32) * clamp_f32(t, 0.0, 1.0);
        libm::roundf(v) as u16
    }

    /// 单极性 `[0, 1]` -> `min..max`（反向时 `max..min`）
    fn unipolar_us(&self, x: f32) -> u16 {
        let t = clamp_f32(x, 0.0, 1.0);
        let t = if self.reversed { 1.0 - t } else { t };
        Self::lerp_us(self.min_us, self.max_us, t)
    }

    /// 双极性 `[-1, 1]` -> 以 `trim` 为中立点分段线性映射（反向时先取负）
    fn bipolar_us(&self, x: f32) -> u16 {
        let v = clamp_f32(x, -1.0, 1.0);
        let v = if self.reversed { -v } else { v };
        if v >= 0.0 {
            Self::lerp_us(self.trim_us, self.max_us, v)
        } else {
            Self::lerp_us(self.trim_us, self.min_us, -v)
        }
    }

    /// 计算本通道输出 PWM（us）
    fn output_us(&self, channel: usize, actuators: &[f32; 16], rc: &[u16; 16], armed: bool) -> u16 {
        let x = actuators[self.function.source_index(channel) % SERVO_CHANNELS];
        match self.function.kind(channel) {
            OutputKind::Off => 0,
            OutputKind::Passthrough(idx) => match rc[idx % SERVO_CHANNELS] {
                0 => self.trim_us,
                us => us.clamp(800, 2200),
            },
            OutputKind::Fixed => self.trim_us,
            OutputKind::Unipolar if !armed => {
                if self.function.is_motor_or_throttle() {
                    self.min_us
                } else {
                    self.unipolar_us(0.0)
                }
            }
            OutputKind::Bipolar if !armed => self.trim_us,
            OutputKind::Unipolar => self.unipolar_us(x),
            OutputKind::Bipolar => self.bipolar_us(x),
        }
    }
}

/// 16 路 `SERVOn_FUNCTION` 输出路由表
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ServoFunctionMap {
    pub channels: [ServoChannelConfig; SERVO_CHANNELS],
}

impl Default for ServoFunctionMap {
    /// 默认：SERVO1..4 = Motor1..4，其余禁用（与 `CoreParams::default()` 一致）
    fn default() -> Self {
        let mut channels = [ServoChannelConfig::default(); SERVO_CHANNELS];
        for (i, ch) in channels.iter_mut().take(4).enumerate() {
            ch.function = ServoFunction::Motor(i as u8 + 1);
        }
        Self { channels }
    }
}

impl ServoFunctionMap {
    /// 由 `CoreParams` 中的 SERVO1..SERVO8 参数构造（SERVO9..16 禁用，负编号视为禁用）
    pub fn from_core_params(params: &CoreParams) -> Self {
        let mut channels = [ServoChannelConfig::default(); SERVO_CHANNELS];
        let n = params.servo_func.len().min(SERVO_CHANNELS);
        for (i, ch) in channels.iter_mut().take(n).enumerate() {
            let id = u16::try_from(params.servo_func[i]).unwrap_or(0);
            *ch = ServoChannelConfig::new(
                ServoFunction::from_id(id),
                params.servo_min[i],
                params.servo_trim[i],
                params.servo_max[i],
                params.servo_rev[i] != 0,
            );
        }
        Self { channels }
    }

    /// 查找某功能所在的第一个输出通道
    pub fn channel_of(&self, function: ServoFunction) -> Option<usize> {
        self.channels.iter().position(|c| c.function == function)
    }

    /// 把归一化执行器与 RC 输入映射为 16 路 PWM（us，0 表示该通道不发脉冲）
    pub fn map_to_pwm(
        &self,
        normalized_actuators: &[f32; 16],
        rc_channels_us: &[u16; 16],
        armed: bool,
    ) -> [u16; 16] {
        let mut out = [0u16; 16];
        for (ch, (slot, cfg)) in out.iter_mut().zip(self.channels.iter()).enumerate() {
            *slot = cfg.output_us(ch, normalized_actuators, rc_channels_us, armed);
        }
        out
    }
}
