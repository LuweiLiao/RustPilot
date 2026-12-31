//! 标定套件的公共数据类型：常量、错误码、标定参数包、状态与求解结果。

/// 标准重力加速度（m/s²）
pub const STANDARD_GRAVITY_MPS2: f32 = 9.806_65;

/// 磁力计标定静态采样缓冲区容量（零堆分配）
pub const MAG_CAL_MAX_SAMPLES: usize = 96;

/// 传感器标定错误类型
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CalError {
    /// 有效采样数量或空间覆盖度不足
    InsufficientSamples,
    /// 6 面加速度标定尚有未采集的面或未覆盖全部 6 个正交主轴方向
    MissingFace,
    /// 线性方程组奇异或几何退化
    SingularMatrix,
    /// 迭代优化未在最大迭代次数内收敛
    DidNotConverge,
    /// 拟合均方根残差超过允许门限
    ExcessiveResidual,
    /// 求解得到的比例因子超出物理合理范围
    ScaleOutOfRange,
    /// 拟合磁场强度超出合理范围
    InvalidFieldStrength,
    /// 输入包含 NaN 或 Inf
    NonFiniteInput,
}

/// 生产级传感器标定参数包（自包含，零外部依赖，热路径直接内联执行）。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SensorCalibrationData {
    /// 陀螺仪三轴零偏（rad/s）
    pub gyro_offset_rad_s: [f32; 3],
    /// 加速度计三轴零偏（m/s²）
    pub accel_offset_mps2: [f32; 3],
    /// 加速度计三轴比例因子（默认 `[1.0; 3]`）
    pub accel_scale: [f32; 3],
    /// 磁力计硬铁偏移（mGauss）
    pub mag_offset_mgauss: [f32; 3],
    /// 磁力计对角软铁缩放因子（默认 `[1.0; 3]`）
    pub mag_diag: [f32; 3],
}

impl SensorCalibrationData {
    /// 返回单位标定参数（零偏为 0，比例为 1）。
    #[inline]
    pub const fn identity() -> Self {
        Self {
            gyro_offset_rad_s: [0.0; 3],
            accel_offset_mps2: [0.0; 3],
            accel_scale: [1.0; 3],
            mag_offset_mgauss: [0.0; 3],
            mag_diag: [1.0; 3],
        }
    }

    /// 陀螺仪热路径补偿：`raw - gyro_offset_rad_s`（单位 rad/s）。
    #[inline(always)]
    pub fn apply_gyro(&self, raw: [f32; 3]) -> [f32; 3] {
        [
            raw[0] - self.gyro_offset_rad_s[0],
            raw[1] - self.gyro_offset_rad_s[1],
            raw[2] - self.gyro_offset_rad_s[2],
        ]
    }

    /// 加速度计热路径补偿：`(raw - accel_offset_mps2) * accel_scale`（单位 m/s²）。
    #[inline(always)]
    pub fn apply_accel(&self, raw: [f32; 3]) -> [f32; 3] {
        [
            (raw[0] - self.accel_offset_mps2[0]) * self.accel_scale[0],
            (raw[1] - self.accel_offset_mps2[1]) * self.accel_scale[1],
            (raw[2] - self.accel_offset_mps2[2]) * self.accel_scale[2],
        ]
    }

    /// 磁力计热路径补偿（毫高斯 mG）：`(raw - mag_offset_mgauss) * mag_diag`。
    #[inline(always)]
    pub fn apply_mag_mgauss(&self, raw: [f32; 3]) -> [f32; 3] {
        [
            (raw[0] - self.mag_offset_mgauss[0]) * self.mag_diag[0],
            (raw[1] - self.mag_offset_mgauss[1]) * self.mag_diag[1],
            (raw[2] - self.mag_offset_mgauss[2]) * self.mag_diag[2],
        ]
    }

    /// 磁力计热路径补偿（微特斯拉 µT）：将 mG 偏移量乘以 `0.1` 转换为 µT 后应用对角软铁修正。
    #[inline(always)]
    pub fn apply_mag_ut(&self, raw_ut: [f32; 3]) -> [f32; 3] {
        const MGAUSS_TO_UT: f32 = 0.1;
        [
            (raw_ut[0] - self.mag_offset_mgauss[0] * MGAUSS_TO_UT) * self.mag_diag[0],
            (raw_ut[1] - self.mag_offset_mgauss[1] * MGAUSS_TO_UT) * self.mag_diag[1],
            (raw_ut[2] - self.mag_offset_mgauss[2] * MGAUSS_TO_UT) * self.mag_diag[2],
        ]
    }

    /// 写入加速度标定求解结果。
    #[inline]
    pub fn apply_accel_result(&mut self, result: AccelCalResult) {
        self.accel_offset_mps2 = result.offset_mps2;
        self.accel_scale = result.scale;
    }

    /// 写入磁力计标定求解结果。
    #[inline]
    pub fn apply_mag_result(&mut self, result: MagCalResult) {
        self.mag_offset_mgauss = result.offset_mgauss;
        self.mag_diag = result.diag;
    }
}

impl Default for SensorCalibrationData {
    #[inline]
    fn default() -> Self {
        Self::identity()
    }
}

/// 单个 IMU 的陀螺和加速度计标定参数。
pub type ImuCalibration = SensorCalibrationData;

/// 三个冗余 IMU 的独立标定参数，在投票前分别补偿原始采样。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct PerImuCalibration {
    pub imus: [ImuCalibration; 3],
}

impl PerImuCalibration {
    pub const fn new(shared: ImuCalibration) -> Self {
        Self { imus: [shared; 3] }
    }
    pub const fn identity() -> Self {
        Self::new(ImuCalibration::identity())
    }
    pub const fn get(&self, index: usize) -> Option<&ImuCalibration> {
        if index < 3 {
            Some(&self.imus[index])
        } else {
            None
        }
    }
    pub fn get_mut(&mut self, index: usize) -> Option<&mut ImuCalibration> {
        if index < 3 {
            Some(&mut self.imus[index])
        } else {
            None
        }
    }
    pub fn set(&mut self, index: usize, calibration: ImuCalibration) -> bool {
        if index < 3 {
            self.imus[index] = calibration;
            true
        } else {
            false
        }
    }
    pub fn apply_gyro(&self, index: usize, raw: [f32; 3]) -> [f32; 3] {
        self.get(index).map_or(raw, |c| c.apply_gyro(raw))
    }
    pub fn apply_accel(&self, index: usize, raw: [f32; 3]) -> [f32; 3] {
        self.get(index).map_or(raw, |c| c.apply_accel(raw))
    }
}

impl Default for PerImuCalibration {
    fn default() -> Self {
        Self::identity()
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub enum BootGyroCalState {
    InProgress,
    MotionDetected,
    Done([[f32; 3]; 3]),
}

/// 陀螺仪标定实时状态
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum GyroCalStatus {
    /// 未启动或已完成处于空闲态
    Idle,
    /// 正在静止采集样本（`0..=99`）
    Collecting { progress_pct: u8 },
    /// 检测到机体晃动或触碰，已自动清零并重采样
    MovedRetry,
    /// 标定完成，返回三轴零偏估计值（rad/s）
    Done([f32; 3]),
}

/// ArduPilot 6 姿态加速度标定面枚举（兼容 `MAV_CMD_PREFLIGHT_CALIBRATION` / `COMMAND_LONG(42429)`）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AccelFace {
    Level = 0,
    Left = 1,
    Right = 2,
    NoseDown = 3,
    NoseUp = 4,
    Back = 5,
}

impl AccelFace {
    /// 从 0..=5 内部索引转换
    pub const fn from_index(index: u8) -> Option<Self> {
        match index {
            0 => Some(Self::Level),
            1 => Some(Self::Left),
            2 => Some(Self::Right),
            3 => Some(Self::NoseDown),
            4 => Some(Self::NoseUp),
            5 => Some(Self::Back),
            _ => None,
        }
    }

    /// 从 MAVLink `ACCELCAL_VEHICLE_POS`（1..=6）转换
    pub const fn from_mavlink_pos(pos: u8) -> Option<Self> {
        match pos {
            1 => Some(Self::Level),
            2 => Some(Self::Left),
            3 => Some(Self::Right),
            4 => Some(Self::NoseDown),
            5 => Some(Self::NoseUp),
            6 => Some(Self::Back),
            _ => None,
        }
    }

    #[inline(always)]
    pub const fn index(self) -> usize {
        self as usize
    }

    /// 转换为 MAVLink `ACCELCAL_VEHICLE_POS` 编号（1..=6）
    #[inline(always)]
    pub const fn mavlink_pos(self) -> u8 {
        (self as u8) + 1
    }
}

/// 6 面加速度计标定求解结果
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AccelCalResult {
    pub offset_mps2: [f32; 3],
    pub scale: [f32; 3],
    pub rms_error_mps2: f32,
}

/// 磁力计标定进度快照（直接映射 MAVLink `MAG_CAL_PROGRESS` 消息字段）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MagCalProgress {
    /// 标定完成百分比（`0..=100`）
    pub completion_pct: u8,
    /// 80-bit 球面等面积分块覆盖掩码（8 卦限 × 10 子块）
    pub completion_mask: [u8; 10],
    /// 8 卦限覆盖位掩码（`0xFF` 表示 8 卦限全部覆盖）
    pub octant_mask: u8,
    /// 当前缓冲区内已收集的独立空间采样数（`0..=96`）
    pub sample_count: u8,
}

/// 磁力计 3D 标定求解结果
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MagCalResult {
    /// 硬铁偏移（mGauss）
    pub offset_mgauss: [f32; 3],
    /// 对角软铁比例因子（无量纲）
    pub diag: [f32; 3],
    /// 拟合地磁场强度（mGauss）
    pub field_strength_mgauss: f32,
    /// 拟合残差均方根 fitness（mGauss）
    pub fitness_mgauss: f32,
}
