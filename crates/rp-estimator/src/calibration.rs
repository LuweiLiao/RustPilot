//! 生产级多传感器标定套件（100% `#![no_std]`、`#![forbid(unsafe_code)]`、零堆分配）。
//!
//! 覆盖飞控实飞闭环必备的四大核心组件：
//! 1. [`SensorCalibrationData`]：紧凑、内联的陀螺仪/加速度计/磁力计前向补偿参数与热路径变换；
//! 2. [`GyroCalibrator`]：带静止检测（陀螺步进/偏离 + 加速度在线方差）的陀螺零偏标定器；
//! 3. [`AccelCalibrator`]：兼容 ArduPilot 6 面标定协议（`MAV_CMD_PREFLIGHT_CALIBRATION` / `42429`）的
//!    6 参数 Gauss-Newton / Levenberg-Marquardt 椭球精修求解器（抗每面 5°+ 摆放倾角）；
//! 4. [`MagCalibrator`]：固定 96 点空间均匀采样缓冲 + MAVLink `MAG_CAL_PROGRESS` 80-bit 覆盖掩码 +
//!    两阶段标定（阶段一：`f64` Kasa 代数球面拟合；阶段二：6 参数 LM 阻尼对角软铁/硬铁椭球精修）。

use core::f32::consts::FRAC_PI_2;

/// 标准重力加速度（m/s²）
pub const STANDARD_GRAVITY_MPS2: f32 = 9.806_65;
const STANDARD_GRAVITY_F64: f64 = 9.806_65;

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

#[inline(always)]
fn vec3_is_finite(v: [f32; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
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

/// 同时采集三个 IMU 的开机静止陀螺标定器。
#[derive(Copy, Clone, Debug)]
pub struct BootGyroCalibrator {
    active: bool,
    target_samples: u32,
    count: u32,
    max_gyro_step: f32,
    max_accel_delta: f32,
    gyro_sum: [[f64; 3]; 3],
    gyro_prev: [[f32; 3]; 3],
    accel_mean: [[f64; 3]; 3],
    state: BootGyroCalState,
}

impl BootGyroCalibrator {
    pub const fn new() -> Self {
        Self {
            active: false,
            target_samples: 750,
            count: 0,
            max_gyro_step: 0.05,
            max_accel_delta: 0.8,
            gyro_sum: [[0.0; 3]; 3],
            gyro_prev: [[0.0; 3]; 3],
            accel_mean: [[0.0; 3]; 3],
            state: BootGyroCalState::InProgress,
        }
    }
    pub fn start_boot_cal(&mut self, sample_rate_hz: u32) {
        self.target_samples = sample_rate_hz.saturating_mul(3).saturating_div(2).max(1);
        self.active = true;
        self.state = BootGyroCalState::InProgress;
        self.reset_accumulators();
    }
    pub fn start(&mut self, target_samples: u32) {
        self.target_samples = target_samples.max(1);
        self.active = true;
        self.state = BootGyroCalState::InProgress;
        self.reset_accumulators();
    }
    pub const fn state(&self) -> BootGyroCalState {
        self.state
    }
    pub const fn is_active(&self) -> bool {
        self.active
    }
    pub const fn sample_count(&self) -> u32 {
        self.count
    }
    pub fn push_samples(
        &mut self,
        gyros: [[f32; 3]; 3],
        accels: [[f32; 3]; 3],
    ) -> BootGyroCalState {
        if !self.active {
            return self.state;
        }
        for imu in 0..3 {
            if !vec3_is_finite(gyros[imu]) || !vec3_is_finite(accels[imu]) {
                self.motion();
                return self.state;
            }
            if self.count > 0 {
                for axis in 0..3 {
                    if libm::fabsf(gyros[imu][axis] - self.gyro_prev[imu][axis])
                        > self.max_gyro_step
                        || libm::fabs((accels[imu][axis] as f64) - self.accel_mean[imu][axis])
                            > self.max_accel_delta as f64
                    {
                        self.motion();
                        return self.state;
                    }
                }
            }
        }
        self.count += 1;
        for imu in 0..3 {
            for axis in 0..3 {
                self.gyro_sum[imu][axis] += gyros[imu][axis] as f64;
                let a = accels[imu][axis] as f64;
                let d = a - self.accel_mean[imu][axis];
                self.accel_mean[imu][axis] += d / self.count as f64;
                self.gyro_prev[imu][axis] = gyros[imu][axis];
            }
        }
        if self.count >= self.target_samples {
            let mut out = [[0.0; 3]; 3];
            for (imu, out_imu) in out.iter_mut().enumerate() {
                for (axis, value) in out_imu.iter_mut().enumerate() {
                    *value = (self.gyro_sum[imu][axis] / self.count as f64) as f32;
                }
            }
            self.active = false;
            self.state = BootGyroCalState::Done(out);
        }
        self.state
    }
    pub fn push(&mut self, gyros: [[f32; 3]; 3], accels: [[f32; 3]; 3]) -> BootGyroCalState {
        self.push_samples(gyros, accels)
    }
    fn motion(&mut self) {
        self.active = false;
        self.state = BootGyroCalState::MotionDetected;
        self.reset_accumulators();
    }
    fn reset_accumulators(&mut self) {
        self.count = 0;
        self.gyro_sum = [[0.0; 3]; 3];
        self.gyro_prev = [[0.0; 3]; 3];
        self.accel_mean = [[0.0; 3]; 3];
    }
}

impl Default for BootGyroCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 1. 陀螺仪静止验证零偏标定器（GyroCalibrator）
// ============================================================================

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

/// 多样本静止验证陀螺零偏标定器（零堆分配，`f64` 高精度累加 + Welford 在线加速度方差）。
#[derive(Copy, Clone, Debug)]
pub struct GyroCalibrator {
    active: bool,
    target_samples: u16,
    count: u16,
    max_motion_rad_s: f32,
    max_accel_delta_mps2: f32,
    max_accel_var_mps2_sq: f32,
    gyro_sum: [f64; 3],
    prev_gyro: [f32; 3],
    accel_mean: [f64; 3],
    accel_m2: [f64; 3],
    retry_count: u32,
    last_bias: Option<[f32; 3]>,
}

impl GyroCalibrator {
    const DEFAULT_MAX_MOTION_RAD_S: f32 = 0.05;
    const DEFAULT_MAX_ACCEL_DELTA_MPS2: f32 = 0.8;
    const DEFAULT_MAX_ACCEL_VAR_MPS2_SQ: f32 = 0.16;

    pub const fn new() -> Self {
        Self {
            active: false,
            target_samples: 0,
            count: 0,
            max_motion_rad_s: Self::DEFAULT_MAX_MOTION_RAD_S,
            max_accel_delta_mps2: Self::DEFAULT_MAX_ACCEL_DELTA_MPS2,
            max_accel_var_mps2_sq: Self::DEFAULT_MAX_ACCEL_VAR_MPS2_SQ,
            gyro_sum: [0.0; 3],
            prev_gyro: [0.0; 3],
            accel_mean: [0.0; 3],
            accel_m2: [0.0; 3],
            retry_count: 0,
            last_bias: None,
        }
    }

    /// 配置加速度静止门限（单拍最大跳变 m/s² 与在线方差上限 (m/s²)²）。
    pub fn with_accel_thresholds(
        mut self,
        max_accel_delta_mps2: f32,
        max_accel_var_mps2_sq: f32,
    ) -> Self {
        if max_accel_delta_mps2.is_finite() && max_accel_delta_mps2 > 0.0 {
            self.max_accel_delta_mps2 = max_accel_delta_mps2;
        }
        if max_accel_var_mps2_sq.is_finite() && max_accel_var_mps2_sq > 0.0 {
            self.max_accel_var_mps2_sq = max_accel_var_mps2_sq;
        }
        self
    }

    /// 启动一次陀螺零偏标定。
    ///
    /// - `target_samples`：目标静止采样拍数（最小钳位为 1）；
    /// - `max_motion_rad_s`：允许的最大单轴陀螺瞬时跳变或偏离均值门限（rad/s）。
    pub fn start(&mut self, target_samples: u16, max_motion_rad_s: f32) {
        self.active = true;
        self.target_samples = target_samples.max(1);
        self.max_motion_rad_s = if max_motion_rad_s.is_finite() && max_motion_rad_s > 0.0 {
            max_motion_rad_s
        } else {
            Self::DEFAULT_MAX_MOTION_RAD_S
        };
        self.retry_count = 0;
        self.reset_accumulators();
    }

    /// 取消当前标定并回到空闲态。
    pub fn cancel(&mut self) {
        self.active = false;
        self.reset_accumulators();
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[inline]
    pub const fn sample_count(&self) -> u16 {
        self.count
    }

    #[inline]
    pub const fn retry_count(&self) -> u32 {
        self.retry_count
    }

    #[inline]
    pub const fn last_bias(&self) -> Option<[f32; 3]> {
        self.last_bias
    }

    /// 推入一帧 IMU 原始采样（`gyro`: rad/s，`accel`: m/s²），实时执行静止校验与累加。
    pub fn push_sample(&mut self, gyro: [f32; 3], accel: [f32; 3]) -> GyroCalStatus {
        if !self.active {
            return GyroCalStatus::Idle;
        }

        if !vec3_is_finite(gyro) || !vec3_is_finite(accel) {
            self.retry_count = self.retry_count.saturating_add(1);
            self.reset_accumulators();
            return GyroCalStatus::MovedRetry;
        }

        if self.count > 0 {
            let inv_n = 1.0 / (self.count as f64);
            let max_g = self.max_motion_rad_s as f64;
            let max_a = self.max_accel_delta_mps2 as f64;

            for i in 0..3 {
                let step_g = libm::fabs((gyro[i] - self.prev_gyro[i]) as f64);
                let mean_g = self.gyro_sum[i] * inv_n;
                let dev_g = libm::fabs(gyro[i] as f64 - mean_g);
                let dev_a = libm::fabs(accel[i] as f64 - self.accel_mean[i]);
                if step_g > max_g || dev_g > max_g || dev_a > max_a {
                    self.retry_count = self.retry_count.saturating_add(1);
                    self.reset_accumulators();
                    return GyroCalStatus::MovedRetry;
                }
            }
        }

        // 更新陀螺累加和与加速度 Welford 在线均值/方差
        let next_count = self.count + 1;
        let n_f64 = next_count as f64;
        for i in 0..3 {
            self.gyro_sum[i] += gyro[i] as f64;
            let a = accel[i] as f64;
            let delta = a - self.accel_mean[i];
            self.accel_mean[i] += delta / n_f64;
            let delta2 = a - self.accel_mean[i];
            self.accel_m2[i] += delta * delta2;
        }
        self.prev_gyro = gyro;
        self.count = next_count;

        // 样本数 >= 2 时校核三轴加速度样本方差
        if self.count >= 2 {
            let denom = (self.count - 1) as f64;
            let max_var = self.max_accel_var_mps2_sq as f64;
            for m2 in self.accel_m2 {
                if (m2 / denom) > max_var {
                    self.retry_count = self.retry_count.saturating_add(1);
                    self.reset_accumulators();
                    return GyroCalStatus::MovedRetry;
                }
            }
        }

        if self.count >= self.target_samples {
            let inv = 1.0 / (self.count as f64);
            let bias = [
                (self.gyro_sum[0] * inv) as f32,
                (self.gyro_sum[1] * inv) as f32,
                (self.gyro_sum[2] * inv) as f32,
            ];
            self.last_bias = Some(bias);
            self.active = false;
            self.reset_accumulators();
            return GyroCalStatus::Done(bias);
        }

        let pct = (((self.count as u32) * 100) / (self.target_samples as u32)).min(99) as u8;
        GyroCalStatus::Collecting { progress_pct: pct }
    }

    fn reset_accumulators(&mut self) {
        self.count = 0;
        self.gyro_sum = [0.0; 3];
        self.prev_gyro = [0.0; 3];
        self.accel_mean = [0.0; 3];
        self.accel_m2 = [0.0; 3];
    }
}

impl Default for GyroCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 2. ArduPilot 6 面加速度计标定器（AccelCalibrator）
// ============================================================================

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

/// ArduPilot 6 面加速度计标定器（静止均采 + 轴对齐初值 + 6 参数 LM 阻尼椭球精修）。
#[derive(Copy, Clone, Debug)]
pub struct AccelCalibrator {
    active: bool,
    samples_per_face: u16,
    max_accel_delta_mps2: f32,
    max_accel_var_mps2_sq: f32,
    face_averages: [[f32; 3]; 6],
    captured_mask: u8,
    current_face: Option<AccelFace>,
    accum_count: u16,
    accum_mean: [f64; 3],
    accum_m2: [f64; 3],
}

impl AccelCalibrator {
    pub const DEFAULT_SAMPLES_PER_FACE: u16 = 64;
    pub const MAX_RMS_ERROR_MPS2: f32 = 0.6;
    pub const MIN_VALID_SCALE: f32 = 0.75;
    pub const MAX_VALID_SCALE: f32 = 1.25;

    const DEFAULT_MAX_DELTA_MPS2: f32 = 0.8;
    const DEFAULT_MAX_VAR_MPS2_SQ: f32 = 0.25;

    pub const fn new() -> Self {
        Self {
            active: false,
            samples_per_face: Self::DEFAULT_SAMPLES_PER_FACE,
            max_accel_delta_mps2: Self::DEFAULT_MAX_DELTA_MPS2,
            max_accel_var_mps2_sq: Self::DEFAULT_MAX_VAR_MPS2_SQ,
            face_averages: [[0.0; 3]; 6],
            captured_mask: 0,
            current_face: None,
            accum_count: 0,
            accum_mean: [0.0; 3],
            accum_m2: [0.0; 3],
        }
    }

    /// 自定义每面静止平均采样拍数（默认 64 拍）。
    pub const fn with_samples_per_face(mut self, samples: u16) -> Self {
        self.samples_per_face = if samples == 0 { 1 } else { samples };
        self
    }

    /// 重置全部 6 个面状态并开始新一轮加速度标定。
    pub fn start(&mut self) {
        self.active = true;
        self.face_averages = [[0.0; 3]; 6];
        self.captured_mask = 0;
        self.reset_face_accum();
    }

    /// 取消标定。
    pub fn cancel(&mut self) {
        self.active = false;
        self.reset_face_accum();
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[inline]
    pub const fn samples_per_face(&self) -> u16 {
        self.samples_per_face
    }

    #[inline]
    pub const fn captured_mask(&self) -> u8 {
        self.captured_mask
    }

    #[inline]
    pub const fn is_face_captured(&self, face: AccelFace) -> bool {
        (self.captured_mask & (1 << (face as u8))) != 0
    }

    #[inline]
    pub const fn all_faces_captured(&self) -> bool {
        self.captured_mask == 0b0011_1111
    }

    #[inline]
    pub fn face_average(&self, face: AccelFace) -> Option<[f32; 3]> {
        if self.is_face_captured(face) {
            Some(self.face_averages[face.index()])
        } else {
            None
        }
    }

    /// 对指定面推入一拍原始加速度采样（m/s²），实时执行静止校验并在凑满 `samples_per_face` 拍后锁存该面均值。
    ///
    /// 返回 `true` 表示该面刚刚完成采集并已记录；返回 `false` 表示仍在采集中或因抖动已重置该面累加器。
    pub fn capture_face_sample(&mut self, face: AccelFace, raw_accel: [f32; 3]) -> bool {
        if !vec3_is_finite(raw_accel) {
            self.reset_face_accum();
            return false;
        }
        let norm_sq =
            raw_accel[0] * raw_accel[0] + raw_accel[1] * raw_accel[1] + raw_accel[2] * raw_accel[2];
        // 静止加速度模长物理合理窗口（约 0.2g..2.5g），拒绝传感器饱和/零帧
        if !(4.0..=625.0).contains(&norm_sq) {
            self.reset_face_accum();
            return false;
        }

        if self.current_face != Some(face) {
            self.reset_face_accum();
            self.current_face = Some(face);
        }

        if self.accum_count > 0 {
            let max_d = self.max_accel_delta_mps2 as f64;
            for (&raw_i, &mean_i) in raw_accel.iter().zip(self.accum_mean.iter()) {
                if libm::fabs(raw_i as f64 - mean_i) > max_d {
                    self.reset_face_accum();
                    self.current_face = Some(face);
                    return false;
                }
            }
        }

        let next = self.accum_count + 1;
        let n_f64 = next as f64;
        for ((&raw_i, mean_i), m2_i) in raw_accel
            .iter()
            .zip(self.accum_mean.iter_mut())
            .zip(self.accum_m2.iter_mut())
        {
            let a = raw_i as f64;
            let delta = a - *mean_i;
            *mean_i += delta / n_f64;
            let delta2 = a - *mean_i;
            *m2_i += delta * delta2;
        }
        self.accum_count = next;

        if self.accum_count >= 2 {
            let denom = (self.accum_count - 1) as f64;
            let max_var = self.max_accel_var_mps2_sq as f64;
            for m2 in self.accum_m2 {
                if (m2 / denom) > max_var {
                    self.reset_face_accum();
                    self.current_face = Some(face);
                    return false;
                }
            }
        }

        if self.accum_count >= self.samples_per_face {
            let avg = [
                self.accum_mean[0] as f32,
                self.accum_mean[1] as f32,
                self.accum_mean[2] as f32,
            ];
            self.record_face_average(face, avg);
            self.reset_face_accum();
            return true;
        }

        false
    }

    /// 直接写入某一姿态面的平均加速度向量（适用于脚本化、预平均或快速标定）。
    pub fn record_face_average(&mut self, face: AccelFace, avg: [f32; 3]) {
        let idx = face.index();
        self.face_averages[idx] = avg;
        self.captured_mask |= 1 << (face as u8);
    }

    /// 求解 6 面加速度计零偏与比例因子：
    /// 1. 校验 6 个面齐全、有限且覆盖全部 6 个正交主轴方向（±X、±Y、±Z）；
    /// 2. 计算轴对齐 6 点解析初值；
    /// 3. 运行 6 参数 Levenberg-Marquardt 阻尼 Gauss-Newton 椭球精修（对每面轻微倾角免疫）；
    /// 4. 校验残差 `<= 0.6 m/s²` 与比例因子在 `[0.75..=1.25]` 内。
    pub fn solve(&self) -> Result<AccelCalResult, CalError> {
        if !self.all_faces_captured() {
            return Err(CalError::MissingFace);
        }

        let mut pts = [[0.0f64; 3]; 6];
        for (k, raw) in self.face_averages.iter().enumerate() {
            if !vec3_is_finite(*raw) {
                return Err(CalError::NonFiniteInput);
            }
            pts[k] = [raw[0] as f64, raw[1] as f64, raw[2] as f64];
        }

        // 1. 轴对齐 6 点极值初值估计（对任意面符号约定均稳健）
        let mut init_ofs = [0.0f64; 3];
        let mut init_scale = [1.0f64; 3];
        for j in 0..3 {
            let mut vmin = pts[0][j];
            let mut vmax = pts[0][j];
            for p in &pts[1..] {
                if p[j] < vmin {
                    vmin = p[j];
                }
                if p[j] > vmax {
                    vmax = p[j];
                }
            }
            let span = vmax - vmin;
            if span < STANDARD_GRAVITY_F64 {
                return Err(CalError::MissingFace);
            }
            init_ofs[j] = 0.5 * (vmax + vmin);
            init_scale[j] = (2.0 * STANDARD_GRAVITY_F64) / span;
        }

        // 确认 6 个面确实分别落在 ±X、±Y、±Z 6 个主方向附近（每方向内积 > 0.7，即约 45° 内）
        let mut dir_mask: u8 = 0;
        for p in &pts {
            let dx = (p[0] - init_ofs[0]) * init_scale[0];
            let dy = (p[1] - init_ofs[1]) * init_scale[1];
            let dz = (p[2] - init_ofs[2]) * init_scale[2];
            let norm = libm::sqrt(dx * dx + dy * dy + dz * dz);
            if norm < 1e-6 {
                return Err(CalError::SingularMatrix);
            }
            let ux = dx / norm;
            let uy = dy / norm;
            let uz = dz / norm;
            let ax = libm::fabs(ux);
            let ay = libm::fabs(uy);
            let az = libm::fabs(uz);
            let (dir_bit, dom) = if ax >= ay && ax >= az {
                (if ux >= 0.0 { 0 } else { 1 }, ax)
            } else if ay >= ax && ay >= az {
                (if uy >= 0.0 { 2 } else { 3 }, ay)
            } else {
                (if uz >= 0.0 { 4 } else { 5 }, az)
            };
            if dom < 0.7 {
                return Err(CalError::MissingFace);
            }
            dir_mask |= 1 << dir_bit;
        }
        if dir_mask != 0b0011_1111 {
            return Err(CalError::MissingFace);
        }

        // 2. 6 参数 Levenberg-Marquardt 阻尼 Gauss-Newton 椭球精修
        let (ofs, scale, rms, converged) =
            fit_diagonal_ellipsoid_lm(&pts, init_ofs, init_scale, STANDARD_GRAVITY_F64, 60)?;

        for s in scale {
            if !s.is_finite()
                || (s as f32) < Self::MIN_VALID_SCALE
                || (s as f32) > Self::MAX_VALID_SCALE
            {
                return Err(CalError::ScaleOutOfRange);
            }
        }
        for o in ofs {
            if !o.is_finite() || libm::fabs(o) > 50.0 {
                return Err(CalError::ExcessiveResidual);
            }
        }

        let rms_f32 = rms as f32;
        if !rms_f32.is_finite() || rms_f32 > Self::MAX_RMS_ERROR_MPS2 {
            return Err(CalError::ExcessiveResidual);
        }
        if !converged && rms_f32 > 0.05 {
            return Err(CalError::DidNotConverge);
        }

        Ok(AccelCalResult {
            offset_mps2: [ofs[0] as f32, ofs[1] as f32, ofs[2] as f32],
            scale: [scale[0] as f32, scale[1] as f32, scale[2] as f32],
            rms_error_mps2: rms_f32,
        })
    }

    fn reset_face_accum(&mut self) {
        self.current_face = None;
        self.accum_count = 0;
        self.accum_mean = [0.0; 3];
        self.accum_m2 = [0.0; 3];
    }
}

impl Default for AccelCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 3. 磁力计 3D 球面 + 对角椭球标定器（MagCalibrator）
// ============================================================================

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

/// 3D 磁力计球面 + 对角椭球标定器（零堆分配、固定 96 点缓冲区、MAVLink 进度掩码兼容）。
#[derive(Copy, Clone, Debug)]
pub struct MagCalibrator {
    samples: [[f32; 3]; MAG_CAL_MAX_SAMPLES],
    count: usize,
    min_raw: [f32; 3],
    max_raw: [f32; 3],
    min_separation_mgauss: f32,
    max_fitness_mgauss: f32,
    completion_mask: [u8; 10],
    octant_mask: u8,
    completion_pct: u8,
    active: bool,
}

impl MagCalibrator {
    pub const MIN_SAMPLES_TO_SOLVE: usize = 16;
    pub const MIN_OCTANTS_TO_SOLVE: u32 = 6;
    pub const DEFAULT_MIN_SEPARATION_MGAUSS: f32 = 35.0;
    pub const DEFAULT_MAX_FITNESS_MGAUSS: f32 = 35.0;
    pub const MIN_VALID_DIAG: f32 = 0.5;
    pub const MAX_VALID_DIAG: f32 = 2.0;
    pub const MIN_FIELD_STRENGTH_MGAUSS: f32 = 100.0;
    pub const MAX_FIELD_STRENGTH_MGAUSS: f32 = 1_200.0;

    pub const fn new() -> Self {
        Self {
            samples: [[0.0; 3]; MAG_CAL_MAX_SAMPLES],
            count: 0,
            min_raw: [0.0; 3],
            max_raw: [0.0; 3],
            min_separation_mgauss: Self::DEFAULT_MIN_SEPARATION_MGAUSS,
            max_fitness_mgauss: Self::DEFAULT_MAX_FITNESS_MGAUSS,
            completion_mask: [0; 10],
            octant_mask: 0,
            completion_pct: 0,
            active: false,
        }
    }

    /// 配置样本间最小欧氏距离门槛（mGauss，默认 35 mG）。
    pub fn with_min_separation_mgauss(mut self, sep_mgauss: f32) -> Self {
        if sep_mgauss.is_finite() && sep_mgauss >= 0.0 {
            self.min_separation_mgauss = sep_mgauss;
        }
        self
    }

    /// 配置求解可接受的最大残差门限（mGauss，默认 35 mG）。
    pub fn with_max_fitness_mgauss(mut self, max_fitness_mgauss: f32) -> Self {
        if max_fitness_mgauss.is_finite() && max_fitness_mgauss > 0.0 {
            self.max_fitness_mgauss = max_fitness_mgauss;
        }
        self
    }

    /// 清空采样缓冲区并启动磁力计标定。
    pub fn start(&mut self) {
        self.count = 0;
        self.min_raw = [0.0; 3];
        self.max_raw = [0.0; 3];
        self.completion_mask = [0; 10];
        self.octant_mask = 0;
        self.completion_pct = 0;
        self.active = true;
    }

    /// 停止采样标志（保留已采集样本供后续查阅或求解）。
    pub fn stop(&mut self) {
        self.active = false;
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.active
    }

    #[inline]
    pub const fn sample_count(&self) -> usize {
        self.count
    }

    #[inline]
    pub const fn completion_mask(&self) -> [u8; 10] {
        self.completion_mask
    }

    #[inline]
    pub const fn completion_pct(&self) -> u8 {
        self.completion_pct
    }

    #[inline]
    pub const fn octant_mask(&self) -> u8 {
        self.octant_mask
    }

    #[inline]
    pub const fn progress(&self) -> MagCalProgress {
        MagCalProgress {
            completion_pct: self.completion_pct,
            completion_mask: self.completion_mask,
            octant_mask: self.octant_mask,
            sample_count: self.count as u8,
        }
    }

    /// 推入一帧原始三轴磁场采样（单位 mGauss）。
    ///
    /// 强制最小空间间距以防原地堆积；当 96 槽位已满且新点位于更稀疏区域时，自动替换最拥挤的冗余样本。
    /// 返回 `true` 表示样本被采纳。
    pub fn push_sample(&mut self, raw_mgauss: [f32; 3]) -> bool {
        if !vec3_is_finite(raw_mgauss) {
            return false;
        }
        // 拒绝异常饱和或全零无效值
        let mag_sq = raw_mgauss[0] * raw_mgauss[0]
            + raw_mgauss[1] * raw_mgauss[1]
            + raw_mgauss[2] * raw_mgauss[2];
        if !(1.0..=2.5e9).contains(&mag_sq) {
            return false;
        }

        let min_sep_sq = self.min_separation_mgauss * self.min_separation_mgauss;

        // 检查新点与所有已有样本的最小距离
        let mut min_new_dist_sq = f32::MAX;
        for sample in &self.samples[..self.count] {
            let d2 = dist_sq_f32(raw_mgauss, *sample);
            if d2 < min_new_dist_sq {
                min_new_dist_sq = d2;
            }
        }

        if self.count > 0 && min_new_dist_sq < min_sep_sq {
            return false;
        }

        if self.count < MAG_CAL_MAX_SAMPLES {
            self.samples[self.count] = raw_mgauss;
            self.count += 1;
        } else {
            // 缓冲区满时：若新点比现有最拥挤的一对点更稀疏，则替换其中一点以提升全球覆盖度
            let mut closest_pair_sq = f32::MAX;
            let mut replace_idx = 0usize;
            for i in 0..MAG_CAL_MAX_SAMPLES {
                for j in (i + 1)..MAG_CAL_MAX_SAMPLES {
                    let d2 = dist_sq_f32(self.samples[i], self.samples[j]);
                    if d2 < closest_pair_sq {
                        closest_pair_sq = d2;
                        replace_idx = j;
                    }
                }
            }
            if min_new_dist_sq <= closest_pair_sq {
                return false;
            }
            self.samples[replace_idx] = raw_mgauss;
        }

        self.recompute_coverage();
        true
    }

    /// 两阶段磁力计标定求解：
    /// 1. 阶段一：中心平移后的 `f64` Kasa 4×4 代数球面拟合（局部主元高斯消元）获得硬铁初值 `ofs` 与半径 `R`；
    /// 2. 阶段二：6 参数 Levenberg-Marquardt 阻尼 Gauss-Newton 精修硬铁偏移与对角软铁缩放因子。
    pub fn solve(&self) -> Result<MagCalResult, CalError> {
        self.solve_internal(None)
    }

    /// 与 [`Self::solve`] 相同，但在已知当地参考地磁场总强 `ref_field_mgauss`（例如来自 WMM 模型）时，
    /// 将对角软铁缩放因子与磁场强度按参考值精确归一化。
    pub fn solve_with_reference_field(
        &self,
        ref_field_mgauss: f32,
    ) -> Result<MagCalResult, CalError> {
        if !ref_field_mgauss.is_finite()
            || !(Self::MIN_FIELD_STRENGTH_MGAUSS..=Self::MAX_FIELD_STRENGTH_MGAUSS)
                .contains(&ref_field_mgauss)
        {
            return Err(CalError::InvalidFieldStrength);
        }
        self.solve_internal(Some(ref_field_mgauss as f64))
    }

    fn solve_internal(&self, ref_field: Option<f64>) -> Result<MagCalResult, CalError> {
        if self.count < Self::MIN_SAMPLES_TO_SOLVE
            || self.octant_mask.count_ones() < Self::MIN_OCTANTS_TO_SOLVE
        {
            return Err(CalError::InsufficientSamples);
        }

        let mut pts = [[0.0f64; 3]; MAG_CAL_MAX_SAMPLES];
        for (dst, src) in pts[..self.count]
            .iter_mut()
            .zip(self.samples[..self.count].iter())
        {
            if !vec3_is_finite(*src) {
                return Err(CalError::NonFiniteInput);
            }
            *dst = [src[0] as f64, src[1] as f64, src[2] as f64];
        }
        let slice = &pts[..self.count];

        // 阶段一：Kasa 4x4 代数球面拟合（先减样本均值提升矩阵条件数）
        let (kasa_ofs, kasa_radius) = kasa_sphere_fit(slice)?;
        if !kasa_radius.is_finite()
            || (kasa_radius as f32) < Self::MIN_FIELD_STRENGTH_MGAUSS
            || (kasa_radius as f32) > Self::MAX_FIELD_STRENGTH_MGAUSS
        {
            return Err(CalError::InvalidFieldStrength);
        }

        let target_radius = ref_field.unwrap_or(kasa_radius);
        let init_diag = [target_radius / kasa_radius; 3];

        // 阶段二：6 参数 Levenberg-Marquardt 对角椭球精修（ofs[3] + diag[3]）
        let (ofs, diag, rms, converged) =
            fit_diagonal_ellipsoid_lm(slice, kasa_ofs, init_diag, target_radius, 80)?;

        for d in diag {
            if !d.is_finite()
                || (d as f32) < Self::MIN_VALID_DIAG
                || (d as f32) > Self::MAX_VALID_DIAG
            {
                return Err(CalError::ScaleOutOfRange);
            }
        }
        for o in ofs {
            if !o.is_finite() {
                return Err(CalError::DidNotConverge);
            }
        }

        let fitness_f32 = rms as f32;
        if !fitness_f32.is_finite() || fitness_f32 > self.max_fitness_mgauss {
            return Err(CalError::ExcessiveResidual);
        }
        if !converged && fitness_f32 > 5.0 {
            return Err(CalError::DidNotConverge);
        }

        Ok(MagCalResult {
            offset_mgauss: [ofs[0] as f32, ofs[1] as f32, ofs[2] as f32],
            diag: [diag[0] as f32, diag[1] as f32, diag[2] as f32],
            field_strength_mgauss: target_radius as f32,
            fitness_mgauss: fitness_f32,
        })
    }

    fn recompute_coverage(&mut self) {
        if self.count == 0 {
            self.completion_mask = [0; 10];
            self.octant_mask = 0;
            self.completion_pct = 0;
            return;
        }

        let mut min_v = self.samples[0];
        let mut max_v = self.samples[0];
        for s in &self.samples[1..self.count] {
            for i in 0..3 {
                if s[i] < min_v[i] {
                    min_v[i] = s[i];
                }
                if s[i] > max_v[i] {
                    max_v[i] = s[i];
                }
            }
        }
        self.min_raw = min_v;
        self.max_raw = max_v;

        let center = [
            0.5 * (min_v[0] + max_v[0]),
            0.5 * (min_v[1] + max_v[1]),
            0.5 * (min_v[2] + max_v[2]),
        ];

        let mut mask = [0u8; 10];
        let mut oct_mask = 0u8;
        for s in &self.samples[..self.count] {
            let dx = s[0] - center[0];
            let dy = s[1] - center[1];
            let dz = s[2] - center[2];
            let norm = libm::sqrtf(dx * dx + dy * dy + dz * dz);
            if norm < 1e-3 {
                continue;
            }
            let ux = dx / norm;
            let uy = dy / norm;
            let uz = dz / norm;

            let oct = usize::from(ux >= 0.0)
                | (usize::from(uy >= 0.0) << 1)
                | (usize::from(uz >= 0.0) << 2);
            oct_mask |= 1 << oct;

            // 每卦限划分为 2(高程 |uz| 等面积) × 5(方位角) = 10 个等面积子块，总计 80 bit
            let el_bin = usize::from(libm::fabsf(uz) >= 0.5);
            let az_norm = libm::atan2f(libm::fabsf(uy), libm::fabsf(ux)) / FRAC_PI_2;
            let az_bin = ((az_norm * 5.0) as usize).min(4);
            let bit = oct * 10 + el_bin * 5 + az_bin;
            mask[bit / 8] |= 1 << (bit % 8);
        }

        let mut bins_filled = 0u32;
        for b in mask {
            bins_filled += b.count_ones();
        }
        let octs_filled = oct_mask.count_ones();

        // 8 卦限覆盖占 50% 权重 + 48 个等面积球面子块覆盖占 50% 权重
        let oct_score = (octs_filled * 50) / 8;
        let bin_score = (bins_filled.min(48) * 50) / 48;
        let mut pct = (oct_score + bin_score).min(100) as u8;
        if self.count < Self::MIN_SAMPLES_TO_SOLVE && pct >= 100 {
            pct = 99;
        }

        self.completion_mask = mask;
        self.octant_mask = oct_mask;
        self.completion_pct = pct;
    }
}

impl Default for MagCalibrator {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 内部纯 no_std 数值线性代数与 Levenberg-Marquardt 椭球拟合核（f64，零堆分配）
// ============================================================================

#[inline(always)]
fn dist_sq_f32(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

/// 局部主元 `f64` 高斯消元求解 `N×N` 线性方程组 `A x = b`（零堆分配）。
fn solve_linear_system<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let mut pivot_row = col;
        let mut max_abs = libm::fabs(a[col][col]);
        for (row, rdata) in a.iter().enumerate().skip(col + 1) {
            let v = libm::fabs(rdata[col]);
            if v > max_abs {
                max_abs = v;
                pivot_row = row;
            }
        }

        if !max_abs.is_finite() || max_abs < 1e-12 {
            return None;
        }

        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }

        let pivot_row_vals = a[col];
        let pivot = pivot_row_vals[col];
        for row in (col + 1)..N {
            let factor = a[row][col] / pivot;
            a[row][col] = 0.0;
            for (dst, &src) in a[row][(col + 1)..]
                .iter_mut()
                .zip(pivot_row_vals[(col + 1)..].iter())
            {
                *dst -= factor * src;
            }
            b[row] -= factor * b[col];
        }
    }

    let mut x = [0.0f64; N];
    for row in (0..N).rev() {
        let mut sum = b[row];
        for k in (row + 1)..N {
            sum -= a[row][k] * x[k];
        }
        let diag = a[row][row];
        if !diag.is_finite() || libm::fabs(diag) < 1e-12 {
            return None;
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        x[row] = val;
    }

    Some(x)
}

/// 阶段一：中心平移后的 Kasa 4×4 代数球面拟合（`f64`）。
fn kasa_sphere_fit(pts: &[[f64; 3]]) -> Result<([f64; 3], f64), CalError> {
    let n = pts.len();
    if n < 4 {
        return Err(CalError::InsufficientSamples);
    }

    let inv_n = 1.0 / (n as f64);
    let mut mean = [0.0f64; 3];
    for p in pts {
        mean[0] += p[0];
        mean[1] += p[1];
        mean[2] += p[2];
    }
    mean[0] *= inv_n;
    mean[1] *= inv_n;
    mean[2] *= inv_n;

    let mut ata = [[0.0f64; 4]; 4];
    let mut atb = [0.0f64; 4];

    for p in pts {
        let qx = p[0] - mean[0];
        let qy = p[1] - mean[1];
        let qz = p[2] - mean[2];
        let row = [qx, qy, qz, 1.0];
        let rhs = qx * qx + qy * qy + qz * qz;

        for r in 0..4 {
            atb[r] += row[r] * rhs;
            for c in 0..4 {
                ata[r][c] += row[r] * row[c];
            }
        }
    }

    let sol = solve_linear_system(ata, atb).ok_or(CalError::SingularMatrix)?;
    let dc = [0.5 * sol[0], 0.5 * sol[1], 0.5 * sol[2]];
    let r_sq = sol[3] + dc[0] * dc[0] + dc[1] * dc[1] + dc[2] * dc[2];
    if !r_sq.is_finite() || r_sq <= 1e-6 {
        return Err(CalError::InvalidFieldStrength);
    }

    let ofs = [mean[0] + dc[0], mean[1] + dc[1], mean[2] + dc[2]];
    Ok((ofs, libm::sqrt(r_sq)))
}

/// 评估对角椭球残差总平方和 `sum((||(p - ofs) * diag|| - radius)^2)`。
fn eval_ellipsoid_sse(pts: &[[f64; 3]], ofs: [f64; 3], diag: [f64; 3], radius: f64) -> Option<f64> {
    let mut sse = 0.0f64;
    for p in pts {
        let cx = diag[0] * (p[0] - ofs[0]);
        let cy = diag[1] * (p[1] - ofs[1]);
        let cz = diag[2] * (p[2] - ofs[2]);
        let n = libm::sqrt(cx * cx + cy * cy + cz * cz);
        if !n.is_finite() {
            return None;
        }
        let r = n - radius;
        sse += r * r;
    }
    if sse.is_finite() {
        Some(sse)
    } else {
        None
    }
}

/// 6 参数（`ofs[3]` + `diag[3]`）Levenberg-Marquardt 阻尼 Gauss-Newton 椭球精修求解器（`f64`，零堆分配）。
fn fit_diagonal_ellipsoid_lm(
    pts: &[[f64; 3]],
    init_ofs: [f64; 3],
    init_diag: [f64; 3],
    target_radius: f64,
    max_iters: usize,
) -> Result<([f64; 3], [f64; 3], f64, bool), CalError> {
    let n_pts = pts.len();
    if n_pts < 6 {
        return Err(CalError::InsufficientSamples);
    }

    let mut ofs = init_ofs;
    let mut diag = init_diag;
    let mut sse =
        eval_ellipsoid_sse(pts, ofs, diag, target_radius).ok_or(CalError::NonFiniteInput)?;
    let mut lambda = 1e-4f64;
    let mut converged = false;

    for _ in 0..max_iters {
        let mut h = [[0.0f64; 6]; 6];
        let mut g = [0.0f64; 6];

        for p in pts {
            let dx = p[0] - ofs[0];
            let dy = p[1] - ofs[1];
            let dz = p[2] - ofs[2];
            let cx = diag[0] * dx;
            let cy = diag[1] * dy;
            let cz = diag[2] * dz;
            let norm = libm::sqrt(cx * cx + cy * cy + cz * cz);
            if !norm.is_finite() || norm < 1e-9 {
                return Err(CalError::SingularMatrix);
            }
            let r = norm - target_radius;
            let inv_norm = 1.0 / norm;
            let j_row = [
                -diag[0] * cx * inv_norm,
                -diag[1] * cy * inv_norm,
                -diag[2] * cz * inv_norm,
                cx * dx * inv_norm,
                cy * dy * inv_norm,
                cz * dz * inv_norm,
            ];

            for ((h_row, &jr), g_slot) in h.iter_mut().zip(j_row.iter()).zip(g.iter_mut()) {
                *g_slot -= jr * r;
                for (h_slot, &jc) in h_row.iter_mut().zip(j_row.iter()) {
                    *h_slot += jr * jc;
                }
            }
        }

        let mut accepted = false;
        let mut last_step_inf = 0.0f64;

        for _ in 0..10 {
            let mut h_damped = h;
            for (i, row) in h_damped.iter_mut().enumerate() {
                let scale_diag = if row[i] > 1.0 { row[i] } else { 1.0 };
                row[i] += lambda * scale_diag;
            }

            if let Some(delta) = solve_linear_system(h_damped, g) {
                let cand_ofs = [ofs[0] + delta[0], ofs[1] + delta[1], ofs[2] + delta[2]];
                let cand_diag = [diag[0] + delta[3], diag[1] + delta[4], diag[2] + delta[5]];

                if cand_diag[0] > 0.1 && cand_diag[1] > 0.1 && cand_diag[2] > 0.1 {
                    if let Some(cand_sse) =
                        eval_ellipsoid_sse(pts, cand_ofs, cand_diag, target_radius)
                    {
                        if cand_sse <= sse {
                            let mut step_inf = 0.0f64;
                            for d in delta {
                                let ad = libm::fabs(d);
                                if ad > step_inf {
                                    step_inf = ad;
                                }
                            }
                            let improvement = sse - cand_sse;
                            ofs = cand_ofs;
                            diag = cand_diag;
                            sse = cand_sse;
                            lambda = (lambda * 0.3).max(1e-12);
                            last_step_inf = step_inf;
                            accepted = true;

                            if step_inf < 1e-9 || (improvement < 1e-14 && step_inf < 1e-6) {
                                converged = true;
                            }
                            break;
                        }
                    }
                }
            }

            lambda = (lambda * 10.0).min(1e9);
            if lambda >= 1e9 {
                break;
            }
        }

        if converged || (!accepted && last_step_inf < 1e-9 && lambda >= 1e9) {
            break;
        }
    }

    let rms = libm::sqrt(sse / (n_pts as f64));
    Ok((ofs, diag, rms, converged))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 确定性 32-bit LCG 伪随机数发生器（零外部依赖）
    struct TestRng(u64);

    impl TestRng {
        fn new(seed: u64) -> Self {
            Self(seed)
        }

        fn next_f32(&mut self) -> f32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let bits = ((self.0 >> 40) as u32) as f32;
            (bits / 16_777_216.0) * 2.0 - 1.0
        }
    }

    fn rotate_xyz(v: [f64; 3], rx_deg: f64, ry_deg: f64, rz_deg: f64) -> [f64; 3] {
        let deg2rad = core::f64::consts::PI / 180.0;
        let (sx, cx) = (libm::sin(rx_deg * deg2rad), libm::cos(rx_deg * deg2rad));
        let (sy, cy) = (libm::sin(ry_deg * deg2rad), libm::cos(ry_deg * deg2rad));
        let (sz, cz) = (libm::sin(rz_deg * deg2rad), libm::cos(rz_deg * deg2rad));

        // Rx
        let x1 = v[0];
        let y1 = cx * v[1] - sx * v[2];
        let z1 = sx * v[1] + cx * v[2];
        // Ry
        let x2 = cy * x1 + sy * z1;
        let y2 = y1;
        let z2 = -sy * x1 + cy * z1;
        // Rz
        [cz * x2 - sz * y2, sz * x2 + cz * y2, z2]
    }

    #[test]
    fn sensor_calibration_data_hot_path_transforms() {
        let cal = SensorCalibrationData {
            gyro_offset_rad_s: [0.01, -0.02, 0.03],
            accel_offset_mps2: [0.45, -0.32, 0.61],
            accel_scale: [1.03, 0.97, 1.02],
            mag_offset_mgauss: [-180.0, 240.0, -110.0],
            mag_diag: [1.12, 0.91, 1.05],
        };

        let g = cal.apply_gyro([0.01, -0.02, 0.03]);
        assert!(g[0].abs() < 1e-6 && g[1].abs() < 1e-6 && g[2].abs() < 1e-6);

        let a = cal.apply_accel([0.45, -0.32, -9.80665 / 1.02 + 0.61]);
        assert!(a[0].abs() < 1e-5);
        assert!(a[1].abs() < 1e-5);
        assert!((a[2] + 9.80665).abs() < 1e-4);

        let m_mg = cal.apply_mag_mgauss([300.0 - 180.0, 100.0 + 240.0, -200.0 - 110.0]);
        assert!((m_mg[0] - 300.0 * 1.12).abs() < 1e-3);
        assert!((m_mg[1] - 100.0 * 0.91).abs() < 1e-3);
        assert!((m_mg[2] + 200.0 * 1.05).abs() < 1e-3);

        // mG -> uT: 1 mG = 0.1 uT
        let m_ut = cal.apply_mag_ut([30.0 - 18.0, 10.0 + 24.0, -20.0 - 11.0]);
        assert!((m_ut[0] - m_mg[0] * 0.1).abs() < 1e-4);
        assert!((m_ut[1] - m_mg[1] * 0.1).abs() < 1e-4);
        assert!((m_ut[2] - m_mg[2] * 0.1).abs() < 1e-4);
    }

    #[test]
    fn gyro_calibrator_converges_and_rejects_motion_cleanly() {
        let mut cal = GyroCalibrator::new();
        let true_bias = [0.015f32, -0.023, 0.008];
        let gravity = [0.0f32, 0.0, -STANDARD_GRAVITY_MPS2];

        assert_eq!(cal.push_sample(true_bias, gravity), GyroCalStatus::Idle);

        cal.start(200, 0.05);
        assert!(cal.is_active());

        let mut rng = TestRng::new(0x1234_5678);

        // 先喂 50 拍静止带噪数据
        for _ in 0..50 {
            let g = [
                true_bias[0] + rng.next_f32() * 0.003,
                true_bias[1] + rng.next_f32() * 0.003,
                true_bias[2] + rng.next_f32() * 0.003,
            ];
            let a = [
                gravity[0] + rng.next_f32() * 0.03,
                gravity[1] + rng.next_f32() * 0.03,
                gravity[2] + rng.next_f32() * 0.03,
            ];
            assert!(matches!(
                cal.push_sample(g, a),
                GyroCalStatus::Collecting { .. }
            ));
        }
        assert_eq!(cal.sample_count(), 50);

        // 模拟触碰机体：陀螺突跳 0.25 rad/s，必须触发 MovedRetry 并清零累加器
        let status_bump =
            cal.push_sample([true_bias[0] + 0.25, true_bias[1], true_bias[2]], gravity);
        assert_eq!(status_bump, GyroCalStatus::MovedRetry);
        assert_eq!(cal.sample_count(), 0);
        assert_eq!(cal.retry_count(), 1);

        // 再喂 20 拍后模拟加速度敲击（> 0.8 m/s²）
        for _ in 0..20 {
            let _ = cal.push_sample(true_bias, gravity);
        }
        let status_tap = cal.push_sample(true_bias, [1.5, 0.0, -STANDARD_GRAVITY_MPS2]);
        assert_eq!(status_tap, GyroCalStatus::MovedRetry);
        assert_eq!(cal.sample_count(), 0);
        assert_eq!(cal.retry_count(), 2);

        // 重新静止采集 200 拍直至完成，检查估计零偏精确收敛且无残留污染
        let mut final_bias = None;
        for step in 0..200 {
            let g = [
                true_bias[0] + rng.next_f32() * 0.002,
                true_bias[1] + rng.next_f32() * 0.002,
                true_bias[2] + rng.next_f32() * 0.002,
            ];
            let a = [
                gravity[0] + rng.next_f32() * 0.02,
                gravity[1] + rng.next_f32() * 0.02,
                gravity[2] + rng.next_f32() * 0.02,
            ];
            match cal.push_sample(g, a) {
                GyroCalStatus::Collecting { progress_pct } => {
                    assert!(step < 199);
                    assert!(progress_pct <= 99);
                }
                GyroCalStatus::Done(bias) => {
                    assert_eq!(step, 199);
                    final_bias = Some(bias);
                }
                other => panic!("unexpected status at step {}: {:?}", step, other),
            }
        }

        let est = final_bias.expect("gyro calibration must finish");
        assert!(!cal.is_active());
        for i in 0..3 {
            assert!(
                (est[i] - true_bias[i]).abs() < 0.001,
                "axis {} bias mismatch: est={} true={}",
                i,
                est[i],
                true_bias[i]
            );
        }
    }

    #[test]
    fn accel_calibrator_recovers_offset_and_scale_with_5deg_tilt() {
        let true_ofs = [0.45f64, -0.32, 0.61];
        let true_scale = [1.03f64, 0.97, 1.02];
        let g = STANDARD_GRAVITY_F64;

        // 6 个标准面，每一面均施加约 5° 的真实放置倾角误差
        let faces = [
            (AccelFace::Level, [0.0, 0.0, -g], (4.0, -3.0, 0.0)), // 5.0 deg tilt
            (AccelFace::Back, [0.0, 0.0, g], (-3.0, 4.0, 0.0)),
            (AccelFace::Left, [0.0, g, 0.0], (3.5, 0.0, 3.6)),
            (AccelFace::Right, [0.0, -g, 0.0], (-4.0, 0.0, 3.0)),
            (AccelFace::NoseDown, [-g, 0.0, 0.0], (0.0, 4.0, -3.0)),
            (AccelFace::NoseUp, [g, 0.0, 0.0], (0.0, -3.5, 3.6)),
        ];

        let mut cal = AccelCalibrator::new().with_samples_per_face(64);
        cal.start();
        let mut rng = TestRng::new(0xABCD_EF01);

        for (face, ideal_vec, (rx, ry, rz)) in faces {
            let tilted_true = rotate_xyz(ideal_vec, rx, ry, rz);
            // 前向模型：a_cal = (raw - ofs) * scale => raw = a_true / scale + ofs
            let raw_base = [
                (tilted_true[0] / true_scale[0] + true_ofs[0]) as f32,
                (tilted_true[1] / true_scale[1] + true_ofs[1]) as f32,
                (tilted_true[2] / true_scale[2] + true_ofs[2]) as f32,
            ];

            // 先注入 10 拍后再故意晃动一次，确认静止检测会重置并需要重新采满 64 拍
            for _ in 0..10 {
                assert!(!cal.capture_face_sample(face, raw_base));
            }
            assert!(!cal.capture_face_sample(face, [raw_base[0] + 2.0, raw_base[1], raw_base[2]]));

            let mut done = false;
            for s in 0..64 {
                let noisy = [
                    raw_base[0] + rng.next_f32() * 0.015,
                    raw_base[1] + rng.next_f32() * 0.015,
                    raw_base[2] + rng.next_f32() * 0.015,
                ];
                done = cal.capture_face_sample(face, noisy);
                if s < 63 {
                    assert!(!done);
                }
            }
            assert!(done, "face {:?} should finish on 64th still sample", face);
        }

        assert!(cal.all_faces_captured());
        let res = cal.solve().expect("6-face accel solve should succeed");
        assert!(
            res.rms_error_mps2 < 0.02,
            "RMS too high: {}",
            res.rms_error_mps2
        );
        for i in 0..3 {
            assert!(
                (res.offset_mps2[i] as f64 - true_ofs[i]).abs() < 0.02,
                "accel offset[{}] mismatch: est={} true={}",
                i,
                res.offset_mps2[i],
                true_ofs[i]
            );
            assert!(
                (res.scale[i] as f64 - true_scale[i]).abs() < 0.005,
                "accel scale[{}] mismatch: est={} true={}",
                i,
                res.scale[i],
                true_scale[i]
            );
        }

        // 同时验证无噪 5° 倾角 record_face_average 达到近乎机器精度
        let mut quick = AccelCalibrator::new();
        for (face, ideal_vec, (rx, ry, rz)) in faces {
            let tilted_true = rotate_xyz(ideal_vec, rx, ry, rz);
            quick.record_face_average(
                face,
                [
                    (tilted_true[0] / true_scale[0] + true_ofs[0]) as f32,
                    (tilted_true[1] / true_scale[1] + true_ofs[1]) as f32,
                    (tilted_true[2] / true_scale[2] + true_ofs[2]) as f32,
                ],
            );
        }
        let qres = quick.solve().expect("noiseless solve must succeed");
        assert!(qres.rms_error_mps2 < 1e-4);
        for i in 0..3 {
            assert!((qres.offset_mps2[i] as f64 - true_ofs[i]).abs() < 1e-4);
            assert!((qres.scale[i] as f64 - true_scale[i]).abs() < 1e-4);
        }
    }

    #[test]
    fn accel_calibrator_rejects_missing_face_and_extreme_scale() {
        let mut cal = AccelCalibrator::new();
        cal.start();
        cal.record_face_average(AccelFace::Level, [0.0, 0.0, -STANDARD_GRAVITY_MPS2]);
        assert_eq!(cal.solve(), Err(CalError::MissingFace));

        // 构造极端比例（0.5，超出 [0.75..1.25]）
        let g = STANDARD_GRAVITY_MPS2;
        cal.record_face_average(AccelFace::Level, [0.0, 0.0, -g / 0.5]);
        cal.record_face_average(AccelFace::Back, [0.0, 0.0, g / 0.5]);
        cal.record_face_average(AccelFace::Left, [0.0, g, 0.0]);
        cal.record_face_average(AccelFace::Right, [0.0, -g, 0.0]);
        cal.record_face_average(AccelFace::NoseDown, [-g, 0.0, 0.0]);
        cal.record_face_average(AccelFace::NoseUp, [g, 0.0, 0.0]);
        assert_eq!(cal.solve(), Err(CalError::ScaleOutOfRange));
    }

    #[test]
    fn mag_calibrator_recovers_hard_and_soft_iron_on_8_octant_noisy_points() {
        let true_ofs = [-180.0f64, 240.0, -110.0];
        let true_diag = [1.12f64, 0.91, 1.05];
        let true_field = 500.0f64;

        let mut cal = MagCalibrator::new();
        cal.start();
        assert!(cal.is_active());

        let mut rng = TestRng::new(0x55AA_33CC);

        // 生成 96 个 Fibonacci 球面均匀点（覆盖全部 8 卦限）+ 测量噪声（±1.2 mG）
        let golden_angle = core::f64::consts::PI * (3.0 - libm::sqrt(5.0));
        let mut accepted = 0usize;
        for i in 0..96 {
            let y = 1.0 - (2.0 * (i as f64) + 1.0) / 96.0;
            let r = libm::sqrt((1.0 - y * y).max(0.0));
            let theta = golden_angle * (i as f64);
            let ux = libm::cos(theta) * r;
            let uy = y;
            let uz = libm::sin(theta) * r;

            // raw = (true_field * u) / true_diag + true_ofs + noise
            let raw = [
                (true_field * ux / true_diag[0] + true_ofs[0]) as f32 + rng.next_f32() * 1.2,
                (true_field * uy / true_diag[1] + true_ofs[1]) as f32 + rng.next_f32() * 1.2,
                (true_field * uz / true_diag[2] + true_ofs[2]) as f32 + rng.next_f32() * 1.2,
            ];
            if cal.push_sample(raw) {
                accepted += 1;
            }
            // 验证重复原地抖动点被最小间距门控过滤
            let dup = [raw[0] + 1.0, raw[1] - 1.0, raw[2] + 0.5];
            assert!(!cal.push_sample(dup));
        }

        assert_eq!(accepted, 96);
        assert_eq!(cal.sample_count(), 96);
        assert_eq!(cal.octant_mask(), 0xFF, "all 8 octants must be covered");
        assert!(
            cal.completion_pct() >= 90,
            "expected high completion_pct, got {}",
            cal.completion_pct()
        );
        assert!(cal.completion_mask().iter().any(|&b| b != 0));

        // 1) 无参考地磁场求解：验证硬铁偏移、对角软铁比值及 fitness < 2 mG
        let res = cal.solve().expect("mag calibration must converge");
        assert!(
            res.fitness_mgauss < 2.0,
            "mag fitness too high: {} mG",
            res.fitness_mgauss
        );
        for (i, (&est, &truth)) in res.offset_mgauss.iter().zip(true_ofs.iter()).enumerate() {
            assert!(
                (est as f64 - truth).abs() < 2.0,
                "mag offset[{}] mismatch: est={} true={}",
                i,
                est,
                truth
            );
        }
        // 比例关系（无参考磁场时对角软铁相差一个全局标量因子）
        let ratio_xy_est = (res.diag[0] / res.diag[1]) as f64;
        let ratio_zy_est = (res.diag[2] / res.diag[1]) as f64;
        assert!((ratio_xy_est - true_diag[0] / true_diag[1]).abs() < 0.01);
        assert!((ratio_zy_est - true_diag[2] / true_diag[1]).abs() < 0.01);

        // 2) 带参考地磁场（500 mG）求解：精确恢复三轴绝对对角软铁 [1.12, 0.91, 1.05]
        let ref_res = cal
            .solve_with_reference_field(true_field as f32)
            .expect("mag calibration with ref field must converge");
        assert!(ref_res.fitness_mgauss < 2.0);
        for (i, (&est, &truth)) in ref_res.diag.iter().zip(true_diag.iter()).enumerate() {
            assert!(
                (est as f64 - truth).abs() < 0.01,
                "mag diag[{}] mismatch: est={} true={}",
                i,
                est,
                truth
            );
        }

        // 3) 验证补偿后的 SensorCalibrationData 对原始点重建出近似恒定球面模长
        let mut sdata = SensorCalibrationData::default();
        sdata.apply_mag_result(ref_res);
        let probe_raw = [
            (true_field / true_diag[0] + true_ofs[0]) as f32,
            true_ofs[1] as f32,
            true_ofs[2] as f32,
        ];
        let cal_probe = sdata.apply_mag_mgauss(probe_raw);
        let probe_norm = libm::sqrtf(
            cal_probe[0] * cal_probe[0] + cal_probe[1] * cal_probe[1] + cal_probe[2] * cal_probe[2],
        );
        assert!((probe_norm - true_field as f32).abs() < 3.0);
    }

    #[test]
    fn mag_calibrator_rejects_under_covered_samples() {
        let mut cal = MagCalibrator::new();
        cal.start();
        // 仅在单一卦限喂入点
        for i in 0..10 {
            let v = 100.0 + (i as f32) * 45.0;
            cal.push_sample([v, v, v]);
        }
        assert_eq!(cal.solve(), Err(CalError::InsufficientSamples));
    }
}
