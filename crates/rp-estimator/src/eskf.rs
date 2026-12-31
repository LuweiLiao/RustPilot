//! 纯 `no_std` 零堆分配 15 态误差状态卡尔曼滤波器（ESKF）与延迟观测环。
//!
//! 状态向量定义（核心 15 态误差状态 $\delta\mathbf{x} \in \mathbb{R}^{15}$）：
//! - `0..3`：$\delta\boldsymbol{\theta}$ — 机体 FRD 局部右扰动姿态误差（$R_{\text{true}} = R \exp([\delta\boldsymbol{\theta}]_\times)$）
//! - `3..6`：$\delta\mathbf{v}$ — 导航 NED 速度误差（m/s）
//! - `6..9`：$\delta\mathbf{p}$ — 导航 NED 位置误差（m，`alt_m = -p_z`）
//! - `9..12`：$\delta\mathbf{b}_g$ — 机体陀螺仪零偏误差（rad/s）
//! - `12..15`：$\delta\mathbf{b}_a$ — 机体加速度计零偏误差（m/s²）
//!
//! 附加辅助状态：
//! - 独立磁偏角 `mag_declination_rad`、地磁水平参考场 `mag_earth_ned_ut` 与磁场模长 EMA（磁干扰检测）
//! - 独立气压高度偏置 `baro_alt_offset_m`（GNSS 在线时慢速跟踪气压零点漂移）
//! - 固定容量延迟观测环 `DelayBuffer<N>`（零堆分配，为延迟传感器观测预留状态回溯能力）
//!
//! 数值稳定性保障：
//! - 协方差矩阵 `P` 采用定长数组 `[f32; 225]`，所有观测更新均采用 $O(N^2)$ **Joseph 稳定型更新**
//! - 每步显式强制对称化、对角线上下界保护与 Cauchy-Schwarz 非对角线限幅
//! - 全传感器通道均配备马氏距离新息门限（Innovation Gate）与连续拒收恢复策略

use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_math::{
    clamp_f32, wrap_pi, BodyFrd, EulerRpy, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed,
};

use crate::{LaneHealth, StateEstimator};

/// 核心误差状态维度：δθ(3) + δv(3) + δp(3) + δbg(3) + δba(3) = 15
pub const STATE_DIM: usize = 15;
pub const COV_LEN: usize = STATE_DIM * STATE_DIM;

pub const IDX_THETA: usize = 0;
pub const IDX_VEL: usize = 3;
pub const IDX_POS: usize = 6;
pub const IDX_BG: usize = 9;
pub const IDX_BA: usize = 12;

/// 标准重力加速度（m/s²）
pub const GRAVITY_MSS: f32 = 9.80665;

/// 默认延迟观测环深度（50 Hz 存盘时覆盖 640 ms 历史状态）
pub const DEFAULT_DELAY_SLOTS: usize = 32;

// ============================================================================
// 延迟观测环缓冲区（零堆分配）
// ============================================================================

/// 单帧带时间戳的名义状态历史快照（供 GNSS/气压/光流等延迟观测量回溯）
#[derive(Copy, Clone, Debug, Default)]
pub struct DelayedStateSnapshot {
    pub timestamp: TimestampUs,
    pub att_b2n: Quat<BodyFrd, WorldNed>,
    pub vel_ned: Vec3<WorldNed, Mps>,
    pub pos_ned: Vec3<WorldNed, Meters>,
    pub gyro_bias: Vec3<BodyFrd, RadPerSec>,
    pub accel_bias: Vec3<BodyFrd, Mps2>,
}

/// 固定容量零堆分配延迟观测状态环形缓冲区
#[derive(Clone, Debug)]
pub struct DelayBuffer<const N: usize> {
    slots: [DelayedStateSnapshot; N],
    write_idx: usize,
    len: usize,
}

impl<const N: usize> DelayBuffer<N> {
    pub fn new() -> Self {
        Self {
            slots: [DelayedStateSnapshot::default(); N],
            write_idx: 0,
            len: 0,
        }
    }

    pub fn clear(&mut self) {
        self.write_idx = 0;
        self.len = 0;
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// 写入最新状态快照；环满时自动覆写最旧槽位
    pub fn push(&mut self, snap: DelayedStateSnapshot) {
        if N == 0 {
            return;
        }
        self.slots[self.write_idx] = snap;
        self.write_idx = (self.write_idx + 1) % N;
        if self.len < N {
            self.len += 1;
        }
    }

    /// 返回最新一帧状态快照
    pub fn latest(&self) -> Option<DelayedStateSnapshot> {
        if self.len == 0 || N == 0 {
            return None;
        }
        let idx = (self.write_idx + N - 1) % N;
        Some(self.slots[idx])
    }

    /// 查找时间戳最接近 `target_time` 的历史状态快照（用于延迟补偿新息计算）
    pub fn find_closest(&self, target_time: TimestampUs) -> Option<DelayedStateSnapshot> {
        if self.len == 0 || N == 0 {
            return None;
        }
        let mut best_idx = 0usize;
        let mut best_diff = u64::MAX;
        let start = if self.len == N { self.write_idx } else { 0 };
        for offset in 0..self.len {
            let idx = (start + offset) % N;
            let diff = self.slots[idx]
                .timestamp
                .as_u64()
                .abs_diff(target_time.as_u64());
            if diff < best_diff {
                best_diff = diff;
                best_idx = idx;
            }
        }
        Some(self.slots[best_idx])
    }
}

impl<const N: usize> Default for DelayBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// ESKF 配置与融合状态返回码
// ============================================================================

/// 单次观测融合的门限检验结果
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum FusionStatus {
    /// 通过新息门限并完成 Joseph 协方差更新（附归一化新息平方 NIS）
    Accepted { nis: f32 },
    /// 观测输入包含非有限值、非法方差或退化几何，已忽略
    RejectedInvalid,
    /// 超出马氏距离新息门限，已拒绝野值污染
    RejectedInnovation { nis: f32 },
    /// 磁场强度异常或水平分量退化，判定为外部磁干扰并拒绝
    RejectedMagneticDisturbance { field_norm_ut: f32 },
}

impl FusionStatus {
    #[inline]
    pub const fn is_accepted(self) -> bool {
        matches!(self, Self::Accepted { .. })
    }
}

/// 15 态 ESKF 噪声模型、新息门限与初始不确定度参数
#[derive(Copy, Clone, Debug)]
pub struct EskfConfig {
    /// 陀螺仪白噪声密度（rad/s / √Hz）
    pub gyro_noise_rad_s: f32,
    /// 加速度计白噪声密度（m/s² / √Hz）
    pub accel_noise_mps2: f32,
    /// 陀螺零偏随机游走密度（rad/s² / √Hz）
    pub gyro_bias_rw: f32,
    /// 加计零偏随机游走密度（m/s³ / √Hz）
    pub accel_bias_rw: f32,
    /// 位置过程噪声底噪（m / √Hz）
    pub pos_process_noise: f32,

    /// 无 GNSS 速度辅助时，启用准静态重力倾角辅助（使大初始姿态角快速收敛并防止姿态漂移）
    pub enable_gravity_aiding: bool,
    /// 重力观测连续噪声强度（(m/s²)²·s，离散化为 `gravity_r_per_sec / dt` 以实现采样率无关收敛）
    pub gravity_r_per_sec: f32,
    /// 准静态重力辅助允许的比力模长偏离窗口 `|‖a‖ - g|`（m/s²）
    pub gravity_accel_tol_mps2: f32,
    /// 重力观测马氏门限（σ 倍数）
    pub gravity_gate_sigma: f32,

    /// 气压高度新息门限（σ 倍数）
    pub baro_gate_sigma: f32,
    /// 磁罗盘航向新息门限（σ 倍数）
    pub mag_gate_sigma: f32,
    /// GNSS 位置新息门限（σ 倍数）
    pub gnss_pos_gate_sigma: f32,
    /// GNSS 速度新息门限（σ 倍数）
    pub gnss_vel_gate_sigma: f32,

    /// 合法地磁场模长范围与突发干扰相对偏差门限（μT）
    pub mag_norm_min_ut: f32,
    pub mag_norm_max_ut: f32,
    pub mag_norm_rel_tol: f32,

    /// 气压/GNSS 连续一致拒收后触发协方差膨胀重锁定的拍数（区分单帧野值与真实阶跃）
    pub max_consecutive_baro_rejects: u8,
    pub max_consecutive_gnss_rejects: u8,
    /// GNSS 在线时气压高度偏置慢跟踪时间常数（秒）
    pub baro_bias_tau_s: f32,

    /// 初始协方差标准差
    pub init_att_std_rad: f32,
    pub init_vel_std_mps: f32,
    pub init_pos_std_m: f32,
    pub init_gyro_bias_std: f32,
    pub init_accel_bias_std: f32,

    /// 延迟环记录周期（微秒，默认 20_000 us = 50 Hz）
    pub delay_snapshot_period_us: u64,
}

impl Default for EskfConfig {
    fn default() -> Self {
        Self {
            gyro_noise_rad_s: 0.015,
            accel_noise_mps2: 0.25,
            gyro_bias_rw: 0.001,
            accel_bias_rw: 0.02,
            pos_process_noise: 0.01,
            enable_gravity_aiding: true,
            gravity_r_per_sec: 0.08,
            gravity_accel_tol_mps2: 1.2,
            gravity_gate_sigma: 6.0,
            baro_gate_sigma: 5.0,
            mag_gate_sigma: 4.0,
            gnss_pos_gate_sigma: 5.0,
            gnss_vel_gate_sigma: 5.0,
            mag_norm_min_ut: 10.0,
            mag_norm_max_ut: 120.0,
            mag_norm_rel_tol: 0.35,
            max_consecutive_baro_rejects: 8,
            max_consecutive_gnss_rejects: 8,
            baro_bias_tau_s: 20.0,
            init_att_std_rad: 0.60,
            init_vel_std_mps: 2.0,
            init_pos_std_m: 5.0,
            init_gyro_bias_std: 0.05,
            init_accel_bias_std: 0.30,
            delay_snapshot_period_us: 20_000,
        }
    }
}

/// 融合统计计数器（便于飞行诊断与回放基准报告）
#[derive(Copy, Clone, Debug, Default)]
pub struct EskfFusionStats {
    pub imu_predict_count: u32,
    pub baro_accepted: u32,
    pub baro_rejected: u32,
    pub mag_accepted: u32,
    pub mag_rejected: u32,
    pub gnss_accepted: u32,
    pub gnss_rejected: u32,
}

// ============================================================================
// 核心 15 态 ESKF 实现
// ============================================================================

/// 纯 `no_std` 零堆分配 15 态误差状态卡尔曼滤波器核心
#[derive(Clone, Debug)]
pub struct EskfCore {
    config: EskfConfig,

    // 名义状态
    timestamp: TimestampUs,
    att_b2n: Quat<BodyFrd, WorldNed>,
    vel_ned: Vec3<WorldNed, Mps>,
    pos_ned: Vec3<WorldNed, Meters>,
    gyro_bias: Vec3<BodyFrd, RadPerSec>,
    accel_bias: Vec3<BodyFrd, Mps2>,
    last_gyro_corr: Vec3<BodyFrd, RadPerSec>,

    // 15×15 对称协方差矩阵（行主序）
    p: [f32; COV_LEN],

    // 独立气压偏置状态
    baro_alt_offset_m: f32,
    baro_initialized: bool,
    last_baro_alt_m: f32,
    baro_reject_streak: u8,
    baro_pending_alt_m: f32,

    // 独立地磁偏角与水平磁场状态
    mag_declination_rad: f32,
    mag_earth_ned_ut: [f32; 3],
    mag_norm_ema_ut: f32,
    mag_initialized: bool,

    // GNSS 辅助活跃状态
    gnss_active: bool,
    gnss_last_fuse_us: TimestampUs,
    gnss_reject_streak: u8,

    // 延迟状态回溯环
    delay_buf: DelayBuffer<DEFAULT_DELAY_SLOTS>,
    last_snapshot_us: TimestampUs,

    // 通道健康度与统计
    lane: LaneHealth,
    stats: EskfFusionStats,
}

impl EskfCore {
    pub fn new(config: EskfConfig) -> Self {
        let mut core = Self {
            config,
            timestamp: TimestampUs(0),
            att_b2n: Quat::identity(),
            vel_ned: Vec3::zero(),
            pos_ned: Vec3::zero(),
            gyro_bias: Vec3::zero(),
            accel_bias: Vec3::zero(),
            last_gyro_corr: Vec3::zero(),
            p: [0.0; COV_LEN],
            baro_alt_offset_m: 0.0,
            baro_initialized: false,
            last_baro_alt_m: 0.0,
            baro_reject_streak: 0,
            baro_pending_alt_m: 0.0,
            mag_declination_rad: 0.0,
            mag_earth_ned_ut: [25.0, 0.0, 40.0],
            mag_norm_ema_ut: 0.0,
            mag_initialized: false,
            gnss_active: false,
            gnss_last_fuse_us: TimestampUs(0),
            gnss_reject_streak: 0,
            delay_buf: DelayBuffer::new(),
            last_snapshot_us: TimestampUs(0),
            lane: LaneHealth {
                lane_id: 0,
                innovation_ratio: 0.0,
                accel_clipped_count: 0,
                healthy: true,
            },
            stats: EskfFusionStats::default(),
        };
        core.init_covariance();
        core
    }

    pub fn reset(&mut self) {
        let cfg = self.config;
        let lane_id = self.lane.lane_id;
        *self = Self::new(cfg);
        self.lane.lane_id = lane_id;
    }

    pub fn set_lane_id(&mut self, lane_id: u8) {
        self.lane.lane_id = lane_id;
    }

    pub fn set_initial_euler(&mut self, rpy: EulerRpy) {
        self.att_b2n = Quat::from_euler(rpy);
    }

    pub fn set_initial_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
    ) {
        self.pos_ned = pos_ned;
        self.vel_ned = vel_ned;
    }

    /// 设定地面气压基准偏置（例如起飞前将地面气压高度标定为 0 m）
    pub fn set_baro_alt_offset(&mut self, offset_m: f32) {
        if offset_m.is_finite() {
            self.baro_alt_offset_m = offset_m;
        }
    }

    pub fn baro_alt_offset_m(&self) -> f32 {
        self.baro_alt_offset_m
    }

    pub fn mag_declination_rad(&self) -> f32 {
        self.mag_declination_rad
    }

    pub fn mag_earth_ned_ut(&self) -> [f32; 3] {
        self.mag_earth_ned_ut
    }

    pub fn attitude(&self) -> Quat<BodyFrd, WorldNed> {
        self.att_b2n
    }

    pub fn euler(&self) -> EulerRpy {
        self.att_b2n.to_euler()
    }

    pub fn velocity_ned(&self) -> Vec3<WorldNed, Mps> {
        self.vel_ned
    }

    pub fn position_ned(&self) -> Vec3<WorldNed, Meters> {
        self.pos_ned
    }

    /// 导航高度（向上为正，等于 `-pos_ned.z()`）
    #[inline]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned.z()
    }

    pub fn gyro_bias(&self) -> Vec3<BodyFrd, RadPerSec> {
        self.gyro_bias
    }

    pub fn accel_bias(&self) -> Vec3<BodyFrd, Mps2> {
        self.accel_bias
    }

    pub fn covariance(&self) -> &[f32; COV_LEN] {
        &self.p
    }

    /// 返回真实的气压、GNSS、磁力计状态，供飞行状态报告使用。
    pub const fn baro_initialized(&self) -> bool {
        self.baro_initialized
    }

    pub const fn gnss_active(&self) -> bool {
        self.gnss_active
    }

    pub const fn mag_initialized(&self) -> bool {
        self.mag_initialized
    }

    /// 返回由协方差对角线归一化得到的速度、水平位置、垂直位置、航向和地形比值。
    pub fn ekf_variances(&self) -> [f32; 5] {
        let d = self.covariance_diag();
        let vel = (d[IDX_VEL] + d[IDX_VEL + 1] + d[IDX_VEL + 2]) / 3.0;
        let pos_h = (d[IDX_POS] + d[IDX_POS + 1]) / 2.0;
        let pos_v = d[IDX_POS + 2];
        let compass = d[IDX_THETA + 2];
        let pos_norm = self.config.init_pos_std_m * self.config.init_pos_std_m;
        [
            vel / (self.config.init_vel_std_mps * self.config.init_vel_std_mps),
            pos_h / pos_norm,
            pos_v / pos_norm,
            compass / (self.config.init_att_std_rad * self.config.init_att_std_rad),
            pos_v / pos_norm,
        ]
    }

    pub fn covariance_diag(&self) -> [f32; STATE_DIM] {
        let mut d = [0.0f32; STATE_DIM];
        for (i, slot) in d.iter_mut().enumerate() {
            *slot = self.p[i * STATE_DIM + i];
        }
        d
    }

    pub fn stats(&self) -> EskfFusionStats {
        self.stats
    }

    pub fn delay_buffer(&self) -> &DelayBuffer<DEFAULT_DELAY_SLOTS> {
        &self.delay_buf
    }

    /// 按观测时间戳查询延迟环中最接近的历史名义状态
    pub fn lookup_delayed_state(&self, sample_time: TimestampUs) -> Option<DelayedStateSnapshot> {
        self.delay_buf.find_closest(sample_time)
    }

    /// 导出统一 `VehicleState` 快照
    pub fn vehicle_state(&self) -> VehicleState {
        VehicleState {
            timestamp: self.timestamp,
            att_b2n: self.att_b2n,
            gyro_body: self.last_gyro_corr,
            pos_ned: self.pos_ned,
            vel_ned: self.vel_ned,
            airspeed_mps: None,
            active_ekf_lane: self.lane.lane_id,
            attitude_healthy: self.lane.healthy,
            position_healthy: self.gnss_active && self.lane.healthy,
        }
    }

    fn init_covariance(&mut self) {
        self.p.fill(0.0);
        let s_th = self.config.init_att_std_rad * self.config.init_att_std_rad;
        let s_v = self.config.init_vel_std_mps * self.config.init_vel_std_mps;
        let s_p = self.config.init_pos_std_m * self.config.init_pos_std_m;
        let s_bg = self.config.init_gyro_bias_std * self.config.init_gyro_bias_std;
        let s_ba = self.config.init_accel_bias_std * self.config.init_accel_bias_std;

        for i in 0..3 {
            self.p[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + i)] = s_th;
            self.p[(IDX_VEL + i) * STATE_DIM + (IDX_VEL + i)] = s_v;
            self.p[(IDX_POS + i) * STATE_DIM + (IDX_POS + i)] = s_p;
            self.p[(IDX_BG + i) * STATE_DIM + (IDX_BG + i)] = s_bg;
            self.p[(IDX_BA + i) * STATE_DIM + (IDX_BA + i)] = s_ba;
        }
    }

    // ========================================================================
    // 1. IMU 惯导递推与误差协方差传播
    // ========================================================================

    /// 捷联惯导预测步：四元数/速度/位置递推 + 15×15 误差状态转移矩阵 $F$ 与过程噪声 $Q$ 传播
    pub fn predict_imu(
        &mut self,
        dt_s: f32,
        gyro_frd: Vec3<BodyFrd, RadPerSec>,
        accel_frd: Vec3<BodyFrd, Mps2>,
    ) {
        let dt_us = if dt_s.is_finite() && dt_s > 0.0 {
            (dt_s * 1e6) as u64
        } else {
            0
        };
        let next_ts = TimestampUs(self.timestamp.as_u64().saturating_add(dt_us));
        self.predict_imu_at(next_ts, dt_s, gyro_frd, accel_frd);
    }

    /// 带显式硬件采样时间戳的 IMU 惯导预测步（同步维护延迟观测环）
    pub fn predict_imu_at(
        &mut self,
        timestamp: TimestampUs,
        dt_s: f32,
        gyro_frd: Vec3<BodyFrd, RadPerSec>,
        accel_frd: Vec3<BodyFrd, Mps2>,
    ) {
        if !dt_s.is_finite()
            || dt_s <= 0.0
            || dt_s > 0.5
            || !gyro_frd.is_finite()
            || !accel_frd.is_finite()
        {
            return;
        }

        self.timestamp = timestamp;
        self.stats.imu_predict_count = self.stats.imu_predict_count.saturating_add(1);

        // 若超过 2 秒未收到 GNSS 融合，自动退出 GNSS 活跃态
        if self.gnss_active && timestamp.saturating_sub(self.gnss_last_fuse_us) > 2_000_000 {
            self.gnss_active = false;
        }

        // 1. 扣除零偏后的机体角速率与比力
        let omega = gyro_frd - self.gyro_bias;
        let accel = accel_frd - self.accel_bias;
        self.last_gyro_corr = omega;

        // 2. 当前旋转矩阵 R = R_{b->n}
        let r = quat_to_dcm(&self.att_b2n);

        // 3. 名义状态递推（中点姿态近似 / 梯形积分）
        let att_next = self.att_b2n.integrate_body_rate(omega, dt_s);
        let a_ned_raw = mat3_mul_vec3(&r, accel.raw);
        let acc_ned = [a_ned_raw[0], a_ned_raw[1], a_ned_raw[2] + GRAVITY_MSS];

        let half_dt2 = 0.5 * dt_s * dt_s;
        self.pos_ned = Vec3::new(
            clamp_f32(
                self.pos_ned.x() + self.vel_ned.x() * dt_s + acc_ned[0] * half_dt2,
                -1e5,
                1e5,
            ),
            clamp_f32(
                self.pos_ned.y() + self.vel_ned.y() * dt_s + acc_ned[1] * half_dt2,
                -1e5,
                1e5,
            ),
            clamp_f32(
                self.pos_ned.z() + self.vel_ned.z() * dt_s + acc_ned[2] * half_dt2,
                -1e5,
                1e5,
            ),
        );
        self.vel_ned = Vec3::new(
            clamp_f32(self.vel_ned.x() + acc_ned[0] * dt_s, -500.0, 500.0),
            clamp_f32(self.vel_ned.y() + acc_ned[1] * dt_s, -500.0, 500.0),
            clamp_f32(self.vel_ned.z() + acc_ned[2] * dt_s, -500.0, 500.0),
        );
        self.att_b2n = att_next;

        // 4. 构造离散误差状态转移矩阵 F 的稀疏非零 3×3 块并计算 P <- F P F^T + Q_d（对称上三角稀疏求解）
        self.propagate_covariance(&r, omega.raw, accel.raw, dt_s);

        // 5. 准静态重力倾角辅助（仅在无 GNSS 速度辅助且比力接近 1g 时启用）
        if self.config.enable_gravity_aiding && !self.gnss_active {
            self.fuse_gravity_internal(accel_frd, dt_s);
        }

        // 统一在预测+重力辅助末尾执行单次协方差对称化与正定界保护（省去 3 次冗余 sqrtf 扫描）
        self.enforce_covariance_bounds();

        // 6. 按设定周期向延迟观测环写入状态快照
        if self.delay_buf.is_empty()
            || timestamp.saturating_sub(self.last_snapshot_us)
                >= self.config.delay_snapshot_period_us
        {
            self.last_snapshot_us = timestamp;
            self.delay_buf.push(DelayedStateSnapshot {
                timestamp,
                att_b2n: self.att_b2n,
                vel_ned: self.vel_ned,
                pos_ned: self.pos_ned,
                gyro_bias: self.gyro_bias,
                accel_bias: self.accel_bias,
            });
        }

        self.lane.healthy = self.is_state_finite();
    }

    /// 稀疏对称块结构计算 `P <- F P F^T + Q_d`：
    /// - Step A 仅计算非恒等的前 9 行（`theta`/`vel`/`pos`），`bg`/`ba` 6 行零拷贝直读；
    /// - Step B 仅计算 15×15 上三角（120 项而非 225 项）并对称镜像，右下 6×6 零乘法直传。
    fn propagate_covariance(
        &mut self,
        r: &[[f32; 3]; 3],
        omega: [f32; 3],
        accel: [f32; 3],
        dt: f32,
    ) {
        // F_{00} = Exp(-[omega * dt]_x) 罗德里格斯旋转块
        let f00 = exp_so3([-omega[0] * dt, -omega[1] * dt, -omega[2] * dt]);
        // F_{10} = -R * [accel]_x * dt
        let a_skew = skew3(accel);
        let r_askew = mat3_mul(r, &a_skew);
        let mut f10 = [[0.0f32; 3]; 3];
        let mut f20 = [[0.0f32; 3]; 3];
        let mut f14 = [[0.0f32; 3]; 3];
        let mut f24 = [[0.0f32; 3]; 3];
        let half_dt2 = 0.5 * dt * dt;
        for i in 0..3 {
            for j in 0..3 {
                f10[i][j] = -r_askew[i][j] * dt;
                f20[i][j] = -r_askew[i][j] * half_dt2;
                f14[i][j] = -r[i][j] * dt;
                f24[i][j] = -r[i][j] * half_dt2;
            }
        }

        // Step A: tmp9 = (F * P)[0..9, 0..15]（仅算前 9 行，后 6 行恒等于 self.p[9..15, :]）
        let mut tmp9 = [[0.0f32; STATE_DIM]; 9];
        #[allow(clippy::needless_range_loop)]
        for col in 0..STATE_DIM {
            let p_th0 = self.p[col];
            let p_th1 = self.p[STATE_DIM + col];
            let p_th2 = self.p[2 * STATE_DIM + col];
            let p_ba0 = self.p[IDX_BA * STATE_DIM + col];
            let p_ba1 = self.p[(IDX_BA + 1) * STATE_DIM + col];
            let p_ba2 = self.p[(IDX_BA + 2) * STATE_DIM + col];

            for i in 0..3 {
                // 块行 0 (theta): F00 * P[0..3, col] - dt * P[9..12, col]
                tmp9[IDX_THETA + i][col] =
                    f00[i][0] * p_th0 + f00[i][1] * p_th1 + f00[i][2] * p_th2
                        - dt * self.p[(IDX_BG + i) * STATE_DIM + col];

                // 块行 1 (vel): F10 * P[0..3, col] + P[3..6, col] + F14 * P[12..15, col]
                let p_vi = self.p[(IDX_VEL + i) * STATE_DIM + col];
                tmp9[IDX_VEL + i][col] = p_vi
                    + f10[i][0] * p_th0
                    + f10[i][1] * p_th1
                    + f10[i][2] * p_th2
                    + f14[i][0] * p_ba0
                    + f14[i][1] * p_ba1
                    + f14[i][2] * p_ba2;

                // 块行 2 (pos): F20 * P[0..3, col] + dt * P[3..6, col] + P[6..9, col] + F24 * P[12..15, col]
                tmp9[IDX_POS + i][col] = dt * p_vi
                    + self.p[(IDX_POS + i) * STATE_DIM + col]
                    + f20[i][0] * p_th0
                    + f20[i][1] * p_th1
                    + f20[i][2] * p_th2
                    + f24[i][0] * p_ba0
                    + f24[i][1] * p_ba1
                    + f24[i][2] * p_ba2;
            }
        }

        // Step B: 仅计算对称上三角 P_next = tmp * F^T（row <= col）并镜像填充下三角
        let mut p_next = [0.0f32; COV_LEN];

        // B1: 前 9 行（row in 0..9）覆盖所有列 col >= row
        for (row, t_row) in tmp9.iter().enumerate() {
            let r_off = row * STATE_DIM;
            let t_th0 = t_row[0];
            let t_th1 = t_row[1];
            let t_th2 = t_row[2];
            let t_ba0 = t_row[IDX_BA];
            let t_ba1 = t_row[IDX_BA + 1];
            let t_ba2 = t_row[IDX_BA + 2];

            // 块列 0 (theta, col = 0..3)
            if row < 3 {
                for j in row..3 {
                    let v = t_th0 * f00[j][0] + t_th1 * f00[j][1] + t_th2 * f00[j][2]
                        - dt * t_row[IDX_BG + j];
                    p_next[r_off + j] = v;
                    p_next[j * STATE_DIM + row] = v;
                }
            }
            // 块列 1 (vel, col = 3..6)
            if row < 6 {
                let j_start = row.saturating_sub(IDX_VEL);
                for j in j_start..3 {
                    let col = IDX_VEL + j;
                    let v = t_row[col]
                        + t_th0 * f10[j][0]
                        + t_th1 * f10[j][1]
                        + t_th2 * f10[j][2]
                        + t_ba0 * f14[j][0]
                        + t_ba1 * f14[j][1]
                        + t_ba2 * f14[j][2];
                    p_next[r_off + col] = v;
                    p_next[col * STATE_DIM + row] = v;
                }
            }
            // 块列 2 (pos, col = 6..9)
            let j_start = row.saturating_sub(IDX_POS);
            for j in j_start..3 {
                let col = IDX_POS + j;
                let v = dt * t_row[IDX_VEL + j]
                    + t_row[col]
                    + t_th0 * f20[j][0]
                    + t_th1 * f20[j][1]
                    + t_th2 * f20[j][2]
                    + t_ba0 * f24[j][0]
                    + t_ba1 * f24[j][1]
                    + t_ba2 * f24[j][2];
                p_next[r_off + col] = v;
                p_next[col * STATE_DIM + row] = v;
            }
            // 块列 3 (bg) 与块列 4 (ba)：F^T 为恒等阵，直接拷贝并镜像到下三角
            for col in IDX_BG..STATE_DIM {
                let v = t_row[col];
                p_next[r_off + col] = v;
                p_next[col * STATE_DIM + row] = v;
            }
        }

        // B2: 右下 6×6 块（bg/ba 互协方差）：F_bg/ba 为单位阵，直接零乘法拷贝上三角并镜像
        for row in IDX_BG..STATE_DIM {
            let r_off = row * STATE_DIM;
            for col in row..STATE_DIM {
                let v = self.p[r_off + col];
                p_next[r_off + col] = v;
                p_next[col * STATE_DIM + row] = v;
            }
        }

        // Step C: 加入离散过程噪声 Q_d（各向同性噪声旋转后仍为对角阵）
        let q_th = self.config.gyro_noise_rad_s * self.config.gyro_noise_rad_s * dt;
        let q_v = self.config.accel_noise_mps2 * self.config.accel_noise_mps2 * dt;
        let q_p = (1.0 / 3.0) * q_v * dt * dt
            + self.config.pos_process_noise * self.config.pos_process_noise * dt;
        let q_bg = self.config.gyro_bias_rw * self.config.gyro_bias_rw * dt;
        let q_ba = self.config.accel_bias_rw * self.config.accel_bias_rw * dt;

        for i in 0..3 {
            p_next[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + i)] += q_th;
            p_next[(IDX_VEL + i) * STATE_DIM + (IDX_VEL + i)] += q_v;
            p_next[(IDX_POS + i) * STATE_DIM + (IDX_POS + i)] += q_p;
            p_next[(IDX_BG + i) * STATE_DIM + (IDX_BG + i)] += q_bg;
            p_next[(IDX_BA + i) * STATE_DIM + (IDX_BA + i)] += q_ba;
        }

        self.p = p_next;
    }

    /// 准静态重力矢量倾角辅助观测：`h(x) = R^T * [0, 0, -g]^T`，`H_theta = [g_b]_x`
    fn fuse_gravity_internal(&mut self, accel_frd: Vec3<BodyFrd, Mps2>, dt_s: f32) {
        let a_corr = accel_frd - self.accel_bias;
        let anorm = a_corr.norm();
        let dev = libm::fabsf(anorm - GRAVITY_MSS);
        if dev > self.config.gravity_accel_tol_mps2 {
            return;
        }

        // 高角速率下的水平比力通常来自转弯或持续加速，不能当作重力方向。
        let gyro_norm = self.last_gyro_corr.norm();
        let gyro_norm_sq = gyro_norm * gyro_norm;
        let horizontal_specific_force_sq = a_corr.x() * a_corr.x() + a_corr.y() * a_corr.y();
        if gyro_norm_sq > 0.25 && horizontal_specific_force_sq > 1.0 {
            return;
        }

        // 采样率无关有效方差，并同时按比力偏差和角速率显著增大观测噪声。
        let r_base = self.config.gravity_r_per_sec / dt_s.max(1e-4);
        let r_var = r_base + 25.0 * dev * dev + 15.0 * gyro_norm_sq;
        let gate_sq = self.config.gravity_gate_sigma * self.config.gravity_gate_sigma;

        // 预测机体比力 g_b = R^T * [0, 0, -g]^T
        let expected_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, -GRAVITY_MSS);
        let g_b = self.att_b2n.inverse().transform(expected_ned).raw;
        let skew_gb = skew3(g_b);

        for axis in 0..3 {
            let y = a_corr.raw[axis] - g_b[axis];
            let nz = [
                (IDX_THETA, skew_gb[axis][0]),
                (IDX_THETA + 1, skew_gb[axis][1]),
                (IDX_THETA + 2, skew_gb[axis][2]),
            ];
            // 推迟到 predict_imu_at 末尾统一做单次协方差界限保护
            let _ = self.scalar_joseph_update_sparse(&nz, y, r_var, gate_sq, false);
        }
    }

    // ========================================================================
    // 2. 气压高度融合（带新息门限检验与连续阶跃自恢复）
    // ========================================================================

    /// 融合气压计相对/绝对高度观测（`alt_m` 向上为正，`r_var` 单位 m²）。
    ///
    /// 自动通过交叉协方差同步更新垂直位置 `p_z`、垂直速度 `v_z` 与加计 Z 轴零偏 `ba_z`。
    pub fn fuse_baro(&mut self, alt_m: f32, r_var: f32) -> FusionStatus {
        if !alt_m.is_finite() || !r_var.is_finite() || r_var <= 1e-6 {
            self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }

        // 观测方程：z = -p_z + baro_alt_offset_m  =>  H[IDX_POS + 2] = -1.0
        let h_nz = [(IDX_POS + 2, -1.0f32)];

        // 若 GNSS 正在活跃融合，慢速跟踪气压与 GNSS 的零点漂移，避免两者拉锯
        if self.gnss_active && self.baro_initialized {
            let target_offset = alt_m - (-self.pos_ned.z());
            let alpha = clamp_f32(0.02 / self.config.baro_bias_tau_s.max(1.0), 0.0005, 0.05);
            self.baro_alt_offset_m += alpha * (target_offset - self.baro_alt_offset_m);
        }

        let predicted_alt = -self.pos_ned.z() + self.baro_alt_offset_m;
        let y = alt_m - predicted_alt;
        let gate_sq = self.config.baro_gate_sigma * self.config.baro_gate_sigma;

        // 首帧直接宽门限对齐，防止初始高度大偏置被门限锁死
        let eff_gate_sq = if !self.baro_initialized { 1e6 } else { gate_sq };

        let status = self.scalar_joseph_update_sparse(&h_nz, y, r_var, eff_gate_sq, true);
        match status {
            FusionStatus::Accepted { nis } => {
                self.baro_initialized = true;
                self.last_baro_alt_m = alt_m;
                self.baro_reject_streak = 0;
                self.stats.baro_accepted = self.stats.baro_accepted.saturating_add(1);
                self.lane.innovation_ratio = clamp_f32(libm::sqrtf(nis.max(0.0)), 0.0, 10.0);
                status
            }
            FusionStatus::RejectedInnovation { .. } => {
                self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
                // 检查连续拒收读数是否彼此自洽（真实高度阶跃而非随机野值）
                if self.baro_reject_streak == 0
                    || libm::fabsf(alt_m - self.baro_pending_alt_m) < 3.0
                {
                    self.baro_reject_streak = self.baro_reject_streak.saturating_add(1);
                    self.baro_pending_alt_m = alt_m;
                } else {
                    self.baro_reject_streak = 1;
                    self.baro_pending_alt_m = alt_m;
                }

                // 连续一致新息超过阈值时，适度膨胀垂直位置/速度协方差以平滑重锁定
                if self.baro_reject_streak >= self.config.max_consecutive_baro_rejects {
                    let dz = alt_m - (-self.pos_ned.z() + self.baro_alt_offset_m);
                    let inflate = (dz * dz).clamp(25.0, 2500.0);
                    let pz_idx = (IDX_POS + 2) * STATE_DIM + (IDX_POS + 2);
                    let vz_idx = (IDX_VEL + 2) * STATE_DIM + (IDX_VEL + 2);
                    self.p[pz_idx] = self.p[pz_idx].max(inflate);
                    self.p[vz_idx] = self.p[vz_idx].max(9.0);
                    self.baro_reject_streak = 0;
                    let retry =
                        self.scalar_joseph_update_sparse(&h_nz, y, r_var, gate_sq * 4.0, true);
                    if retry.is_accepted() {
                        self.baro_initialized = true;
                        self.last_baro_alt_m = alt_m;
                        self.stats.baro_accepted = self.stats.baro_accepted.saturating_add(1);
                    }
                    return retry;
                }
                status
            }
            _ => {
                self.stats.baro_rejected = self.stats.baro_rejected.saturating_add(1);
                status
            }
        }
    }

    // ========================================================================
    // 3. 三轴磁罗盘航向融合（防磁干扰门限 + 倾角解耦）
    // ========================================================================

    /// 融合机体 FRD 三轴磁罗盘测量（`mag_body_ut` 单位 μT，`declination_rad` 东偏为正，`r_var` 航向方差 rad²）。
    ///
    /// 采用水平投影航向观测与 NED 垂直轴雅可比 $H_\theta = [R_{20}, R_{21}, R_{22}]$，
    /// 在任意滚转/俯仰角下仅修正航向与陀螺 Z 零偏，绝不因磁倾角异常污染滚转/俯仰姿态。
    pub fn fuse_mag(
        &mut self,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        r_var: f32,
    ) -> FusionStatus {
        if !mag_body_ut[0].is_finite()
            || !mag_body_ut[1].is_finite()
            || !mag_body_ut[2].is_finite()
            || !declination_rad.is_finite()
            || !r_var.is_finite()
            || r_var <= 1e-6
        {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }

        let norm = libm::sqrtf(
            mag_body_ut[0] * mag_body_ut[0]
                + mag_body_ut[1] * mag_body_ut[1]
                + mag_body_ut[2] * mag_body_ut[2],
        );

        // 1. 磁场模长绝对门限检验（过滤传感器断线与强铁磁干扰）
        if norm < self.config.mag_norm_min_ut || norm > self.config.mag_norm_max_ut {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedMagneticDisturbance {
                field_norm_ut: norm,
            };
        }

        // 2. 相对基线磁场突发畸变门限检验
        if self.mag_initialized && self.mag_norm_ema_ut > 1.0 {
            let rel_err = libm::fabsf(norm - self.mag_norm_ema_ut) / self.mag_norm_ema_ut;
            if rel_err > self.config.mag_norm_rel_tol {
                self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
                return FusionStatus::RejectedMagneticDisturbance {
                    field_norm_ut: norm,
                };
            }
        }

        // 3. 将机体磁场向量投影至当前估计水平导航系 NED
        let r = quat_to_dcm(&self.att_b2n);
        let mag_ned = mat3_mul_vec3(&r, mag_body_ut);
        let horiz_norm = libm::sqrtf(mag_ned[0] * mag_ned[0] + mag_ned[1] * mag_ned[1]);
        if horiz_norm < 1.0 {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
            return FusionStatus::RejectedMagneticDisturbance {
                field_norm_ut: norm,
            };
        }

        // 4. 计算航向新息：yaw_innov = wrap_pi(declination - atan2(m_E, m_N))
        let measured_mag_az = libm::atan2f(mag_ned[1], mag_ned[0]);
        let y = wrap_pi(declination_rad - measured_mag_az);

        // 5. 雅可比：NED 航向误差 δψ = e_3^T * R * δθ = [R20, R21, R22] · δθ
        let h_nz = [
            (IDX_THETA, r[2][0]),
            (IDX_THETA + 1, r[2][1]),
            (IDX_THETA + 2, r[2][2]),
        ];

        let gate_sq = if !self.mag_initialized {
            // 首帧允许大初始航向差（最大 π rad）平滑收敛
            100.0
        } else {
            self.config.mag_gate_sigma * self.config.mag_gate_sigma
        };

        let status = self.scalar_joseph_update_sparse(&h_nz, y, r_var, gate_sq, true);
        if status.is_accepted() {
            self.mag_declination_rad = declination_rad;
            if !self.mag_initialized {
                self.mag_norm_ema_ut = norm;
                self.mag_initialized = true;
            } else {
                self.mag_norm_ema_ut = 0.98 * self.mag_norm_ema_ut + 0.02 * norm;
            }
            // 更新估计地磁参考场（使用修正后的姿态）
            let r_post = quat_to_dcm(&self.att_b2n);
            let ned_post = mat3_mul_vec3(&r_post, mag_body_ut);
            for (e, &n) in self.mag_earth_ned_ut.iter_mut().zip(ned_post.iter()) {
                *e = 0.95 * (*e) + 0.05 * n;
            }
            self.stats.mag_accepted = self.stats.mag_accepted.saturating_add(1);
        } else {
            self.stats.mag_rejected = self.stats.mag_rejected.saturating_add(1);
        }
        status
    }

    // ========================================================================
    // 4. GNSS 位置与速度融合
    // ========================================================================

    /// 融合 GNSS 三维 NED 位置与速度观测（`r_pos` 单位 m²，`r_vel` 单位 (m/s)²）。
    ///
    /// 采用对角观测等价的顺序标量 Joseph 更新，同时抑制野值并自然观测水平姿态与加计零偏。
    pub fn fuse_gnss_pos_vel(
        &mut self,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        r_pos: f32,
        r_vel: f32,
    ) -> FusionStatus {
        if !pos_ned.is_finite()
            || !vel_ned.is_finite()
            || !r_pos.is_finite()
            || !r_vel.is_finite()
            || r_pos <= 1e-6
            || r_vel <= 1e-6
        {
            self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
            return FusionStatus::RejectedInvalid;
        }

        let pos_gate_sq = self.config.gnss_pos_gate_sigma * self.config.gnss_pos_gate_sigma;
        let vel_gate_sq = self.config.gnss_vel_gate_sigma * self.config.gnss_vel_gate_sigma;

        // 预检位置与速度单轴最大 NIS，防止单帧多路径跳变部分污染状态
        let mut max_pos_nis = 0.0f32;
        let mut max_vel_nis = 0.0f32;
        for axis in 0..3 {
            let y_p = pos_ned.raw[axis] - self.pos_ned.raw[axis];
            let s_p = self.p[(IDX_POS + axis) * STATE_DIM + (IDX_POS + axis)] + r_pos;
            let nis_p = (y_p * y_p) / s_p.max(1e-9);
            if nis_p > max_pos_nis {
                max_pos_nis = nis_p;
            }

            let y_v = vel_ned.raw[axis] - self.vel_ned.raw[axis];
            let s_v = self.p[(IDX_VEL + axis) * STATE_DIM + (IDX_VEL + axis)] + r_vel;
            let nis_v = (y_v * y_v) / s_v.max(1e-9);
            if nis_v > max_vel_nis {
                max_vel_nis = nis_v;
            }
        }

        // 首次 GNSS 锁定直接采用大协方差宽门限接入
        let first_lock = !self.gnss_active && self.stats.gnss_accepted == 0;
        if !first_lock && (max_pos_nis > pos_gate_sq || max_vel_nis > vel_gate_sq) {
            self.gnss_reject_streak = self.gnss_reject_streak.saturating_add(1);
            if self.gnss_reject_streak < self.config.max_consecutive_gnss_rejects {
                self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
                return FusionStatus::RejectedInnovation {
                    nis: max_pos_nis.max(max_vel_nis),
                };
            }
            // 连续长时间失锁后重锁定：适度膨胀位置/速度方差
            for axis in 0..3 {
                let pi = (IDX_POS + axis) * STATE_DIM + (IDX_POS + axis);
                let vi = (IDX_VEL + axis) * STATE_DIM + (IDX_VEL + axis);
                self.p[pi] = self.p[pi].max(100.0);
                self.p[vi] = self.p[vi].max(25.0);
            }
            self.gnss_reject_streak = 0;
        }

        if first_lock {
            for axis in 0..3 {
                let pi = (IDX_POS + axis) * STATE_DIM + (IDX_POS + axis);
                let vi = (IDX_VEL + axis) * STATE_DIM + (IDX_VEL + axis);
                let dp = pos_ned.raw[axis] - self.pos_ned.raw[axis];
                let dv = vel_ned.raw[axis] - self.vel_ned.raw[axis];
                self.p[pi] = self.p[pi].max(dp * dp + r_pos * 4.0);
                self.p[vi] = self.p[vi].max(dv * dv + r_vel * 4.0);
            }
        }

        let eff_pos_gate = if first_lock { 1e6 } else { pos_gate_sq * 2.0 };
        let eff_vel_gate = if first_lock { 1e6 } else { vel_gate_sq * 2.0 };

        let mut worst_nis = 0.0f32;
        let mut any_accepted = false;

        // 顺序融合 3 轴速度（最先提供水平倾角与加计零偏可观性）
        for axis in 0..3 {
            let h_nz = [(IDX_VEL + axis, 1.0f32)];
            let y = vel_ned.raw[axis] - self.vel_ned.raw[axis];
            if let FusionStatus::Accepted { nis } =
                self.scalar_joseph_update_sparse(&h_nz, y, r_vel, eff_vel_gate, false)
            {
                any_accepted = true;
                if nis > worst_nis {
                    worst_nis = nis;
                }
            }
        }

        // 顺序融合 3 轴位置
        for axis in 0..3 {
            let h_nz = [(IDX_POS + axis, 1.0f32)];
            let y = pos_ned.raw[axis] - self.pos_ned.raw[axis];
            if let FusionStatus::Accepted { nis } =
                self.scalar_joseph_update_sparse(&h_nz, y, r_pos, eff_pos_gate, false)
            {
                any_accepted = true;
                if nis > worst_nis {
                    worst_nis = nis;
                }
            }
        }

        if any_accepted {
            self.enforce_covariance_bounds();
            self.gnss_active = true;
            self.gnss_last_fuse_us = self.timestamp;
            self.gnss_reject_streak = 0;
            self.stats.gnss_accepted = self.stats.gnss_accepted.saturating_add(1);
            self.lane.innovation_ratio = clamp_f32(libm::sqrtf(worst_nis.max(0.0)), 0.0, 10.0);
            FusionStatus::Accepted { nis: worst_nis }
        } else {
            self.stats.gnss_rejected = self.stats.gnss_rejected.saturating_add(1);
            FusionStatus::RejectedInnovation {
                nis: max_pos_nis.max(max_vel_nis),
            }
        }
    }

    // ========================================================================
    // 5. 稀疏对称标量 Joseph 稳定型卡尔曼更新与误差状态注入（零 225 临时矩阵）
    // ========================================================================

    fn scalar_joseph_update_sparse(
        &mut self,
        h_nz: &[(usize, f32)],
        y: f32,
        r_var: f32,
        gate_nis_max: f32,
        enforce_bounds: bool,
    ) -> FusionStatus {
        if !y.is_finite() || !r_var.is_finite() || r_var <= 1e-12 || h_nz.is_empty() {
            return FusionStatus::RejectedInvalid;
        }

        // p_h = P * h^T（仅遍历非零观测项，气压/GNSS 为 1 项，重力/磁罗盘为 3 项）
        let mut p_h = [0.0f32; STATE_DIM];
        for (i, p_h_i) in p_h.iter_mut().enumerate() {
            let row = i * STATE_DIM;
            let mut sum = 0.0f32;
            for &(j, hj) in h_nz {
                sum += self.p[row + j] * hj;
            }
            *p_h_i = sum;
        }

        // S = h * P * h^T + R
        let mut h_p_h = 0.0f32;
        for &(j, hj) in h_nz {
            h_p_h += hj * p_h[j];
        }
        let s = h_p_h + r_var;
        if !s.is_finite() || s <= 1e-12 {
            return FusionStatus::RejectedInvalid;
        }

        let nis = (y * y) / s;
        if !nis.is_finite() || nis > gate_nis_max {
            return FusionStatus::RejectedInnovation { nis };
        }

        // 卡尔曼增益 k = P h^T / S、误差态 dx = k * y、以及 Joseph 辅助向量 a_h = (P - k p_h^T) h^T
        let inv_s = 1.0 / s;
        let mut k = [0.0f32; STATE_DIM];
        let mut dx = [0.0f32; STATE_DIM];
        let mut a_h = [0.0f32; STATE_DIM];
        for i in 0..STATE_DIM {
            let phi = p_h[i];
            let ki = phi * inv_s;
            k[i] = ki;
            dx[i] = ki * y;
            a_h[i] = phi - ki * h_p_h;
        }

        // 对称上三角原地 Joseph 更新（仅 120 项，零 225×4 字节栈缓冲）：
        // P+ = 0.5 * ((A - a_h k^T) + (A - a_h k^T)^T) + r k k^T
        for i in 0..STATE_DIM {
            let row = i * STATE_DIM;
            let ki = k[i];
            let phi = p_h[i];
            let ahi = a_h[i];
            let r_ki = r_var * ki;

            // 对角元 (i, i)
            let p_ii = self.p[row + i];
            self.p[row + i] = (p_ii - ki * phi) - ahi * ki + r_ki * ki;

            // 严格上三角 (i, j), j > i，并直接镜像到 (j, i)
            for j in (i + 1)..STATE_DIM {
                let p_ij = self.p[row + j];
                let kj = k[j];
                let aij = p_ij - ki * p_h[j];
                let aji = p_ij - kj * phi;
                let v = 0.5 * ((aij - ahi * kj) + (aji - a_h[j] * ki)) + r_ki * kj;
                self.p[row + j] = v;
                self.p[j * STATE_DIM + i] = v;
            }
        }

        // 注入名义状态并执行误差态重置
        self.inject_error_state(&dx);
        if enforce_bounds {
            self.enforce_covariance_bounds();
        }

        FusionStatus::Accepted { nis }
    }

    /// 将误差状态 `dx` 注入名义状态并清零误差态（含姿态切空间重置雅可比）
    fn inject_error_state(&mut self, dx: &[f32; STATE_DIM]) {
        // 限幅单步姿态修正以防止极端病态发散（单次最多 0.5 rad ≈ 28.6°）
        let dth = Vec3::<BodyFrd, RadPerSec>::new(
            clamp_f32(dx[IDX_THETA], -0.5, 0.5),
            clamp_f32(dx[IDX_THETA + 1], -0.5, 0.5),
            clamp_f32(dx[IDX_THETA + 2], -0.5, 0.5),
        );
        self.att_b2n = self.att_b2n.integrate_body_rate(dth, 1.0);

        self.vel_ned = Vec3::new(
            clamp_f32(self.vel_ned.x() + dx[IDX_VEL], -500.0, 500.0),
            clamp_f32(self.vel_ned.y() + dx[IDX_VEL + 1], -500.0, 500.0),
            clamp_f32(self.vel_ned.z() + dx[IDX_VEL + 2], -500.0, 500.0),
        );
        self.pos_ned = Vec3::new(
            clamp_f32(self.pos_ned.x() + dx[IDX_POS], -1e5, 1e5),
            clamp_f32(self.pos_ned.y() + dx[IDX_POS + 1], -1e5, 1e5),
            clamp_f32(self.pos_ned.z() + dx[IDX_POS + 2], -1e5, 1e5),
        );
        self.gyro_bias = Vec3::new(
            clamp_f32(self.gyro_bias.x() + dx[IDX_BG], -0.5, 0.5),
            clamp_f32(self.gyro_bias.y() + dx[IDX_BG + 1], -0.5, 0.5),
            clamp_f32(self.gyro_bias.z() + dx[IDX_BG + 2], -0.5, 0.5),
        );
        self.accel_bias = Vec3::new(
            clamp_f32(self.accel_bias.x() + dx[IDX_BA], -3.0, 3.0),
            clamp_f32(self.accel_bias.y() + dx[IDX_BA + 1], -3.0, 3.0),
            clamp_f32(self.accel_bias.z() + dx[IDX_BA + 2], -3.0, 3.0),
        );

        // 大姿态增量时应用 ESKF 重置雅可比 G_theta = I - 0.5 * [dtheta]_x 到 P 的前 3 行/列
        let dth_norm = dth.norm();
        if dth_norm > 0.01 {
            let g_th = [
                [1.0, 0.5 * dth.z(), -0.5 * dth.y()],
                [-0.5 * dth.z(), 1.0, 0.5 * dth.x()],
                [0.5 * dth.y(), -0.5 * dth.x(), 1.0],
            ];
            // 左乘 G 到前 3 行
            let mut rows03 = [[0.0f32; STATE_DIM]; 3];
            for (g_row, dst_row) in g_th.iter().zip(rows03.iter_mut()) {
                for (col, slot) in dst_row.iter_mut().enumerate() {
                    *slot = g_row[0] * self.p[col]
                        + g_row[1] * self.p[STATE_DIM + col]
                        + g_row[2] * self.p[2 * STATE_DIM + col];
                }
            }
            for (i, src_row) in rows03.iter().enumerate() {
                self.p[i * STATE_DIM..(i + 1) * STATE_DIM].copy_from_slice(src_row);
            }
            // 右乘 G^T 到前 3 列
            for row in 0..STATE_DIM {
                let r_off = row * STATE_DIM;
                let c0 = self.p[r_off];
                let c1 = self.p[r_off + 1];
                let c2 = self.p[r_off + 2];
                self.p[r_off] = c0 * g_th[0][0] + c1 * g_th[0][1] + c2 * g_th[0][2];
                self.p[r_off + 1] = c0 * g_th[1][0] + c1 * g_th[1][1] + c2 * g_th[1][2];
                self.p[r_off + 2] = c0 * g_th[2][0] + c1 * g_th[2][1] + c2 * g_th[2][2];
            }
        }
    }

    /// 对称化 + 对角线上下界保护 + 非对角线 Cauchy-Schwarz 相关性约束
    fn enforce_covariance_bounds(&mut self) {
        const P_MIN: [f32; STATE_DIM] = [
            1e-6, 1e-6, 1e-6, // theta (rad^2)
            1e-5, 1e-5, 1e-5, // vel (m/s)^2
            1e-4, 1e-4, 1e-4, // pos (m^2)
            1e-9, 1e-9, 1e-9, // bg (rad/s)^2
            1e-7, 1e-7, 1e-7, // ba (m/s^2)^2
        ];
        const P_MAX: [f32; STATE_DIM] = [
            4.0, 4.0, 4.0, // theta
            400.0, 400.0, 400.0, // vel
            1e4, 1e4, 1e4, // pos
            0.25, 0.25, 0.25, // bg
            9.0, 9.0, 9.0, // ba
        ];

        // 1. 对角线限幅与 NaN 自愈
        let mut diag_sqrt = [0.0f32; STATE_DIM];
        for i in 0..STATE_DIM {
            let idx = i * STATE_DIM + i;
            let v = self.p[idx];
            let clamped = if v.is_finite() {
                clamp_f32(v, P_MIN[i], P_MAX[i])
            } else {
                P_MAX[i] * 0.1
            };
            self.p[idx] = clamped;
            diag_sqrt[i] = libm::sqrtf(clamped);
        }

        // 2. 强制对称化并满足 |P_ij| <= 0.995 * sqrt(P_ii * P_jj)
        for i in 0..STATE_DIM {
            for j in (i + 1)..STATE_DIM {
                let ij = i * STATE_DIM + j;
                let ji = j * STATE_DIM + i;
                let avg = 0.5 * (self.p[ij] + self.p[ji]);
                let lim = 0.995 * diag_sqrt[i] * diag_sqrt[j];
                let clean = if avg.is_finite() {
                    clamp_f32(avg, -lim, lim)
                } else {
                    0.0
                };
                self.p[ij] = clean;
                self.p[ji] = clean;
            }
        }
    }

    fn is_state_finite(&self) -> bool {
        self.att_b2n.wxyz.iter().all(|v| v.is_finite())
            && self.vel_ned.is_finite()
            && self.pos_ned.is_finite()
            && self.gyro_bias.is_finite()
            && self.accel_bias.is_finite()
    }
}

impl Default for EskfCore {
    fn default() -> Self {
        Self::new(EskfConfig::default())
    }
}

impl StateEstimator for EskfCore {
    fn reset(&mut self) {
        EskfCore::reset(self);
    }

    fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        if imu.healthy {
            self.predict_imu_at(imu.sample_time, dt_s, imu.gyro, imu.accel);
        } else {
            self.lane.accel_clipped_count = self.lane.accel_clipped_count.saturating_add(1);
            if imu.gyro.is_finite() && dt_s.is_finite() && dt_s > 0.0 && dt_s <= 0.5 {
                let omega = imu.gyro - self.gyro_bias;
                self.last_gyro_corr = omega;
                self.att_b2n = self.att_b2n.integrate_body_rate(omega, dt_s);
            }
            self.timestamp = imu.sample_time;
        }
        self.vehicle_state()
    }

    fn lane_health(&self) -> LaneHealth {
        self.lane
    }
}

// ============================================================================
// 内部 3×3 矩阵与李群 SO(3) 数学辅助函数
// ============================================================================

#[inline]
fn quat_to_dcm<From, To>(q: &Quat<From, To>) -> [[f32; 3]; 3] {
    let [w, x, y, z] = q.wxyz;
    let xx = x * x;
    let yy = y * y;
    let zz = z * z;
    let xy = x * y;
    let xz = x * z;
    let yz = y * z;
    let wx = w * x;
    let wy = w * y;
    let wz = w * z;

    [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]
}

#[inline(always)]
fn skew3(v: [f32; 3]) -> [[f32; 3]; 3] {
    [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
}

#[inline(always)]
fn mat3_mul_vec3(m: &[[f32; 3]; 3], v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
fn mat3_mul(a: &[[f32; 3]; 3], b: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let mut c = [[0.0f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    c
}

/// 罗德里格斯公式：SO(3) 指数映射 $\exp([\boldsymbol{\phi}]_\times)$
#[inline]
fn exp_so3(phi: [f32; 3]) -> [[f32; 3]; 3] {
    let theta_sq = phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2];
    let k = skew3(phi);
    let k2 = mat3_mul(&k, &k);
    let (a, b) = if theta_sq > 1e-8 {
        let theta = libm::sqrtf(theta_sq);
        let (s, c) = libm::sincosf(theta);
        (s / theta, (1.0 - c) / theta_sq)
    } else {
        (1.0 - theta_sq / 6.0, 0.5 - theta_sq / 24.0)
    };
    let mut r = [[0.0f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let eye = if i == j { 1.0 } else { 0.0 };
            r[i][j] = eye + a * k[i][j] + b * k2[i][j];
        }
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
    const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

    #[test]
    fn test_1_large_initial_attitude_error_converges_under_gravity() {
        let mut eskf = EskfCore::new(EskfConfig::default());
        // 初始大姿态角误差：Roll = +30°, Pitch = -25°
        eskf.set_initial_euler(EulerRpy {
            roll: 30.0 * DEG2RAD,
            pitch: -25.0 * DEG2RAD,
            yaw: 0.4,
        });

        let dt = 0.005; // 200 Hz
        let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
        let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

        for _ in 0..600 {
            eskf.predict_imu(dt, gyro, accel);
        }

        let rpy = eskf.euler();
        let roll_err_deg = libm::fabsf(rpy.roll) * RAD2DEG;
        let pitch_err_deg = libm::fabsf(rpy.pitch) * RAD2DEG;
        assert!(
            roll_err_deg < 0.5,
            "roll error too large after gravity convergence: {roll_err_deg:.3} deg"
        );
        assert!(
            pitch_err_deg < 0.5,
            "pitch error too large after gravity convergence: {pitch_err_deg:.3} deg"
        );
    }

    #[test]
    fn test_2_baro_step_convergence_and_outlier_rejection() {
        let mut eskf = EskfCore::new(EskfConfig::default());
        let dt = 0.005; // 200 Hz IMU, 50 Hz Baro
        let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
        let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

        // 先在 0 m 高度稳定锁定
        for step in 0..400 {
            eskf.predict_imu(dt, gyro, accel);
            if step % 4 == 0 {
                let st = eskf.fuse_baro(0.0, 0.25);
                assert!(
                    st.is_accepted(),
                    "baseline baro rejected at step {step}: {st:?}"
                );
            }
        }
        assert!(libm::fabsf(eskf.altitude_m()) < 0.1);

        // 注入单帧 +80m 剧烈野值 -> 必须被新息门限拒绝，高度不受污染
        let spike = eskf.fuse_baro(80.0, 0.25);
        assert!(
            matches!(spike, FusionStatus::RejectedInnovation { .. }),
            "expected baro outlier rejection, got {spike:?}"
        );
        assert!(
            libm::fabsf(eskf.altitude_m()) < 0.1,
            "outlier corrupted altitude: {}",
            eskf.altitude_m()
        );

        // 施加真实持续高度阶跃至 +12.0 m（持续 4 秒）-> 必须平滑重锁定并收敛
        for step in 0..800 {
            eskf.predict_imu(dt, gyro, accel);
            if step % 4 == 0 {
                let _ = eskf.fuse_baro(12.0, 0.25);
            }
        }
        let alt_err = libm::fabsf(eskf.altitude_m() - 12.0);
        assert!(
            alt_err < 0.25,
            "baro step failed to converge: alt={} (err={alt_err})",
            eskf.altitude_m()
        );

        // 验证加计 Z 零偏跟踪：向加计 Z 注入 +0.35 m/s² 恒定零偏同时维持真实高度 12.0 m
        let biased_accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS + 0.35);
        for step in 0..2000 {
            eskf.predict_imu(dt, gyro, biased_accel);
            if step % 4 == 0 {
                let _ = eskf.fuse_baro(12.0, 0.25);
            }
        }
        let baz_err = libm::fabsf(eskf.accel_bias().z() - 0.35);
        assert!(
            baz_err < 0.12,
            "accel z bias did not track: ba_z={}",
            eskf.accel_bias().z()
        );
    }

    #[test]
    fn test_3_mag_heading_convergence_and_interference_gate() {
        let mut eskf = EskfCore::new(EskfConfig::default());
        let true_yaw = 65.0 * DEG2RAD;
        let declination = 5.0 * DEG2RAD;
        let true_att: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
            roll: 0.0,
            pitch: 0.0,
            yaw: true_yaw,
        });

        // 真实地磁场（水平 28 uT 偏东 5°，垂直向下 38 uT）
        let (sd, cd) = libm::sincosf(declination);
        let mag_ned: Vec3<WorldNed, rp_math::Dimensionless> = Vec3::new(28.0 * cd, 28.0 * sd, 38.0);
        let mag_body = true_att.inverse().transform(mag_ned).raw;

        let dt = 0.005;
        let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
        let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

        for step in 0..600 {
            eskf.predict_imu(dt, gyro, accel);
            if step % 4 == 0 {
                let st = eskf.fuse_mag(mag_body, declination, 0.04);
                assert!(
                    st.is_accepted(),
                    "valid mag rejected at step {step}: {st:?}"
                );
            }
        }

        let rpy = eskf.euler();
        let yaw_err_deg = libm::fabsf(wrap_pi(rpy.yaw - true_yaw)) * RAD2DEG;
        assert!(
            yaw_err_deg < 1.0,
            "mag yaw did not converge: est={} deg, true=65 deg",
            rpy.yaw * RAD2DEG
        );
        assert!(libm::fabsf(rpy.roll) * RAD2DEG < 0.2);
        assert!(libm::fabsf(rpy.pitch) * RAD2DEG < 0.2);

        // 注入强铁磁干扰（模长 ~158 uT）-> 必须被磁干扰门限拒绝且不破坏航向
        let disturbed = eskf.fuse_mag([120.0, -90.0, 50.0], declination, 0.04);
        assert!(
            matches!(disturbed, FusionStatus::RejectedMagneticDisturbance { .. }),
            "expected magnetic disturbance rejection, got {disturbed:?}"
        );
        let yaw_after_deg = libm::fabsf(wrap_pi(eskf.euler().yaw - true_yaw)) * RAD2DEG;
        assert!(yaw_after_deg < 1.0);
    }

    #[test]
    fn test_5_gnss_pos_vel_fusion_convergence_and_outlier_guard() {
        let mut eskf = EskfCore::new(EskfConfig::default());
        let dt = 0.005; // 200 Hz IMU, 10 Hz GNSS
        let gyro = Vec3::<BodyFrd, RadPerSec>::zero();
        let accel = Vec3::<BodyFrd, Mps2>::new(0.0, 0.0, -GRAVITY_MSS);

        // 真实载具从 (15, -10, -20) m 以恒速 (5, -3, -1) m/s 飞行，估计器初始在原点静止
        let mut true_pos = [15.0f32, -10.0, -20.0];
        let true_vel = [5.0f32, -3.0, -1.0];

        for step in 0..1000 {
            for i in 0..3 {
                true_pos[i] += true_vel[i] * dt;
            }
            eskf.predict_imu(dt, gyro, accel);
            if step % 20 == 0 {
                let st = eskf.fuse_gnss_pos_vel(
                    Vec3::new(true_pos[0], true_pos[1], true_pos[2]),
                    Vec3::new(true_vel[0], true_vel[1], true_vel[2]),
                    2.25,
                    0.25,
                );
                assert!(st.is_accepted(), "gnss rejected at step {step}: {st:?}");
            }
        }

        let p_err = (eskf.position_ned() - Vec3::new(true_pos[0], true_pos[1], true_pos[2])).norm();
        let v_err = (eskf.velocity_ned() - Vec3::new(true_vel[0], true_vel[1], true_vel[2])).norm();
        assert!(p_err < 0.5, "GNSS position error too large: {p_err:.3} m");
        assert!(
            v_err < 0.15,
            "GNSS velocity error too large: {v_err:.3} m/s"
        );

        // 注入单帧 +300m GNSS 多路径跳变 -> 必须被新息门限拒绝
        let glitch = eskf.fuse_gnss_pos_vel(
            Vec3::new(true_pos[0] + 300.0, true_pos[1], true_pos[2]),
            Vec3::new(true_vel[0], true_vel[1], true_vel[2]),
            2.25,
            0.25,
        );
        assert!(matches!(glitch, FusionStatus::RejectedInnovation { .. }));
        let p_err_after =
            (eskf.position_ned() - Vec3::new(true_pos[0], true_pos[1], true_pos[2])).norm();
        assert!(p_err_after < 0.5);
    }

    #[test]
    fn sparse_covariance_propagation_matches_dense_fpft_and_preserves_symmetry() {
        let mut eskf = EskfCore::new(EskfConfig::default());
        eskf.set_initial_euler(EulerRpy {
            roll: 0.2,
            pitch: -0.15,
            yaw: 0.7,
        });
        let p0 = *eskf.covariance();
        let r = quat_to_dcm(&eskf.attitude());
        let omega = [0.3, -0.2, 0.5];
        let accel = [0.5, -0.4, -9.7];
        let dt = 0.005;

        // 构造显式稠密 15×15 F 矩阵并计算 F * P0 * F^T + Q
        let f00 = exp_so3([-omega[0] * dt, -omega[1] * dt, -omega[2] * dt]);
        let r_askew = mat3_mul(&r, &skew3(accel));
        let mut f = [0.0f32; COV_LEN];
        for i in 0..STATE_DIM {
            f[i * STATE_DIM + i] = 1.0;
        }
        for i in 0..3 {
            for j in 0..3 {
                f[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + j)] = f00[i][j];
                f[(IDX_VEL + i) * STATE_DIM + (IDX_THETA + j)] = -r_askew[i][j] * dt;
                f[(IDX_POS + i) * STATE_DIM + (IDX_THETA + j)] = -0.5 * r_askew[i][j] * dt * dt;
                f[(IDX_VEL + i) * STATE_DIM + (IDX_BA + j)] = -r[i][j] * dt;
                f[(IDX_POS + i) * STATE_DIM + (IDX_BA + j)] = -0.5 * r[i][j] * dt * dt;
            }
            f[(IDX_THETA + i) * STATE_DIM + (IDX_BG + i)] = -dt;
            f[(IDX_POS + i) * STATE_DIM + (IDX_VEL + i)] = dt;
        }

        let mut fp = [0.0f32; COV_LEN];
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                let mut s = 0.0f32;
                for k in 0..STATE_DIM {
                    s += f[i * STATE_DIM + k] * p0[k * STATE_DIM + j];
                }
                fp[i * STATE_DIM + j] = s;
            }
        }
        let mut fpft = [0.0f32; COV_LEN];
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                let mut s = 0.0f32;
                for k in 0..STATE_DIM {
                    s += fp[i * STATE_DIM + k] * f[j * STATE_DIM + k];
                }
                fpft[i * STATE_DIM + j] = s;
            }
        }

        let cfg = EskfConfig::default();
        let q_th = cfg.gyro_noise_rad_s * cfg.gyro_noise_rad_s * dt;
        let q_v = cfg.accel_noise_mps2 * cfg.accel_noise_mps2 * dt;
        let q_p = (1.0 / 3.0) * q_v * dt * dt + cfg.pos_process_noise * cfg.pos_process_noise * dt;
        let q_bg = cfg.gyro_bias_rw * cfg.gyro_bias_rw * dt;
        let q_ba = cfg.accel_bias_rw * cfg.accel_bias_rw * dt;
        for i in 0..3 {
            fpft[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + i)] += q_th;
            fpft[(IDX_VEL + i) * STATE_DIM + (IDX_VEL + i)] += q_v;
            fpft[(IDX_POS + i) * STATE_DIM + (IDX_POS + i)] += q_p;
            fpft[(IDX_BG + i) * STATE_DIM + (IDX_BG + i)] += q_bg;
            fpft[(IDX_BA + i) * STATE_DIM + (IDX_BA + i)] += q_ba;
        }

        eskf.propagate_covariance(&r, omega, accel, dt);
        let p_sparse = eskf.covariance();
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                let diff = libm::fabsf(p_sparse[i * STATE_DIM + j] - fpft[i * STATE_DIM + j]);
                assert!(diff < 1e-4, "mismatch at ({i},{j}): diff={diff}");
                assert_eq!(
                    p_sparse[i * STATE_DIM + j],
                    p_sparse[j * STATE_DIM + i],
                    "covariance not symmetric at ({i},{j})"
                );
            }
        }
    }

    #[test]
    fn delay_buffer_records_and_finds_closest_snapshot() {
        let mut buf: DelayBuffer<4> = DelayBuffer::new();
        for i in 1..=6u64 {
            buf.push(DelayedStateSnapshot {
                timestamp: TimestampUs(i * 20_000),
                pos_ned: Vec3::new(i as f32, 0.0, 0.0),
                ..Default::default()
            });
        }
        assert_eq!(buf.len(), 4);
        let snap = buf.find_closest(TimestampUs(82_000)).unwrap();
        assert_eq!(snap.timestamp, TimestampUs(80_000));
        assert!((snap.pos_ned.x() - 4.0).abs() < 1e-5);
        assert_eq!(buf.latest().unwrap().timestamp, TimestampUs(120_000));
    }
}
