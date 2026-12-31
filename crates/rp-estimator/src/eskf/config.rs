//! ESKF 噪声模型、新息门限与初始不确定度参数（[`EskfConfig`]）。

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
