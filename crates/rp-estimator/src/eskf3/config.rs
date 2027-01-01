//! 24 态 EKF3 扩展状态的噪声模型、初始不确定度与新息门限（[`Ekf3ExtConfig`]）。

/// 扩展状态（风速、地磁、地形）与辅助传感器融合参数
#[derive(Copy, Clone, Debug)]
pub struct Ekf3ExtConfig {
    /// 风速 N/E 初始标准差（m/s）与随机游走密度（m/s/√s）
    pub wind_init_std_mps: f32,
    pub wind_process_noise: f32,
    /// 地磁地球场 / 机体硬铁场初始标准差（μT）与随机游走密度（μT/√s）
    pub mag_earth_init_std_ut: f32,
    pub mag_body_init_std_ut: f32,
    pub mag_earth_process_noise: f32,
    pub mag_body_process_noise: f32,
    /// 三轴磁场矢量观测单轴噪声标准差（μT）与门限（σ）
    pub mag_axis_noise_ut: f32,
    pub mag_vector_gate_sigma: f32,
    /// 启用三轴矢量融合前要求的航向标准差上限（rad）
    pub mag_vector_min_yaw_std_rad: f32,
    /// 三轴矢量融合要求的低通机体角速率下限（rad/s）。直线平飞时硬铁与航向不可分，只做航向融合
    pub mag_vector_min_rate_rad_s: f32,
    /// 地形高度初始标准差（m）、随机游走密度（m/√s）与地形坡度系数（m/m，按水平速度放大过程噪声）
    pub terrain_init_std_m: f32,
    pub terrain_process_noise: f32,
    pub terrain_gradient: f32,
    /// 空速 / 侧滑 / 测距 / 光流新息门限（σ）
    pub airspeed_gate_sigma: f32,
    pub sideslip_gate_sigma: f32,
    pub range_gate_sigma: f32,
    pub flow_gate_sigma: f32,
    /// 允许融合测距的最小倾斜余弦（约 45°）
    pub range_min_tilt_cos: f32,
    /// 融合空速 / 侧滑所需的最小预测真空速（m/s）
    pub airspeed_min_tas_mps: f32,
    /// 光流融合所需最小离地高度（m）
    pub flow_min_height_m: f32,
    /// 输出预测器姿态 / 速度位置互补时间常数（s）
    pub output_tau_att_s: f32,
    pub output_tau_vel_pos_s: f32,
}

impl Default for Ekf3ExtConfig {
    fn default() -> Self {
        Self {
            wind_init_std_mps: 4.0,
            wind_process_noise: 0.1,
            mag_earth_init_std_ut: 5.0,
            mag_body_init_std_ut: 5.0,
            mag_earth_process_noise: 0.01,
            mag_body_process_noise: 0.05,
            mag_axis_noise_ut: 2.0,
            mag_vector_gate_sigma: 5.0,
            mag_vector_min_yaw_std_rad: 0.15,
            mag_vector_min_rate_rad_s: 0.1,
            terrain_init_std_m: 5.0,
            terrain_process_noise: 0.5,
            terrain_gradient: 0.1,
            airspeed_gate_sigma: 5.0,
            sideslip_gate_sigma: 5.0,
            range_gate_sigma: 5.0,
            flow_gate_sigma: 5.0,
            range_min_tilt_cos: 0.7,
            airspeed_min_tas_mps: 1.0,
            flow_min_height_m: 0.3,
            output_tau_att_s: 0.25,
            output_tau_vel_pos_s: 0.25,
        }
    }
}
