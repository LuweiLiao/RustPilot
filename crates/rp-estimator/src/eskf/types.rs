//! 融合结果状态码与融合统计计数器。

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
