//! 单一职责：$SO(3)$ 四元数外环，把姿态目标换算成机体角速率目标（无欧拉角、无万向节锁）。

use rp_bus::VehicleState;
use rp_math::clamp_f32;
use rp_params::CoreParams;

use crate::{AttitudeControlMode, AttitudeRateSetpoint};

/// 姿态误差乘角度环增益并叠加前馈，按轴限幅后得到机体目标角速率 `[wx, wy, wz]`（rad/s）
#[inline]
pub(super) fn so3_target_rates(
    target: &AttitudeRateSetpoint,
    state: &VehicleState,
    params: &CoreParams,
) -> [f32; 3] {
    // 外环 $SO(3)$ 四元数姿态误差（全程零欧拉角转换，无 ±90° 万向节锁与双覆盖跳变）
    let att_err = match target.attitude_mode {
        AttitudeControlMode::TiltPrioritizedSo3 => state
            .att_b2n
            .tilt_prioritized_error(target.target_att, target.yaw_weight),
        AttitudeControlMode::GeometricSo3 => state.att_b2n.error_body(target.target_att),
        AttitudeControlMode::RateOnly => [0.0; 3],
    };

    [
        clamp_f32(
            att_err[0] * params.roll_angle_kp + target.target_rate_ff[0],
            -6.0,
            6.0,
        ),
        clamp_f32(
            att_err[1] * params.pitch_angle_kp + target.target_rate_ff[1],
            -6.0,
            6.0,
        ),
        clamp_f32(
            att_err[2] * params.yaw_angle_kp + target.target_rate_ff[2],
            -4.0,
            4.0,
        ),
    ]
}
