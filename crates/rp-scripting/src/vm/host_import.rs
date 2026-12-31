//! `"rp"` 飞控主机导入表：导入名与签名解析。

use super::types::{FuncType, ValType};

/// 内置 `"rp"` 飞控主机导入函数标识
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum HostImport {
    None,
    GetRoll,
    GetPitch,
    GetYaw,
    GetAltM,
    GetBattV,
    GetAttQw,
    GetAttQx,
    GetAttQy,
    GetAttQz,
    GetPosN,
    GetPosE,
    GetPosD,
    GetVelN,
    GetVelE,
    GetVelD,
    GetAirspeed,
    GetWindN,
    GetWindE,
    GetRangefinder,
    GetAdsbThreat,
    IsArmed,
    NowMs,
    SetAuxServo,
    SendStatusText,
    RequestMode,
    SetNavTarget,
    SetAttitudeQuat,
    SetGimbalQuat,
    CameraTrigger,
}

impl HostImport {
    pub(super) fn resolve(module: &str, name: &str, ty: &FuncType) -> Option<Self> {
        if module != "rp" {
            return None;
        }
        let (kind, params, result): (Self, &[ValType], Option<ValType>) = match name {
            "get_roll" => (Self::GetRoll, &[], Some(ValType::F32)),
            "get_pitch" => (Self::GetPitch, &[], Some(ValType::F32)),
            "get_yaw" => (Self::GetYaw, &[], Some(ValType::F32)),
            "get_alt_m" => (Self::GetAltM, &[], Some(ValType::F32)),
            "get_batt_v" => (Self::GetBattV, &[], Some(ValType::F32)),
            "get_att_qw" => (Self::GetAttQw, &[], Some(ValType::F32)),
            "get_att_qx" => (Self::GetAttQx, &[], Some(ValType::F32)),
            "get_att_qy" => (Self::GetAttQy, &[], Some(ValType::F32)),
            "get_att_qz" => (Self::GetAttQz, &[], Some(ValType::F32)),
            "get_pos_n" => (Self::GetPosN, &[], Some(ValType::F32)),
            "get_pos_e" => (Self::GetPosE, &[], Some(ValType::F32)),
            "get_pos_d" => (Self::GetPosD, &[], Some(ValType::F32)),
            "get_vel_n" => (Self::GetVelN, &[], Some(ValType::F32)),
            "get_vel_e" => (Self::GetVelE, &[], Some(ValType::F32)),
            "get_vel_d" => (Self::GetVelD, &[], Some(ValType::F32)),
            "get_airspeed" => (Self::GetAirspeed, &[], Some(ValType::F32)),
            "get_wind_n" => (Self::GetWindN, &[], Some(ValType::F32)),
            "get_wind_e" => (Self::GetWindE, &[], Some(ValType::F32)),
            "get_rangefinder" => (Self::GetRangefinder, &[], Some(ValType::F32)),
            "get_adsb_threat" => (Self::GetAdsbThreat, &[], Some(ValType::I32)),
            "is_armed" => (Self::IsArmed, &[], Some(ValType::I32)),
            "now_ms" => (Self::NowMs, &[], Some(ValType::I32)),
            "set_aux_servo" => (Self::SetAuxServo, &[ValType::I32, ValType::F32], None),
            "send_statustext" => (Self::SendStatusText, &[ValType::I32, ValType::I32], None),
            "request_mode" => (Self::RequestMode, &[ValType::I32], None),
            "set_nav_target" => (
                Self::SetNavTarget,
                &[ValType::F32, ValType::F32, ValType::F32],
                None,
            ),
            "set_attitude_quat" => (
                Self::SetAttitudeQuat,
                &[
                    ValType::F32,
                    ValType::F32,
                    ValType::F32,
                    ValType::F32,
                    ValType::F32,
                ],
                None,
            ),
            "set_gimbal_quat" => (
                Self::SetGimbalQuat,
                &[ValType::F32, ValType::F32, ValType::F32, ValType::F32],
                None,
            ),
            "camera_trigger" => (Self::CameraTrigger, &[], None),
            _ => return None,
        };
        if ty.matches(params, result) {
            Some(kind)
        } else {
            None
        }
    }
}
