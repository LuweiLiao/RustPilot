//! 模式切换与单参数读取请求的编码器。

use super::{
    CRC_EXTRA_PARAM_REQUEST_READ, CRC_EXTRA_SET_MODE, MSG_ID_PARAM_REQUEST_READ, MSG_ID_SET_MODE,
};
use crate::encode_mavlink_v2;

/// 编码 `SET_MODE`（msg_id = 11, CRC_EXTRA = 89，6 字节）
pub fn encode_set_mode(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    base_mode: u8,
    custom_mode: u32,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 6];
    payload[0..4].copy_from_slice(&custom_mode.to_le_bytes());
    payload[4] = target_system;
    payload[5] = base_mode;
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SET_MODE,
        CRC_EXTRA_SET_MODE,
        &payload,
        out,
    )
}

/// 编码 `PARAM_REQUEST_READ`（msg_id = 20, CRC_EXTRA = 214，20 字节）
#[allow(clippy::too_many_arguments)]
pub fn encode_param_request_read(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    target_system: u8,
    target_component: u8,
    param_index: i16,
    param_id: &str,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 20];
    payload[0..2].copy_from_slice(&param_index.to_le_bytes());
    payload[2] = target_system;
    payload[3] = target_component;
    let b = param_id.as_bytes();
    let n = b.len().min(16);
    payload[4..4 + n].copy_from_slice(&b[..n]);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_PARAM_REQUEST_READ,
        CRC_EXTRA_PARAM_REQUEST_READ,
        &payload,
        out,
    )
}
