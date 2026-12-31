//! MSP v1 帧与 DisplayPort 子命令编码器。

use super::{
    DP_SUBCMD_CLEAR_SCREEN, DP_SUBCMD_DRAW_SCREEN, DP_SUBCMD_HEARTBEAT, DP_SUBCMD_OPTIONS,
    DP_SUBCMD_RELEASE, DP_SUBCMD_WRITE_STRING, MSP_DISPLAYPORT, MSP_V1_HEADER,
};

/// 计算 MSP v1 XOR 校验字节：`len ^ cmd ^ payload[0] ^ ... ^ payload[len - 1]`
#[inline]
pub fn msp_v1_checksum(cmd: u8, payload: &[u8]) -> u8 {
    let mut crc = (payload.len() as u8) ^ cmd;
    for &b in payload {
        crc ^= b;
    }
    crc
}

/// 编码单条标准 MSP v1 帧：`$M< len cmd payload xor_crc`
pub fn encode_msp_v1_frame(cmd: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    if payload.len() > 255 {
        return None;
    }
    let total = 6 + payload.len();
    if out.len() < total {
        return None;
    }
    out[0..3].copy_from_slice(&MSP_V1_HEADER);
    out[3] = payload.len() as u8;
    out[4] = cmd;
    out[5..5 + payload.len()].copy_from_slice(payload);
    out[5 + payload.len()] = msp_v1_checksum(cmd, payload);
    Some(total)
}

/// 编码 `MSP_DISPLAYPORT::HEARTBEAT (0)`
pub fn encode_dp_heartbeat(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_HEARTBEAT], out)
}

/// 编码 `MSP_DISPLAYPORT::RELEASE (1)`
pub fn encode_dp_release(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_RELEASE], out)
}

/// 编码 `MSP_DISPLAYPORT::CLEAR_SCREEN (2)`
pub fn encode_dp_clear_screen(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_CLEAR_SCREEN], out)
}

/// 编码 `MSP_DISPLAYPORT::DRAW_SCREEN (4)`
pub fn encode_dp_draw_screen(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_DRAW_SCREEN], out)
}

/// 编码 `MSP_DISPLAYPORT::OPTIONS (5, font, mode)`
pub fn encode_dp_options(font_index: u8, mode: u8, out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_OPTIONS, font_index, mode], out)
}

/// 编码 `MSP_DISPLAYPORT::WRITE_STRING (3, row, col, attr, text)`
pub fn encode_dp_write_string(
    row: u8,
    col: u8,
    attr: u8,
    text: &str,
    out: &mut [u8],
) -> Option<usize> {
    let bytes = text.as_bytes();
    let payload_len = 4usize.checked_add(bytes.len())?;
    if payload_len > 255 {
        return None;
    }
    let total = 6 + payload_len;
    if out.len() < total {
        return None;
    }
    out[0..3].copy_from_slice(&MSP_V1_HEADER);
    out[3] = payload_len as u8;
    out[4] = MSP_DISPLAYPORT;
    out[5] = DP_SUBCMD_WRITE_STRING;
    out[6] = row;
    out[7] = col;
    out[8] = attr;
    out[9..9 + bytes.len()].copy_from_slice(bytes);
    let mut crc = (payload_len as u8) ^ MSP_DISPLAYPORT ^ DP_SUBCMD_WRITE_STRING ^ row ^ col ^ attr;
    for &b in bytes {
        crc ^= b;
    }
    out[9 + bytes.len()] = crc;
    Some(total)
}
