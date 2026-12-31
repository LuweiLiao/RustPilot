//! 执行器消息编解码：`esc.RawCommand`。

use super::dsdl::{dsdl_decode_scalar, dsdl_encode_scalar, sign_extend_i64};

/// 编码 `uavcan.equipment.esc.RawCommand`（DTID `1030`，最多 8 路 14-bit 有符号油门 `[-8192..=8191]`）
///
/// 返回写入 `out` 的字节长度。
pub fn encode_esc_raw_command(commands: &[i16], out: &mut [u8; 14]) -> usize {
    let count = commands.len().min(8);
    if count == 0 {
        return 0;
    }
    *out = [0u8; 14];
    let mut i = 0usize;
    while i < count {
        let clamped = commands[i].clamp(-8192, 8191);
        let raw14 = (clamped as u16) & 0x3FFF;
        dsdl_encode_scalar(out, i * 14, 14, raw14 as u64);
        i += 1;
    }
    (count * 14).div_ceil(8)
}

/// 解码 `uavcan.equipment.esc.RawCommand` 载荷，最多返回 8 路有符号油门值及有效数量
pub fn decode_esc_raw_command(payload: &[u8]) -> ([i16; 8], usize) {
    let count = ((payload.len() * 8) / 14).min(8);
    let mut cmds = [0i16; 8];
    let mut i = 0usize;
    while i < count {
        let raw = dsdl_decode_scalar(payload, i * 14, 14);
        cmds[i] = sign_extend_i64(raw, 14) as i16;
        i += 1;
    }
    (cmds, count)
}
