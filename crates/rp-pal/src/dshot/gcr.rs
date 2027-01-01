//! 双向 DShot 21-bit GCR eRPM 回传解码（BLHeli_32 / AM32）。

/// 5b/4b GCR 解码查表（`0xFF` 表示非法符号）。
///
/// 对应 4b/5b 编码表：`19 1B 12 13 1D 15 16 17 1A 09 0A 0B 1E 0D 0E 0F`。
const GCR_DECODE: [u8; 32] = [
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, // 0x00..=0x07
    0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F, // 0x08..=0x0F
    0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07, // 0x10..=0x17
    0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF, // 0x18..=0x1F
];

/// “电机停转”的 12-bit 周期编码
const PERIOD_STOPPED: u16 = 0x0FFF;

/// 解码双向 DShot 21-bit 线级 GCR 遥测字，返回电转速 `eRPM`（停转为 `0`）。
///
/// 1. 相邻位异或还原 20-bit GCR：`(raw ^ (raw >> 1)) & 0xFFFFF`
/// 2. 4 个 5-bit 符号查表得 16-bit 数据字
/// 3. 校验取反的 4-bit CRC
/// 4. `eee_mmmmmmmmm` 还原电周期 `m << e`（μs），换算 `eRPM = 60e6 / 周期`
///
/// 非法符号或 CRC 错误时返回 `None`。不解析扩展遥测（EDT）帧。
pub fn decode_bdshot_erpm(gcr21: u32) -> Option<u32> {
    let gcr20 = (gcr21 ^ (gcr21 >> 1)) & 0x000F_FFFF;

    let mut word = 0u16;
    for shift in [15u32, 10, 5, 0] {
        let nibble = GCR_DECODE[((gcr20 >> shift) & 0x1F) as usize];
        if nibble > 0x0F {
            return None;
        }
        word = (word << 4) | u16::from(nibble);
    }

    let value = word >> 4;
    let expected_crc = !(value ^ (value >> 4) ^ (value >> 8)) & 0x0F;
    if word & 0x0F != expected_crc {
        return None;
    }
    if value == PERIOD_STOPPED {
        return Some(0);
    }

    let period_us = u32::from(value & 0x01FF) << (value >> 9);
    // 周期尾数为 0 时按停转处理
    Some(
        (60_000_000 + period_us / 2)
            .checked_div(period_us)
            .unwrap_or(0),
    )
}
