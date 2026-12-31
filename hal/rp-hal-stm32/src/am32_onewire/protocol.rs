//! BLHeli / AM32 Bootloader 协议常量与 CRC-16（主机可测）。

/// BLHeli / AM32 Bootloader 协议常量（对齐 `AP_BLHeli/blheli_4way_protocol.h`）。
pub const BR_SUCCESS: u8 = 0x30;
pub const BR_ERROR_VERIFY: u8 = 0xC0;
#[cfg(feature = "stm32h743")]
pub const BR_ERROR_COMMAND: u8 = 0xC1;

#[cfg(feature = "stm32h743")]
pub(super) const CMD_RUN: u8 = 0x00;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_PROG_FLASH: u8 = 0x01;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_ERASE_FLASH: u8 = 0x02;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_READ_FLASH_SIL: u8 = 0x03;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_VERIFY_FLASH_ARM: u8 = 0x04;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_KEEP_ALIVE: u8 = 0xFD;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_SET_BUFFER: u8 = 0xFE;
#[cfg(feature = "stm32h743")]
pub(super) const CMD_SET_ADDRESS: u8 = 0xFF;

/// 单次 4-Way / Bootloader 读写最大数据块长度（256 字节，BLHeliSuite32 常用整页读）。
pub const MAX_BL_CHUNK: usize = 256;

/// AM32 / BLHeli Bootloader 21 字节握手序列（已内置尾部 CRC16 `0xF4, 0x7D`）。
#[cfg(feature = "stm32h743")]
pub(super) const BOOT_INIT: [u8; 21] = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0D, b'B', b'L', b'H', b'e', b'l', b'i', 0xF4, 0x7D,
];

/// 标准 BLHeli / AM32 Bootloader CRC-16（反射多项式 `0xA001`，初值 `0x0000`）。
pub fn blheli_crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &byte in data {
        let mut xb = byte;
        for _ in 0..8 {
            if ((xb & 0x01) ^ ((crc & 0x0001) as u8)) != 0 {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
            xb >>= 1;
        }
    }
    crc
}
