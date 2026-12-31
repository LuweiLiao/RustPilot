//! AM32 / BLHeli Bootloader 命令：握手、读、写、校验、擦除与退出。

use super::eeprom::AM32_EEPROM_LEN;
use super::hw::MotorPin;
use super::protocol::{
    blheli_crc16, BOOT_INIT, BR_ERROR_COMMAND, BR_SUCCESS, CMD_ERASE_FLASH, CMD_KEEP_ALIVE,
    CMD_PROG_FLASH, CMD_READ_FLASH_SIL, CMD_RUN, CMD_SET_ADDRESS, CMD_SET_BUFFER,
    CMD_VERIFY_FLASH_ARM, MAX_BL_CHUNK,
};
use super::uart::{sw_rx_bytes_noirq, sw_tx_bytes_raw_noirq, sw_tx_with_crc_noirq};

/// 尝试与单颗 AM32/BLHeli_32 Bootloader 握手（TX + RX 原子完成，零抢占空窗），成功返回 8 字节 `BootInfo`。
pub fn bl_connect(
    mp: MotorPin,
    bit_cycles: u32,
) -> Result<[u8; 8], (&'static str, usize, [u8; 4])> {
    let mut reply = [0u8; 9];
    let n = cortex_m::interrupt::free(|_| {
        sw_tx_bytes_raw_noirq(mp, &BOOT_INIT, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut reply, 50, bit_cycles)
    });
    let preview = [reply[0], reply[1], reply[2], reply[3]];
    if n < 9 {
        return Err(("short", n, preview));
    }
    if &reply[0..3] != b"471" {
        return Err(("magic", n, preview));
    }
    if reply[8] != BR_SUCCESS {
        return Err(("ack", n, preview));
    }
    let mut info = [0u8; 8];
    info.copy_from_slice(&reply[0..8]);
    Ok(info)
}

fn bl_set_address(mp: MotorPin, addr: u16, bit_cycles: u32) -> bool {
    let cmd = [
        CMD_SET_ADDRESS,
        0x00,
        (addr >> 8) as u8,
        (addr & 0xFF) as u8,
    ];
    let mut ack = [0u8; 1];
    let n = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 40, bit_cycles)
    });
    n == 1 && ack[0] == BR_SUCCESS
}

pub fn bl_read_flash_slice(
    mp: MotorPin,
    addr: u16,
    out: &mut [u8],
    bit_cycles: u32,
) -> Result<(), (&'static str, usize, u8)> {
    let len = out.len();
    if len == 0 || len > MAX_BL_CHUNK {
        return Err(("bad_len", len, 0));
    }
    if !bl_set_address(mp, addr, bit_cycles) {
        return Err(("set_addr", 0, 0));
    }
    let len_byte = if len == 256 { 0u8 } else { len as u8 };
    let cmd = [CMD_READ_FLASH_SIL, len_byte];
    let mut raw = [0u8; MAX_BL_CHUNK + 3];
    let want = len + 3;
    let n = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut raw[..want], 120, bit_cycles)
    });
    if n != want {
        return Err(("rx_len", n, raw[0]));
    }
    if raw[len + 2] != BR_SUCCESS {
        return Err(("rx_ack", n, raw[len + 2]));
    }
    let expected_crc = blheli_crc16(&raw[..len]);
    let actual_crc = u16::from_le_bytes([raw[len], raw[len + 1]]);
    if expected_crc != actual_crc {
        return Err(("rx_crc", n, raw[0]));
    }
    out.copy_from_slice(&raw[..len]);
    Ok(())
}

pub(super) fn bl_read_flash(
    mp: MotorPin,
    addr: u16,
    out: &mut [u8; AM32_EEPROM_LEN],
    bit_cycles: u32,
) -> Result<(), (&'static str, usize, u8)> {
    bl_read_flash_slice(mp, addr, out, bit_cycles)
}

fn bl_send_set_buffer(mp: MotorPin, data: &[u8], bit_cycles: u32) -> bool {
    let len = data.len();
    if len == 0 || len > MAX_BL_CHUNK {
        return false;
    }
    let set_buf = [CMD_SET_BUFFER, 0x00, (len >> 8) as u8, (len & 0xFF) as u8];
    let mut ack = [0u8; 1];
    let n_sb = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &set_buf, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 5, bit_cycles)
    });
    if n_sb == 1 && ack[0] != BR_SUCCESS {
        return false;
    }

    let n_data = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, data, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 80, bit_cycles)
    });
    n_data == 1 && ack[0] == BR_SUCCESS
}

pub fn bl_write_flash_slice(mp: MotorPin, addr: u16, data: &[u8], bit_cycles: u32) -> bool {
    if !bl_set_address(mp, addr, bit_cycles) {
        return false;
    }
    if !bl_send_set_buffer(mp, data, bit_cycles) {
        return false;
    }
    let prog = [CMD_PROG_FLASH, 0x01];
    let mut ack = [0u8; 1];
    let n_prog = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &prog, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 500, bit_cycles)
    });
    n_prog == 1 && ack[0] == BR_SUCCESS
}

/// 校验 ARM Bootloader 指定地址数据块，返回底层 Bootloader ACK（`BR_SUCCESS` / `BR_ERROR_VERIFY`）。
pub fn bl_verify_flash_slice(mp: MotorPin, addr: u16, data: &[u8], bit_cycles: u32) -> Option<u8> {
    if !bl_set_address(mp, addr, bit_cycles) {
        return None;
    }
    if !bl_send_set_buffer(mp, data, bit_cycles) {
        return None;
    }
    let cmd = [CMD_VERIFY_FLASH_ARM, 0x01];
    let mut ack = [0u8; 1];
    let n = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 80, bit_cycles)
    });
    if n == 1 {
        Some(ack[0])
    } else {
        None
    }
}

pub fn bl_keep_alive(mp: MotorPin, bit_cycles: u32) -> bool {
    let cmd = [CMD_KEEP_ALIVE, 0x00];
    let mut ack = [0u8; 1];
    let n = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 40, bit_cycles)
    });
    n == 1 && (ack[0] == BR_ERROR_COMMAND || ack[0] == BR_SUCCESS)
}

pub(super) fn bl_write_flash(
    mp: MotorPin,
    addr: u16,
    data: &[u8; AM32_EEPROM_LEN],
    bit_cycles: u32,
) -> bool {
    bl_write_flash_slice(mp, addr, data, bit_cycles)
}

pub fn bl_erase_page(mp: MotorPin, addr: u16, bit_cycles: u32) -> bool {
    if !bl_set_address(mp, addr, bit_cycles) {
        return false;
    }
    let erase = [CMD_ERASE_FLASH, 0x01];
    let mut ack = [0u8; 1];
    let n = cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &erase, bit_cycles);
        sw_rx_bytes_noirq(mp, &mut ack, 2500, bit_cycles)
    });
    n == 1 && ack[0] == BR_SUCCESS
}

pub fn bl_exit_bootloader(mp: MotorPin, bit_cycles: u32) {
    let run = [CMD_RUN, 0x00];
    cortex_m::interrupt::free(|_| {
        sw_tx_with_crc_noirq(mp, &run, bit_cycles);
    });
}
