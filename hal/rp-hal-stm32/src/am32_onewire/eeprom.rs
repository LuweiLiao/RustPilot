//! AM32 EEPROM 的长度、字段偏移与有效性校验。

#[cfg(feature = "stm32h743")]
use super::bootloader::bl_read_flash;
#[cfg(feature = "stm32h743")]
use super::hw::MotorPin;

/// AM32 `eepromBuffer` 标准长度（字节，覆盖完整 `EEprom_t` 结构）。
pub const AM32_EEPROM_LEN: usize = 192;

#[cfg(feature = "stm32h743")]
/// AM32 `EEprom_t` 关键字段字节偏移（严格对齐 `AM32/Inc/eeprom.h`）。
#[allow(dead_code)]
pub const EEPROM_OFF_MAGIC: usize = 0;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_VERSION: usize = 1;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_FW_MAJOR: usize = 3;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_FW_MINOR: usize = 4;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_DIR_REVERSED: usize = 17;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_BI_DIRECTION: usize = 18;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_USE_SINE_START: usize = 19;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_PWM_FREQ: usize = 24;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_STARTUP_POWER: usize = 25;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_MOTOR_POLES: usize = 27;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_BRAKE_ON_STOP: usize = 28;
#[cfg(feature = "stm32h743")]
pub const EEPROM_OFF_BEEP_VOLUME: usize = 30;
#[cfg(feature = "stm32h743")]
#[allow(dead_code)]
pub const EEPROM_OFF_LVC_ENABLE: usize = 36;

/// 主机侧占位校验：长度正确且不是全零。
#[cfg(not(feature = "stm32h743"))]
pub fn is_valid_am32_eeprom(e: &[u8]) -> bool {
    e.len() == AM32_EEPROM_LEN && e.iter().any(|&x| x != 0)
}

#[cfg(feature = "stm32h743")]
#[inline]
fn is_valid_am32_eeprom(buf: &[u8; AM32_EEPROM_LEN]) -> bool {
    (1..=5).contains(&buf[EEPROM_OFF_VERSION])
        && (1..=3).contains(&buf[EEPROM_OFF_FW_MAJOR])
        && buf[EEPROM_OFF_DIR_REVERSED] <= 1
        && buf[EEPROM_OFF_BI_DIRECTION] <= 1
}

#[cfg(feature = "stm32h743")]
pub(super) type EepromReadDiag = (&'static str, u16, usize, [u8; 6]);

#[cfg(feature = "stm32h743")]
/// 根据 `BootInfo[4]`（Flash 容量码）定位并校验 AM32 EEPROM 地址。
pub(super) fn read_verified_eeprom(
    mp: MotorPin,
    boot_info: &[u8; 8],
    bit_cycles: u32,
) -> Result<(u16, [u8; AM32_EEPROM_LEN]), EepromReadDiag> {
    let candidates: &[u16] = match boot_info[4] {
        0x1F => &[0x7C00],
        0x35 => &[0xF800, 0x7C00],
        0x2B => &[0x7E00, 0xFC00],
        0x47 => &[0x7C00, 0xF800],
        _ => &[0x7C00, 0xF800],
    };
    let mut eeprom = [0u8; AM32_EEPROM_LEN];
    let mut last_diag: (&'static str, u16, usize, [u8; 6]) = ("none", 0, 0, [0; 6]);
    for &addr in candidates {
        match bl_read_flash(mp, addr, &mut eeprom, bit_cycles) {
            Ok(()) => {
                if is_valid_am32_eeprom(&eeprom) {
                    return Ok((addr, eeprom));
                }
                last_diag = (
                    "hdr",
                    addr,
                    AM32_EEPROM_LEN,
                    [
                        eeprom[0], eeprom[1], eeprom[3], eeprom[4], eeprom[17], eeprom[18],
                    ],
                );
            }
            Err((tag, n, b0)) => {
                last_diag = (tag, addr, n, [b0, 0, 0, 0, 0, 0]);
            }
        }
    }
    Err(last_diag)
}
