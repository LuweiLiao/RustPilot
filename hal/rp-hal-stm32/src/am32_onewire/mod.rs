//! CUAV X7+ AM32 电调单线半双工 Bootloader 参数直读/直写驱动（19200 bps 8N1）。
//!
//! 不经由 DShot 命令帧，直接沿 `PH10/PH11/PH12/PI0` (M1..M4) 与 AM32 Bootloader 通信，
//! 读写电调 Flash 模拟 EEPROM (`eepromBuffer[192]`) 中的全部配置参数（如 `dir_reversed`、
//! `bi_direction`、`pwm_frequency`、`motor_poles`、`beep_volume` 等），写后逐字节读回校验。
//!
//! ## 协议依据
//! - 单线半双工 19200 bps 8N1（空闲高电平），使用 STM32H743 480 MHz `DWT->CYCCNT` 精确计时
//!   （`480_000_000 / 19_200 = 25_000` 周期/比特，整数零误差）。
//! - 握手与帧格式严格对齐 ArduPilot `AP_BLHeli` / AM32 Bootloader（CRC-16 `0xA001` 小端）。
//! - AM32 运行态在信号线持续拉高无 DShot 脉冲后（armed 0.5 s / disarmed 2.0 s）自动执行
//!   `NVIC_SystemReset()` 进入 Bootloader；完成后发送 `CMD_RUN (0x00, 0x00)` 跳回 AM32 主程序。

#[cfg(feature = "stm32h743")]
mod bootloader;
mod eeprom;
#[cfg(feature = "stm32h743")]
mod hw;
mod job;
mod protocol;
#[cfg(feature = "stm32h743")]
mod uart;

pub use eeprom::AM32_EEPROM_LEN;
pub use job::Am32ParamJob;
pub use protocol::{blheli_crc16, BR_ERROR_VERIFY, BR_SUCCESS, MAX_BL_CHUNK};

#[cfg(not(feature = "stm32h743"))]
pub use eeprom::is_valid_am32_eeprom;

#[cfg(feature = "stm32h743")]
pub use bootloader::{
    bl_connect, bl_erase_page, bl_exit_bootloader, bl_keep_alive, bl_read_flash_slice,
    bl_verify_flash_slice, bl_write_flash_slice,
};
#[cfg(feature = "stm32h743")]
pub use eeprom::{
    EEPROM_OFF_BEEP_VOLUME, EEPROM_OFF_BI_DIRECTION, EEPROM_OFF_BRAKE_ON_STOP,
    EEPROM_OFF_DIR_REVERSED, EEPROM_OFF_FW_MAJOR, EEPROM_OFF_FW_MINOR, EEPROM_OFF_LVC_ENABLE,
    EEPROM_OFF_MAGIC, EEPROM_OFF_MOTOR_POLES, EEPROM_OFF_PWM_FREQ, EEPROM_OFF_STARTUP_POWER,
    EEPROM_OFF_USE_SINE_START, EEPROM_OFF_VERSION,
};
#[cfg(feature = "stm32h743")]
pub use hw::{
    calibrate_bit_cycles, enable_dwt_cyccnt, pin_mode_output, restore_all_pins, save_all_pins,
    MotorPin, SavedPinConfig, MOTOR_PINS,
};
#[cfg(feature = "stm32h743")]
pub use job::run_am32_eeprom_job;
#[cfg(feature = "stm32h743")]
pub use protocol::BR_ERROR_COMMAND;

#[cfg(all(test, not(feature = "stm32h743")))]
mod tests;
