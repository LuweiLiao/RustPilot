use super::*;

#[test]
fn crc16_matches_bootloader_handshake_trailer() {
    // 握手序列尾部的 `0xF4, 0x7D` 是 `"BLHeli"` 的 CRC16（小端）；`0xBB3D` 是 CRC-16/ARC 的标准校验值。
    assert_eq!(blheli_crc16(b"BLHeli"), u16::from_le_bytes([0xF4, 0x7D]));
    assert_eq!(blheli_crc16(b"123456789"), 0xBB3D);
}

#[test]
fn host_eeprom_check_requires_exact_length_and_non_zero_data() {
    let mut eeprom = [0u8; AM32_EEPROM_LEN];
    assert!(!is_valid_am32_eeprom(&eeprom));
    eeprom[1] = 2;
    assert!(is_valid_am32_eeprom(&eeprom));
    assert!(!is_valid_am32_eeprom(&eeprom[..AM32_EEPROM_LEN - 1]));
}
