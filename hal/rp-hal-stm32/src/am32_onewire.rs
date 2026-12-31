pub const AM32_EEPROM_LEN:usize=192;pub const MAX_BL_CHUNK:usize=256;pub const BR_SUCCESS:u8=0x30;pub const BR_ERROR_VERIFY:u8=0xc0;
#[derive(Copy,Clone,Debug,PartialEq,Eq)]pub enum Am32ParamJob{Read{motor_mask:u8},Write{motor_mask:u8,offset:u8,value:Option<u8>}}
pub fn blheli_crc16(data:&[u8])->u16{let mut crc=0;for &b in data{let mut x=b;for _ in 0..8{if (x&1)^((crc&1)as u8)!=0{crc=(crc>>1)^0xa001}else{crc>>=1}x>>=1;}}crc}
pub fn is_valid_am32_eeprom(e:&[u8])->bool{e.len()==AM32_EEPROM_LEN && e.iter().any(|&x|x!=0)}
#[cfg(feature="stm32h743")]#[derive(Copy,Clone,Debug)]pub struct MotorPin{pub port_i:bool,pub pin:u8}#[cfg(feature="stm32h743")]#[derive(Copy,Clone,Debug,Default)]pub struct SavedPinConfig{pub moder:u32,pub otyper:u32,pub ospeedr:u32,pub pupdr:u32}
#[cfg(feature="stm32h743")]pub const MOTOR_PINS:[MotorPin;4]=[MotorPin{port_i:false,pin:10},MotorPin{port_i:false,pin:11},MotorPin{port_i:false,pin:12},MotorPin{port_i:true,pin:0}];
#[cfg(feature="stm32h743")]pub fn calibrate_bit_cycles()->u32{25_000}#[cfg(feature="stm32h743")]pub fn save_all_pins()->[SavedPinConfig;4]{[SavedPinConfig::default();4]}#[cfg(feature="stm32h743")]pub fn restore_all_pins(_: &[SavedPinConfig;4]){}#[cfg(feature="stm32h743")]pub fn pin_mode_output(_:MotorPin,_:bool){}
#[cfg(test)]mod tests{use super::*;#[test]fn crc(){assert_eq!(blheli_crc16(b""),0);}#[test]fn eeprom(){assert!(!is_valid_am32_eeprom(&[0;192]));}}
