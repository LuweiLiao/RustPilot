#![no_std]
#![cfg_attr(not(feature = "stm32h743"), forbid(unsafe_code))]

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Stm32H7MemoryLayout {
    pub itcm_kb: u32,
    pub dtcm_kb: u32,
    pub axi_sram_kb: u32,
    pub dma_nocache_kb: u32,
    pub script_arena_kb: u32,
}
pub const PIXHAWK6X_H753_LAYOUT: Stm32H7MemoryLayout = Stm32H7MemoryLayout {
    itcm_kb: 64,
    dtcm_kb: 128,
    axi_sram_kb: 512,
    dma_nocache_kb: 64,
    script_arena_kb: 256,
};
pub const CUAV_X7PLUS_H743_LAYOUT: Stm32H7MemoryLayout = Stm32H7MemoryLayout {
    itcm_kb: 64,
    dtcm_kb: 128,
    axi_sram_kb: 512,
    dma_nocache_kb: 64,
    script_arena_kb: 256,
};
pub mod am32_onewire;
#[cfg(feature = "stm32h743")]
pub mod boot;
pub mod dshot_dma;
pub mod fram;
pub mod power_adc;
pub mod pwm;
#[cfg(feature = "stm32h743")]
pub mod rcin_tim3_dma;
pub mod safety_buzzer;
pub mod sdlog;
#[cfg(test)]
mod host_api_tests {
    use super::*;
    #[test]
    fn fram_id() {
        assert!(fram::is_fm25v02_id(&[
            0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0xc2, 0x22, 8
        ]));
    }
    #[test]
    fn fram_bad() {
        assert!(!fram::is_fm25v02_id(&[0; 9]));
    }
    #[test]
    fn dshot_mode() {
        assert_eq!(
            dshot_dma::DShotMode::DShot150,
            dshot_dma::DShotMode::DShot150
        );
    }
    #[test]
    fn dshot_duty() {
        assert_eq!(dshot_dma::compute_bit_duties(400), (150, 300));
    }
    #[test]
    fn dshot_encode() {
        let mut b = [0; 72];
        dshot_dma::encode_dshot_dma_burst([0xffff; 4], 1, 2, &mut b);
        assert_eq!(b[0], 2);
    }
    #[test]
    fn pwm_role() {
        assert_eq!(pwm::ChannelRole::Motor.disarmed_us(), 1000);
    }
    #[test]
    fn pwm_duty() {
        assert_eq!(pwm::pulse_us_to_duty(1000, 2500, 400), 1000);
    }
    #[test]
    fn crc_empty() {
        assert_eq!(am32_onewire::blheli_crc16(&[]), 0);
    }
    #[test]
    fn eeprom_bad() {
        assert!(!am32_onewire::is_valid_am32_eeprom(&[0; 192]));
    }
    #[test]
    fn adc_raw() {
        assert!((power_adc::raw_to_volts(4095) - 3.3).abs() < 0.001);
    }
    #[test]
    fn lpf() {
        assert_eq!(power_adc::lpf_step(0., 2., 0.5), 1.);
    }
    #[test]
    fn sd_mode() {
        assert_eq!(sdlog::SdLogMode::RamOnly, sdlog::SdLogMode::RamOnly);
    }
}
