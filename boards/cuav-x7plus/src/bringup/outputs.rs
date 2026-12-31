//! 按 `MOT_PWM_TYPE` 选择电机输出级：DShot150/300/600 或 400 Hz PWM。

use embassy_stm32::{peripherals, Peri};
use rp_drivers::ext_sensors::dshot::DShotRate;

use crate::dshot_dma::X7DShotOutputs;
use crate::pwm::{X7AuxPwm, X7PwmOutputs};
use crate::rt_loop::X7OutputStage;

pub(super) struct OutputPins {
    pub(super) tim5: Peri<'static, peripherals::TIM5>,
    pub(super) ph10: Peri<'static, peripherals::PH10>,
    pub(super) ph11: Peri<'static, peripherals::PH11>,
    pub(super) ph12: Peri<'static, peripherals::PH12>,
    pub(super) pi0: Peri<'static, peripherals::PI0>,
    pub(super) dma1_ch0: Peri<'static, peripherals::DMA1_CH0>,
    pub(super) tim4: Peri<'static, peripherals::TIM4>,
    pub(super) pd12: Peri<'static, peripherals::PD12>,
    pub(super) pd13: Peri<'static, peripherals::PD13>,
    pub(super) pd14: Peri<'static, peripherals::PD14>,
    pub(super) pd15: Peri<'static, peripherals::PD15>,
}

/// 返回输出级与开机报告里的描述文字。
pub(super) fn new_output_stage(
    mot_pwm_type: u8,
    p: OutputPins,
) -> (X7OutputStage<'static>, &'static str) {
    let dshot_rate = match mot_pwm_type {
        4 => Some(DShotRate::DShot150),
        5 => Some(DShotRate::DShot300),
        6 => Some(DShotRate::DShot600),
        _ => None,
    };
    let Some(rate) = dshot_rate else {
        let pwm_out = X7PwmOutputs::new(
            p.tim5, p.ph10, p.ph11, p.ph12, p.pi0, p.tim4, p.pd12, p.pd13, p.pd14, p.pd15,
        );
        return (
            X7OutputStage::Pwm(pwm_out),
            "TIM5 M1..M4 @ 400Hz (1000us) | TIM4 M5..M8 @ 50Hz (1500us)",
        );
    };
    let dshot = X7DShotOutputs::new(p.tim5, p.ph10, p.ph11, p.ph12, p.pi0, p.dma1_ch0, rate);
    let aux = X7AuxPwm::new(p.tim4, p.pd12, p.pd13, p.pd14, p.pd15);
    let desc = match rate {
        DShotRate::DShot150 => "TIM5+DMA1_CH0 DShot150 | TIM4 M5..M8 @ 50Hz",
        DShotRate::DShot300 => "TIM5+DMA1_CH0 DShot300 | TIM4 M5..M8 @ 50Hz",
        DShotRate::DShot600 => "TIM5+DMA1_CH0 DShot600 | TIM4 M5..M8 @ 50Hz",
    };
    (
        X7OutputStage::DShot {
            dshot,
            aux,
            last_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
        },
        desc,
    )
}
