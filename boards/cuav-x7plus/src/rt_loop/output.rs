//! 统一执行器硬件输出级（普通 400Hz PWM 或 4 路 TIM5 DMA DShot150/300/600）。

use rp_bus::ActuatorCommand;
use rp_drivers::ext_sensors::dshot::{encode_frame, throttle_from_normalized, DShotRate};

use crate::dshot_dma::{X7DShotOutputs, DSHOT_CMD_MOTOR_STOP};
use crate::pwm::{X7AuxPwm, X7PwmOutputs};

#[allow(clippy::large_enum_variant)]
pub enum X7OutputStage<'d> {
    Pwm(X7PwmOutputs<'d>),
    DShot {
        dshot: X7DShotOutputs<'d>,
        aux: X7AuxPwm<'d>,
        last_us: [u16; 8],
    },
}

impl<'d> X7OutputStage<'d> {
    pub fn dshot_rate_khz(&self) -> u16 {
        match self {
            Self::Pwm(_) => 0,
            Self::DShot { dshot, .. } => match dshot.rate() {
                DShotRate::DShot150 => 150,
                DShotRate::DShot300 => 300,
                DShotRate::DShot600 => 600,
            },
        }
    }

    #[allow(dead_code)]
    pub const fn last_applied_us(&self) -> [u16; 8] {
        match self {
            Self::Pwm(p) => p.last_applied_us(),
            Self::DShot { last_us, .. } => *last_us,
        }
    }

    pub async fn apply_normal(&mut self, cmd: &ActuatorCommand, aux_override: [u16; 4]) {
        match self {
            Self::Pwm(p) => {
                if !cmd.armed && aux_override.iter().any(|&v| v > 0) {
                    let mut pwm8 = [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500];
                    for i in 0..4 {
                        if aux_override[i] > 0 {
                            pwm8[4 + i] = aux_override[i].clamp(800, 2200);
                        }
                    }
                    p.apply_motor_test_us(&pwm8);
                } else {
                    p.apply_command(cmd);
                }
            }
            Self::DShot {
                dshot,
                aux,
                last_us,
            } => {
                if !cmd.armed {
                    dshot.send_disarmed_stop(crate::Irqs).await;
                    let mut aux_us = [1500u16; 4];
                    for i in 0..4 {
                        if aux_override[i] > 0 {
                            aux_us[i] = aux_override[i].clamp(800, 2200);
                        }
                    }
                    aux.apply_us(aux_us);
                    *last_us = [
                        1000, 1000, 1000, 1000, aux_us[0], aux_us[1], aux_us[2], aux_us[3],
                    ];
                } else {
                    let mut norm4 = [0.0f32; 4];
                    for i in 0..4 {
                        let us = cmd.pwm_us[i].clamp(1000, 2000);
                        last_us[i] = us;
                        norm4[i] = ((us - 1000) as f32 * 0.001).clamp(0.0, 1.0);
                    }
                    dshot.send_motors(crate::Irqs, norm4, true, false).await;
                    let aux_us = [
                        cmd.pwm_us[4].clamp(1000, 2000),
                        cmd.pwm_us[5].clamp(1000, 2000),
                        cmd.pwm_us[6].clamp(1000, 2000),
                        cmd.pwm_us[7].clamp(1000, 2000),
                    ];
                    aux.apply_us(aux_us);
                    last_us[4..8].copy_from_slice(&aux_us);
                }
            }
        }
    }

    pub async fn apply_motor_test(&mut self, pwm16: &[u16; 16]) {
        let pwm8 = [
            pwm16[0].clamp(1000, 2000),
            pwm16[1].clamp(1000, 2000),
            pwm16[2].clamp(1000, 2000),
            pwm16[3].clamp(1000, 2000),
            pwm16[4].clamp(1000, 2000),
            pwm16[5].clamp(1000, 2000),
            pwm16[6].clamp(1000, 2000),
            pwm16[7].clamp(1000, 2000),
        ];
        match self {
            Self::Pwm(p) => p.apply_motor_test_us(&pwm8),
            Self::DShot {
                dshot,
                aux,
                last_us,
            } => {
                let mut frames = [0u16; 4];
                for i in 0..4 {
                    let cmd = if pwm8[i] > 1000 {
                        let norm = ((pwm8[i] - 1000) as f32 * 0.001).clamp(0.0, 1.0);
                        throttle_from_normalized(norm, true)
                    } else {
                        DSHOT_CMD_MOTOR_STOP
                    };
                    frames[i] = encode_frame(cmd, false, false);
                }
                dshot.send_raw_frames(crate::Irqs, frames).await;
                aux.apply_us([pwm8[4], pwm8[5], pwm8[6], pwm8[7]]);
                *last_us = pwm8;
            }
        }
    }

    pub async fn apply_am32_command(&mut self, motor_mask: u8, command: u16) -> bool {
        match self {
            Self::DShot { dshot, .. } => {
                dshot
                    .send_am32_command(crate::Irqs, motor_mask, command)
                    .await;
                true
            }
            Self::Pwm(_) => false,
        }
    }
}
