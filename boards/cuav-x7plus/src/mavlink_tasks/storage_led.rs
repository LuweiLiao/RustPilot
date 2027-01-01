//! 存储与指示类后台任务：SD 黑匣子、FRAM 参数持久化（含共享 SPI2 的磁罗盘）、AM32 EEPROM、RGB 灯。

use core::sync::atomic::Ordering;

use embassy_futures::select::{select, Either};
use embassy_stm32::gpio::{Output, OutputOpenDrain};
use embassy_stm32::peripherals;
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity};
use embassy_stm32::time::Hertz;
use embassy_time::{Instant, Timer};
use rp_drivers::{rm3100, SensorRotation};

use crate::board_state::*;
use crate::{fram, periph, rt_loop, sdlog};

#[embassy_executor::task]
pub(crate) async fn rgb_notify_task(
    mut r: OutputOpenDrain<'static>,
    mut g: OutputOpenDrain<'static>,
    mut b: OutputOpenDrain<'static>,
) -> ! {
    let set_rgb = |r: &mut OutputOpenDrain<'static>,
                   g: &mut OutputOpenDrain<'static>,
                   b: &mut OutputOpenDrain<'static>,
                   on_r: bool,
                   on_g: bool,
                   on_b: bool| {
        if on_r {
            r.set_low();
        } else {
            r.set_high();
        }
        if on_g {
            g.set_low();
        } else {
            g.set_high();
        }
        if on_b {
            b.set_low();
        } else {
            b.set_high();
        }
    };

    let mut phase: u8 = 0;
    loop {
        let st = STATUS.led_state.load(Ordering::Relaxed);
        match st {
            0 => {
                match phase % 3 {
                    0 => set_rgb(&mut r, &mut g, &mut b, true, false, false),
                    1 => set_rgb(&mut r, &mut g, &mut b, false, false, true),
                    _ => set_rgb(&mut r, &mut g, &mut b, false, true, false),
                }
                Timer::after_millis(120).await;
            }
            1 => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, on, on, false);
                Timer::after_millis(150).await;
            }
            2 => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, false, false, on);
                Timer::after_millis(500).await;
            }
            3 => {
                set_rgb(&mut r, &mut g, &mut b, false, true, false);
                Timer::after_millis(250).await;
            }
            _ => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, on, false, false);
                Timer::after_millis(120).await;
            }
        }
        phase = phase.wrapping_add(1);
    }
}

/// 32 KiB FRAM 参数持久化 + 可选 SPI2 板载 RM3100 50 Hz 磁罗盘共享总线任务
#[embassy_executor::task]
pub(crate) async fn fram_and_spi2_mag_task(
    mut fram_dev: fram::Fram32k<'static>,
    mut spi2_rm3100_cs: Option<Output<'static>>,
) -> ! {
    let spi_mode3 = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    let mut cfg_8m = SpiConfig::default();
    cfg_8m.mode = spi_mode3;
    cfg_8m.frequency = Hertz(8_000_000);
    let mut cfg_1m = SpiConfig::default();
    cfg_1m.mode = spi_mode3;
    cfg_1m.frequency = Hertz(1_000_000);

    let mut mag10 = [0u8; 10];
    loop {
        if spi2_rm3100_cs.is_none() {
            let new_params = STORAGE.fram_save.wait().await;
            match fram_dev.save_params(&new_params) {
                Ok(rep) => {
                    STORAGE.fram_save_seq.store(rep.seq, Ordering::Relaxed);
                }
                Err(_) => rt_loop::push_status_event(3, "FRAM save failed"),
            }
            let ext = *PARAMS.ext.lock().await;
            if fram_dev.save_extended_params(&ext).is_err() {
                rt_loop::push_status_event(3, "FRAM save failed");
            }
        } else {
            match select(STORAGE.fram_save.wait(), Timer::after_millis(20)).await {
                Either::First(new_params) => {
                    let _ = fram_dev.spi_mut().set_config(&cfg_8m);
                    match fram_dev.save_params(&new_params) {
                        Ok(rep) => {
                            STORAGE.fram_save_seq.store(rep.seq, Ordering::Relaxed);
                        }
                        Err(_) => rt_loop::push_status_event(3, "FRAM save failed"),
                    }
                    let ext = *PARAMS.ext.lock().await;
                    if fram_dev.save_extended_params(&ext).is_err() {
                        rt_loop::push_status_event(3, "FRAM save failed");
                    }
                }
                Either::Second(()) => {
                    if let Some(cs_rm) = spi2_rm3100_cs.as_mut() {
                        let spi = fram_dev.spi_mut();
                        let _ = spi.set_config(&cfg_1m);
                        let st = rp_hal_stm32::boot::spi_read_reg(spi, cs_rm, rm3100::REG_STATUS);
                        if (st & rm3100::STATUS_DRDY_BIT) != 0 {
                            rp_hal_stm32::boot::spi_read_burst(
                                spi,
                                cs_rm,
                                rm3100::REG_MX2,
                                &mut mag10,
                            );
                            let raw9: &[u8; 9] = mag10[1..10].try_into().unwrap();
                            let ut = rm3100::parse_raw_9_ut(
                                raw9,
                                rm3100::DEFAULT_CYCLE_COUNT,
                                SensorRotation::None,
                            );
                            let mg = rm3100::parse_raw_9_mgauss(
                                raw9,
                                rm3100::DEFAULT_CYCLE_COUNT,
                                SensorRotation::None,
                            );
                            rt_loop::publish_ext_mag(
                                ut,
                                [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                                Instant::now().as_micros(),
                            );
                        }
                        let _ = spi.set_config(&cfg_8m);
                    }
                }
            }
        }
    }
}

#[embassy_executor::task]
pub(crate) async fn blackbox_sd_task(
    sdmmc1: embassy_stm32::Peri<'static, peripherals::SDMMC1>,
    pc12: embassy_stm32::Peri<'static, peripherals::PC12>,
    pd2: embassy_stm32::Peri<'static, peripherals::PD2>,
    pc8: embassy_stm32::Peri<'static, peripherals::PC8>,
    pc9: embassy_stm32::Peri<'static, peripherals::PC9>,
    pc10: embassy_stm32::Peri<'static, peripherals::PC10>,
    pc11: embassy_stm32::Peri<'static, peripherals::PC11>,
) {
    let mut sdmmc = sdlog::create_sdmmc1(sdmmc1, crate::Irqs, pc12, pd2, pc8, pc9, pc10, pc11);
    let mut session = sdlog::SdLogSession::init_default(&mut sdmmc).await;
    STORAGE
        .sd_mode_card
        .store(session.is_sd_ready(), Ordering::Relaxed);

    // 若成功挂载 FAT32 卡，立即刷出完整开机头（FMT + 248 PARM + MSG）并尝试加载卡上 `/APM/SCRIPTS/MAIN.WSM`
    if session.is_sd_ready() {
        for _ in 0..32 {
            let next_sec = {
                let mut bb = BLACKBOX.lock().await;
                let mut sec = [0u8; 512];
                bb.drain_block_512(&mut sec).then_some(sec)
            };
            let Some(sec) = next_sec else {
                break;
            };
            if !session.write_sector_512(&sec).await {
                break;
            }
        }
        session.sync_metadata_if_dirty().await;
        STORAGE
            .sd_mode_card
            .store(session.is_sd_ready(), Ordering::Relaxed);

        let mut wasm_buf = [0u8; 4096];
        if let Some(n) = session.try_read_boot_wasm_script(&mut wasm_buf).await {
            if n >= 8 && &wasm_buf[0..4] == b"\0asm" {
                let rev = {
                    let mut bb = BLACKBOX.lock().await;
                    let _ = bb.set_script_bytes(&wasm_buf[..n]);
                    bb.script_revision()
                };
                periph::notify_wasm_hot_reload(rev);
            }
        }
    }

    let mut sample_count: u32 = 0;
    loop {
        let s = rt_loop::recv_blackbox().await;
        sample_count = sample_count.wrapping_add(1);

        {
            let mut bb = BLACKBOX.lock().await;
            bb.log_att(s.time_us, 0.0, s.roll_deg, 0.0, s.pitch_deg, 0.0, s.yaw_deg);
            bb.log_imu(s.time_us, s.gyro, s.accel, u32::from(s.active_imu));
            if sample_count.is_multiple_of(2) {
                bb.log_baro(s.time_us, s.alt_m, s.pressure_pa, s.baro_temp_cdeg);
                bb.log_mag(s.time_us, s.mag_mgauss);
                bb.log_rcou(s.time_us, &s.pwm_us);
            }
            if sample_count.is_multiple_of(5) {
                bb.log_xkf1(s.time_us, [s.roll_deg, s.pitch_deg, s.yaw_deg], s.vel_ned);
                bb.log_vibe(s.time_us, s.vibe_mps2, s.clip_count);
            }
            if !session.is_sd_ready() {
                bb.clear_sd_stage();
            }
        }

        if session.is_sd_ready() {
            for _ in 0..4 {
                let next_sec = {
                    let mut bb = BLACKBOX.lock().await;
                    let mut sec = [0u8; 512];
                    bb.drain_block_512(&mut sec).then_some(sec)
                };
                let Some(sec) = next_sec else {
                    break;
                };
                if !session.write_sector_512(&sec).await {
                    break;
                }
            }
            if sample_count.is_multiple_of(100) {
                session.sync_metadata_if_dirty().await;
            }
            STORAGE
                .sd_mode_card
                .store(session.is_sd_ready(), Ordering::Relaxed);
        }
    }
}

#[cfg(not(feature = "renode-sim"))]
#[embassy_executor::task]
pub(crate) async fn am32_esc_param_task() -> ! {
    loop {
        let job = ESC4WAY.param_job.wait().await;
        ESC4WAY.param_busy.store(true, Ordering::Release);
        crate::am32_esc::run_am32_eeprom_job(
            job,
            !rt_loop::read_snapshot().armed
                && !rt_loop::read_snapshot().motor_test_active
                && !rp_hal_stm32::safety_buzzer::is_safety_engaged(),
            rt_loop::set_esc_passthrough_request,
            rt_loop::is_esc_passthrough_active,
            |sev, text| {
                push_statustext(sev, text);
            },
        )
        .await;
        ESC4WAY.param_busy.store(false, Ordering::Release);
    }
}
