//! 启动参数：从 FRAM 载入、按探测结果写入硬件 ID、回存并发布给全系统。

use core::sync::atomic::Ordering;

use embassy_stm32::gpio::Output;
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{peripherals, Peri};
use embassy_time::Instant;
use rp_params::{devid, CoreParams, ExtendedParams};

use super::sensors::ProbeReport;
use crate::board_state::{HwSummary, FRAM_SAVE_SEQ, HW_SUMMARY, SHARED_EXT_PARAMS, SHARED_PARAMS};
use crate::power_adc::{self, X7PowerAdc};
use crate::{fram, periph, rt_loop, safety_buzzer};

pub(super) struct FramStore {
    pub(super) dev: fram::Fram32k<'static>,
    pub(super) id_ok: bool,
    pub(super) load_tag: &'static str,
}

/// 打开 SPI2 FRAM 并载入参数；读不到时用默认值。
pub(super) async fn load_from_fram(
    spi: Peri<'static, peripherals::SPI2>,
    sck: Peri<'static, peripherals::PI1>,
    mosi: Peri<'static, peripherals::PI3>,
    miso: Peri<'static, peripherals::PI2>,
    cs: Output<'static>,
) -> (FramStore, CoreParams) {
    let mut cfg = SpiConfig::default();
    cfg.mode = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    cfg.frequency = Hertz(8_000_000);
    let spi2 = Spi::new_blocking(spi, sck, mosi, miso, cfg);
    let mut dev = fram::Fram32k::new(spi2, cs);
    let rdid = dev.read_id().unwrap_or([0u8; 9]);
    let id_ok = fram::Fram32k::is_fm25v02_id(&rdid);
    let mut boot_params = CoreParams::const_default();
    let load_tag = match dev.load_params(&mut boot_params) {
        Ok(rep) => {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
            "LOADED"
        }
        Err(_) => "DEFAULTS",
    };
    *SHARED_PARAMS.lock().await = boot_params;
    let mut boot_ext_params = ExtendedParams::default();
    let _ = dev.load_extended_params(&mut boot_ext_params);
    *SHARED_EXT_PARAMS.lock().await = boot_ext_params;
    (
        FramStore {
            dev,
            id_ok,
            load_tag,
        },
        boot_params,
    )
}

/// 应用安全开关 / 蜂鸣器 / 电源标定参数，并取一次开机电源读数。
pub(super) fn start_power_monitor(
    params: &CoreParams,
    adc: Peri<'static, peripherals::ADC1>,
    pa0: Peri<'static, peripherals::PA0>,
    pa1: Peri<'static, peripherals::PA1>,
    pc5: Peri<'static, peripherals::PC5>,
    pc1: Peri<'static, peripherals::PC1>,
    pb1: Peri<'static, peripherals::PB1>,
) -> (X7PowerAdc<'static>, power_adc::PowerReadings) {
    safety_buzzer::set_safety_engaged(params.brd_safety_deflt);
    safety_buzzer::set_buzzer_types(params.ntf_buzz_types);
    power_adc::set_power_calibration(
        params.batt_volt_mult,
        params.batt_amp_pervlt,
        params.batt_amp_offset,
    );
    let mut dev = X7PowerAdc::new(adc, pa0, pa1, pc5, pc1, pb1);
    let boot_pwr = dev.sample(
        params.batt_volt_mult,
        params.batt_amp_pervlt,
        params.batt_amp_offset,
        Instant::now().as_micros(),
    );
    power_adc::publish_power_readings(boot_pwr);
    (dev, boot_pwr)
}

/// 写入板型、序列号、启动次数与各传感器 `DEVID`。
pub(super) fn stamp_hardware_ids(
    params: &mut CoreParams,
    probe: &ProbeReport,
    uid_words: (u32, u32, u32),
) {
    let spi_id = |present: bool, bus: u8, cs: u8, devtype| {
        if present {
            devid::make_devid(devid::BUS_TYPE_SPI, bus, cs, devtype)
        } else {
            0
        }
    };
    let imu = &probe.imu;
    params.brd_type = devid::AP_HW_CUAV_X7_PRO;
    params.brd_serial_num = uid_words.0 & 0x00FF_FFFF;
    params.stat_bootcnt = params.stat_bootcnt.saturating_add(1);
    if params.sysid_thismav == 0 {
        params.sysid_thismav = 1;
    }
    params.ins_acc_id = spi_id(imu.icm42688_ok, 4, 0, devid::DEVTYPE_INS_ICM42688);
    params.ins_gyr_id = params.ins_acc_id;
    params.ins_acc2_id = spi_id(imu.icm20689_1_ok, 1, 0, devid::DEVTYPE_INS_ICM20689);
    params.ins_gyr2_id = params.ins_acc2_id;
    params.ins_acc3_id = spi_id(imu.icm20689_2_ok, 6, 0, devid::DEVTYPE_INS_ICM20689);
    params.ins_gyr3_id = params.ins_acc3_id;
    params.baro1_devid = spi_id(imu.baro_ok, 4, 1, devid::DEVTYPE_BARO_MS5611);
    params.baro2_devid = spi_id(imu.baro2_ok, 6, 1, devid::DEVTYPE_BARO_MS5611);

    let mut mag_ids = [0u32; 3];
    let mut mag_n = 0usize;
    if probe.rm3100.spi1_ok {
        mag_ids[mag_n] = devid::make_devid(devid::BUS_TYPE_SPI, 1, 1, devid::DEVTYPE_RM3100);
        mag_n += 1;
    }
    if probe.rm3100.spi2_ok && mag_n < 3 {
        mag_ids[mag_n] = devid::make_devid(devid::BUS_TYPE_SPI, 2, 1, devid::DEVTYPE_RM3100);
        mag_n += 1;
    }
    if mag_n < 3 {
        match probe.i2c_mag_kind {
            periph::I2cCompassKind::Ist8310 => {
                mag_ids[mag_n] =
                    devid::make_devid(devid::BUS_TYPE_I2C, 3, 0x0E, devid::DEVTYPE_IST8310);
            }
            periph::I2cCompassKind::Qmc5883l => {
                mag_ids[mag_n] =
                    devid::make_devid(devid::BUS_TYPE_I2C, 3, 0x0D, devid::DEVTYPE_QMC5883L);
            }
            periph::I2cCompassKind::None => {}
        }
    }
    params.compass_dev_id = mag_ids[0];
    params.compass_dev_id2 = mag_ids[1];
    params.compass_dev_id3 = mag_ids[2];
    params.compass_prio1_id = mag_ids[0];
    params.log_backend_type = 1;
}

/// 回存参数到 FRAM，并发布硬件摘要。
pub(super) async fn persist_and_publish(
    fram: &mut FramStore,
    params: &CoreParams,
    probe: &ProbeReport,
    uid_words: (u32, u32, u32),
) {
    *SHARED_PARAMS.lock().await = *params;
    let saved_ok = if let Ok(rep) = fram.dev.save_params(params) {
        FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
        let ext = *SHARED_EXT_PARAMS.lock().await;
        let _ = fram.dev.save_extended_params(&ext);
        true
    } else {
        rt_loop::push_status_event(3, "FRAM save failed");
        false
    };
    let fram_working = fram.id_ok || fram.load_tag == "LOADED" || saved_ok;
    HW_SUMMARY.lock(|c| {
        c.set(HwSummary {
            uid_words,
            icm42688_ok: probe.imu.icm42688_ok,
            icm20689_1_ok: probe.imu.icm20689_1_ok,
            icm20689_2_ok: probe.imu.icm20689_2_ok,
            baro1_ok: probe.imu.baro_ok,
            baro2_ok: probe.imu.baro2_ok,
            rm3100_spi1_ok: probe.rm3100.spi1_ok,
            rm3100_spi2_ok: probe.rm3100.spi2_ok,
            i2c_mag_kind: match probe.i2c_mag_kind {
                periph::I2cCompassKind::None => 0,
                periph::I2cCompassKind::Ist8310 => 1,
                periph::I2cCompassKind::Qmc5883l => 2,
            },
            fram_ok: fram_working,
        });
    });
}
