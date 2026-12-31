//! 传感器 SPI / I2C 总线建立与器件探测、初始化。

use embassy_stm32::gpio::Output;
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::spi::mode::Master;
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{peripherals, Peri};
use embassy_time::Timer;
use rp_drivers::ms5611::Ms5611Prom;
use rp_drivers::{icm20689, icm42688p, rm3100};

use crate::{fram, periph, Irqs};

/// 全部传感器片选与总线工作在 SPI Mode 3。
fn mode3_config(hz: u32) -> SpiConfig {
    let mut cfg = SpiConfig::default();
    cfg.mode = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    cfg.frequency = Hertz(hz);
    cfg
}

pub(super) fn new_spi4(
    spi: Peri<'static, peripherals::SPI4>,
    sck: Peri<'static, peripherals::PE2>,
    mosi: Peri<'static, peripherals::PE6>,
    miso: Peri<'static, peripherals::PE13>,
    tx_dma: Peri<'static, peripherals::DMA1_CH1>,
    rx_dma: Peri<'static, peripherals::DMA1_CH2>,
) -> Spi<'static, Async, Master> {
    Spi::new(
        spi,
        sck,
        mosi,
        miso,
        tx_dma,
        rx_dma,
        Irqs,
        mode3_config(8_000_000),
    )
}

pub(super) fn new_spi1(
    spi: Peri<'static, peripherals::SPI1>,
    sck: Peri<'static, peripherals::PG11>,
    mosi: Peri<'static, peripherals::PD7>,
    miso: Peri<'static, peripherals::PA6>,
    tx_dma: Peri<'static, peripherals::DMA1_CH3>,
    rx_dma: Peri<'static, peripherals::DMA1_CH4>,
) -> Spi<'static, Async, Master> {
    Spi::new(
        spi,
        sck,
        mosi,
        miso,
        tx_dma,
        rx_dma,
        Irqs,
        mode3_config(1_000_000),
    )
}

pub(super) fn new_spi6(
    spi: Peri<'static, peripherals::SPI6>,
    sck: Peri<'static, peripherals::PG13>,
    mosi: Peri<'static, peripherals::PA7>,
    miso: Peri<'static, peripherals::PG12>,
    tx_dma: Peri<'static, peripherals::BDMA_CH0>,
    rx_dma: Peri<'static, peripherals::BDMA_CH1>,
) -> Spi<'static, Async, Master> {
    Spi::new(
        spi,
        sck,
        mosi,
        miso,
        tx_dma,
        rx_dma,
        Irqs,
        mode3_config(8_000_000),
    )
}

/// 三条传感器总线及其上 IMU / 气压计的片选。
pub(super) struct SensorBuses {
    pub(super) spi4: Spi<'static, Async, Master>,
    pub(super) cs_icm42688: Output<'static>,
    pub(super) cs_ms5611_imu: Output<'static>,
    pub(super) spi1: Spi<'static, Async, Master>,
    pub(super) cs_icm20689_1: Output<'static>,
    pub(super) spi6: Spi<'static, Async, Master>,
    pub(super) cs_icm20689_2: Output<'static>,
}

pub(super) struct ImuBaroReport {
    pub(super) icm42688_id: u8,
    pub(super) icm42688_ok: bool,
    pub(super) icm20689_1_id: u8,
    pub(super) icm20689_1_ok: bool,
    pub(super) icm20689_2_id: u8,
    pub(super) icm20689_2_ok: bool,
    pub(super) baro_prom: Ms5611Prom,
    pub(super) baro_ok: bool,
    pub(super) baro2_ok: bool,
}

#[derive(Copy, Clone)]
pub(super) struct Rm3100Report {
    pub(super) spi1_rev: u8,
    pub(super) spi1_ok: bool,
    pub(super) spi2_rev: u8,
    pub(super) spi2_ok: bool,
}

/// RM3100 探测结果，以及片选交给实时环 (SPI1) 还是 FRAM 任务 (SPI2)。
pub(super) struct Rm3100Probe {
    pub(super) report: Rm3100Report,
    pub(super) rt_cs: Option<Output<'static>>,
    pub(super) spi2_cs: Option<Output<'static>>,
}

pub(super) struct ProbeReport {
    pub(super) imu: ImuBaroReport,
    pub(super) rm3100: Rm3100Report,
    pub(super) i2c_mag_kind: periph::I2cCompassKind,
}

impl ProbeReport {
    pub(super) fn any_imu_ok(&self) -> bool {
        self.imu.icm42688_ok || self.imu.icm20689_1_ok || self.imu.icm20689_2_ok
    }
}

async fn init_icm20689(spi: &mut Spi<'static, Async, Master>, cs: &mut Output<'static>) {
    for cmd in icm20689::INIT_SEQ_HIGHRATE {
        rp_hal_stm32::boot::spi_write_reg(spi, cs, cmd.reg, cmd.val);
        if cmd.delay_ms > 0 {
            Timer::after_millis(cmd.delay_ms as u64).await;
        }
    }
}

pub(super) async fn probe_imu_baro(
    buses: &mut SensorBuses,
    cs_ms5611_board: &mut Output<'static>,
) -> ImuBaroReport {
    let icm42688_id = rp_hal_stm32::boot::spi_read_reg(
        &mut buses.spi4,
        &mut buses.cs_icm42688,
        icm42688p::REG_WHO_AM_I,
    );
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_4KHZ {
            rp_hal_stm32::boot::spi_write_reg(
                &mut buses.spi4,
                &mut buses.cs_icm42688,
                cmd.reg,
                cmd.val,
            );
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }
    let icm20689_1_id = rp_hal_stm32::boot::spi_read_reg(
        &mut buses.spi1,
        &mut buses.cs_icm20689_1,
        icm20689::REG_WHO_AM_I,
    );
    let icm20689_1_ok = icm20689_1_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_1_ok {
        init_icm20689(&mut buses.spi1, &mut buses.cs_icm20689_1).await;
    }
    let icm20689_2_id = rp_hal_stm32::boot::spi_read_reg(
        &mut buses.spi6,
        &mut buses.cs_icm20689_2,
        icm20689::REG_WHO_AM_I,
    );
    let icm20689_2_ok = icm20689_2_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_2_ok {
        init_icm20689(&mut buses.spi6, &mut buses.cs_icm20689_2).await;
    }
    let ms5611_imu_raw =
        rp_hal_stm32::boot::probe_ms5611_prom(&mut buses.spi4, &mut buses.cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_imu_raw);
    let baro_ok = baro_prom.verify_crc4();
    let ms5611_brd_raw = rp_hal_stm32::boot::probe_ms5611_prom(&mut buses.spi6, cs_ms5611_board);
    let _ = buses.spi4.set_config(&mode3_config(8_000_000));
    ImuBaroReport {
        icm42688_id,
        icm42688_ok,
        icm20689_1_id,
        icm20689_1_ok,
        icm20689_2_id,
        icm20689_2_ok,
        baro_prom,
        baro_ok,
        baro2_ok: Ms5611Prom::from_raw(ms5611_brd_raw).verify_crc4(),
    }
}

/// 早期批次的 RM3100 挂在 SPI1，之后挪到与 FRAM 共用的 SPI2。
pub(super) async fn probe_rm3100(
    spi1: &mut Spi<'static, Async, Master>,
    fram_dev: &mut fram::Fram32k<'static>,
    mut cs: Output<'static>,
) -> Rm3100Probe {
    let spi1_rev = rp_hal_stm32::boot::spi_read_reg(spi1, &mut cs, rm3100::REG_REVID);
    let spi1_ok = spi1_rev == rm3100::REVID_EXPECTED;
    let mut report = Rm3100Report {
        spi1_rev,
        spi1_ok,
        spi2_rev: 0,
        spi2_ok: false,
    };
    if spi1_ok {
        for cmd in rm3100::INIT_SEQ_CC200_75HZ {
            rp_hal_stm32::boot::spi_write_reg(spi1, &mut cs, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
        let _ = spi1.set_config(&mode3_config(8_000_000));
        return Rm3100Probe {
            report,
            rt_cs: Some(cs),
            spi2_cs: None,
        };
    }

    let _ = spi1.set_config(&mode3_config(8_000_000));
    let _ = fram_dev.spi_mut().set_config(&mode3_config(1_000_000)); // 1 MHz 探测 SPI2 RM3100
    report.spi2_rev =
        rp_hal_stm32::boot::spi_read_reg(fram_dev.spi_mut(), &mut cs, rm3100::REG_REVID);
    report.spi2_ok = report.spi2_rev == rm3100::REVID_EXPECTED;
    if report.spi2_ok {
        for cmd in rm3100::INIT_SEQ_CC200_75HZ {
            rp_hal_stm32::boot::spi_write_reg(fram_dev.spi_mut(), &mut cs, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }
    let _ = fram_dev.spi_mut().set_config(&mode3_config(8_000_000)); // 恢复 SPI2 8 MHz 给 FRAM
    let (rt_cs, spi2_cs) = if report.spi2_ok {
        (None, Some(cs))
    } else {
        (Some(cs), None)
    };
    Rm3100Probe {
        report,
        rt_cs,
        spi2_cs,
    }
}

pub(super) fn probe_compass(
    i2c: Peri<'static, peripherals::I2C3>,
    scl: Peri<'static, peripherals::PH7>,
    sda: Peri<'static, peripherals::PH8>,
) -> (
    I2c<'static, Blocking, embassy_stm32::i2c::Master>,
    periph::I2cCompassKind,
) {
    let mut cfg = I2cConfig::default();
    cfg.frequency = Hertz(400_000);
    let mut i2c3 = I2c::new_blocking(i2c, scl, sda, cfg);
    let kind = periph::probe_i2c_compass(&mut i2c3);
    (i2c3, kind)
}
