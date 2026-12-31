//! 真机传感器采集：SPI4 / SPI1 / SPI6 三总线并行 DMA，以及 MS5611、SPI1 RM3100 采样。

use embassy_futures::join::join3;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::mode::Master;
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use rp_drivers::ms5611::{self, CMD_ADC_READ, CMD_CONVERT_D1_4096, CMD_CONVERT_D2_4096};
use rp_drivers::{rm3100, SensorRotation};

use super::shared::{AxiSpiDmaBuf, Sram4Spi6BdmaBuf};

pub struct RtSensors {
    pub spi4: Spi<'static, Async, Master>,
    pub cs_icm42688: Output<'static>,
    pub cs_ms5611_imu: Output<'static>,
    pub icm42688_ok: bool,
    pub baro_ok: bool,

    pub spi1: Spi<'static, Async, Master>,
    pub cs_icm20689_1: Output<'static>,
    pub cs_rm3100: Option<Output<'static>>,
    pub icm20689_1_ok: bool,
    pub rm3100_ok: bool,

    pub spi6: Spi<'static, Async, Master>,
    pub cs_icm20689_2: Output<'static>,
    pub icm20689_2_ok: bool,
}

/// 启动首次 MS5611 D1 转换。
pub(super) async fn start_baro_conversion(sensors: &mut RtSensors, axi: &mut AxiSpiDmaBuf) {
    if sensors.baro_ok {
        axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
        sensors.cs_ms5611_imu.set_low();
        let _ = sensors.spi4.write(&axi.spi4_baro_tx[..1]).await;
        sensors.cs_ms5611_imu.set_high();
    }
}

/// 三总线并行读取 IMU 原始帧，返回各路 DMA 传输是否成功。
pub(super) async fn read_imu_bursts(
    sensors: &mut RtSensors,
    axi: &mut AxiSpiDmaBuf,
    sram4: &mut Sram4Spi6BdmaBuf,
) -> (bool, bool, bool) {
    let icm42688_ok = sensors.icm42688_ok;
    let icm20689_1_ok = sensors.icm20689_1_ok;
    let icm20689_2_ok = sensors.icm20689_2_ok;

    let spi4_fut = async {
        if icm42688_ok {
            sensors.cs_icm42688.set_low();
            let ok = sensors
                .spi4
                .transfer(&mut axi.spi4_rx[..15], &axi.spi4_tx[..15])
                .await
                .is_ok();
            sensors.cs_icm42688.set_high();
            ok
        } else {
            false
        }
    };
    let spi1_fut = async {
        if icm20689_1_ok {
            sensors.cs_icm20689_1.set_low();
            let ok = sensors
                .spi1
                .transfer(&mut axi.spi1_rx[..15], &axi.spi1_tx[..15])
                .await
                .is_ok();
            sensors.cs_icm20689_1.set_high();
            ok
        } else {
            false
        }
    };
    let spi6_fut = async {
        if icm20689_2_ok {
            sensors.cs_icm20689_2.set_low();
            let ok = sensors
                .spi6
                .transfer(&mut sram4.rx[..15], &sram4.tx[..15])
                .await
                .is_ok();
            sensors.cs_icm20689_2.set_high();
            ok
        } else {
            false
        }
    };

    join3(spi4_fut, spi1_fut, spi6_fut).await
}

/// MS5611 D1/D2 交替转换状态机；凑齐一对原始值时返回。
#[derive(Default)]
pub(super) struct BaroSampler {
    pending_d1: u32,
}

impl BaroSampler {
    pub(super) async fn poll(
        &mut self,
        sensors: &mut RtSensors,
        axi: &mut AxiSpiDmaBuf,
        loop_count: u32,
    ) -> Option<(u32, u32)> {
        if !sensors.baro_ok {
            return None;
        }
        let mut pair = None;
        let phase = loop_count % 80;
        if phase == 40 {
            axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors
                .spi4
                .transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4])
                .await;
            sensors.cs_ms5611_imu.set_high();
            self.pending_d1 = ms5611::parse_adc_24(&[
                axi.spi4_baro_rx[1],
                axi.spi4_baro_rx[2],
                axi.spi4_baro_rx[3],
            ]);
            axi.spi4_baro_tx[0] = CMD_CONVERT_D2_4096;
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors.spi4.write(&axi.spi4_baro_tx[..1]).await;
            sensors.cs_ms5611_imu.set_high();
        } else if phase == 0 {
            axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors
                .spi4
                .transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4])
                .await;
            sensors.cs_ms5611_imu.set_high();
            let d2 = ms5611::parse_adc_24(&[
                axi.spi4_baro_rx[1],
                axi.spi4_baro_rx[2],
                axi.spi4_baro_rx[3],
            ]);
            axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors.spi4.write(&axi.spi4_baro_tx[..1]).await;
            sensors.cs_ms5611_imu.set_high();
            if self.pending_d1 > 0 && d2 > 0 {
                pair = Some((self.pending_d1, d2));
            }
        }
        pair
    }
}

/// 兼容早期批次 SPI1 RM3100（50 Hz = 每 80 拍），返回 `(uT, mGauss)`。
pub(super) async fn poll_spi1_mag(
    sensors: &mut RtSensors,
    axi: &mut AxiSpiDmaBuf,
    loop_count: u32,
) -> Option<([f32; 3], [f32; 3])> {
    let mut sample = None;
    if sensors.rm3100_ok && loop_count % 80 == 20 {
        if let Some(cs_rm) = sensors.cs_rm3100.as_mut() {
            axi.spi1_mag_tx[0] = rm3100::REG_STATUS | 0x80;
            axi.spi1_mag_tx[1] = 0;
            let spi_mode3 = SpiMode {
                polarity: Polarity::IdleHigh,
                phase: Phase::CaptureOnSecondTransition,
            };
            let mut spi1_slow_cfg = SpiConfig::default();
            spi1_slow_cfg.mode = spi_mode3;
            spi1_slow_cfg.frequency = Hertz(1_000_000);
            let _ = sensors.spi1.set_config(&spi1_slow_cfg);
            cs_rm.set_low();
            let _ = sensors
                .spi1
                .transfer(&mut axi.spi1_mag_rx[..2], &axi.spi1_mag_tx[..2])
                .await;
            cs_rm.set_high();
            let mut spi1_fast_cfg = SpiConfig::default();
            spi1_fast_cfg.mode = spi_mode3;
            spi1_fast_cfg.frequency = Hertz(8_000_000);
            let _ = sensors.spi1.set_config(&spi1_fast_cfg);
            if (axi.spi1_mag_rx[1] & rm3100::STATUS_DRDY_BIT) != 0 {
                axi.spi1_mag_tx[0] = rm3100::REG_MX2 | 0x80;
                axi.spi1_mag_tx[1..10].fill(0);
                let _ = sensors.spi1.set_config(&spi1_slow_cfg);
                cs_rm.set_low();
                let _ = sensors
                    .spi1
                    .transfer(&mut axi.spi1_mag_rx[..10], &axi.spi1_mag_tx[..10])
                    .await;
                cs_rm.set_high();
                let _ = sensors.spi1.set_config(&spi1_fast_cfg);
                let raw9: &[u8; 9] = axi.spi1_mag_rx[1..10].try_into().unwrap();
                let raw_ut =
                    rm3100::parse_raw_9_ut(raw9, rm3100::DEFAULT_CYCLE_COUNT, SensorRotation::None);
                let raw_mg = rm3100::parse_raw_9_mgauss(
                    raw9,
                    rm3100::DEFAULT_CYCLE_COUNT,
                    SensorRotation::None,
                );
                sample = Some((raw_ut, raw_mg));
            }
        }
    }
    sample
}
