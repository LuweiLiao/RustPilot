//! Renode STM32H743 联合仿真的传感器采集：只有 SPI4 上的合成 IMU / 气压，使用阻塞传输。

use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::mode::Master;
use embassy_stm32::spi::Spi;
use rp_drivers::ms5611::{self, CMD_ADC_READ, CMD_CONVERT_D1_4096, CMD_CONVERT_D2_4096};

use super::shared::{AxiSpiDmaBuf, Sram4Spi6BdmaBuf};

pub struct RtSensors {
    pub spi4: Spi<'static, Blocking, Master>,
    pub cs_icm42688: Output<'static>,
    pub cs_ms5611_imu: Output<'static>,
    pub icm42688_ok: bool,
    pub baro_ok: bool,
}

pub(super) async fn start_baro_conversion(sensors: &mut RtSensors, axi: &mut AxiSpiDmaBuf) {
    if sensors.baro_ok {
        axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
        sensors.cs_ms5611_imu.set_low();
        let _ = sensors.spi4.blocking_write(&axi.spi4_baro_tx[..1]);
        sensors.cs_ms5611_imu.set_high();
    }
}

pub(super) async fn read_imu_bursts(
    sensors: &mut RtSensors,
    axi: &mut AxiSpiDmaBuf,
    _sram4: &mut Sram4Spi6BdmaBuf,
) -> (bool, bool, bool) {
    let ok4 = if sensors.icm42688_ok {
        sensors.cs_icm42688.set_low();
        let ok = sensors
            .spi4
            .blocking_transfer(&mut axi.spi4_rx[..15], &axi.spi4_tx[..15])
            .is_ok();
        sensors.cs_icm42688.set_high();
        ok
    } else {
        false
    };
    (ok4, false, false)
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
        let phase = loop_count % 20;
        if phase == 10 {
            axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors
                .spi4
                .blocking_transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4]);
            sensors.cs_ms5611_imu.set_high();
            self.pending_d1 = ms5611::parse_adc_24(&[
                axi.spi4_baro_rx[1],
                axi.spi4_baro_rx[2],
                axi.spi4_baro_rx[3],
            ]);
            axi.spi4_baro_tx[0] = CMD_CONVERT_D2_4096;
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors.spi4.blocking_write(&axi.spi4_baro_tx[..1]);
            sensors.cs_ms5611_imu.set_high();
        } else if phase == 0 {
            axi.spi4_baro_tx = [CMD_ADC_READ, 0, 0, 0];
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors
                .spi4
                .blocking_transfer(&mut axi.spi4_baro_rx[..4], &axi.spi4_baro_tx[..4]);
            sensors.cs_ms5611_imu.set_high();
            let d2 = ms5611::parse_adc_24(&[
                axi.spi4_baro_rx[1],
                axi.spi4_baro_rx[2],
                axi.spi4_baro_rx[3],
            ]);
            axi.spi4_baro_tx[0] = CMD_CONVERT_D1_4096;
            sensors.cs_ms5611_imu.set_low();
            let _ = sensors.spi4.blocking_write(&axi.spi4_baro_tx[..1]);
            sensors.cs_ms5611_imu.set_high();
            if self.pending_d1 > 0 && d2 > 0 {
                pair = Some((self.pending_d1, d2));
            }
        }
        pair
    }
}

/// 仿真模型没有 SPI1 磁罗盘。
pub(super) async fn poll_spi1_mag(
    _sensors: &mut RtSensors,
    _axi: &mut AxiSpiDmaBuf,
    _loop_count: u32,
) -> Option<([f32; 3], [f32; 3])> {
    None
}
