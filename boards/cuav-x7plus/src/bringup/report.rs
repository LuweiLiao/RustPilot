//! 开机硬件自检报告：打印到 UART7，并写入黑匣子头。

use core::fmt::Write as FmtWrite;
use core::sync::atomic::Ordering;

use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::Uart;
use heapless::String;
use rp_params::CoreParams;

use super::sensors::ProbeReport;
use super::uart_baud;
use crate::board_generated::BOARD_NAME;
use crate::board_state::{NotifyLedState, BLACKBOX, BOOT_REPORT, STATUS, STORAGE};
use crate::power_adc::PowerReadings;
use crate::uart_print;

pub(super) struct ReportInput<'a> {
    pub(super) uid_str: &'a str,
    pub(super) params: &'a CoreParams,
    pub(super) probe: &'a ProbeReport,
    pub(super) fram_ok: bool,
    pub(super) fram_load_tag: &'static str,
    pub(super) power: &'a PowerReadings,
    pub(super) output_desc: &'static str,
}

pub(super) fn build(input: &ReportInput<'_>) -> String<896> {
    let &ReportInput {
        uid_str,
        params,
        probe,
        fram_ok,
        fram_load_tag,
        power,
        output_desc,
    } = input;
    let imu = &probe.imu;
    let mut rep_str: String<896> = String::new();
    let _ = writeln!(
        rep_str,
        "\r\n=== RustPilot v1.0.0 | {} (Euler-Free SO3/SE3 | 248 Params | 4kHz P1 + 500Hz ESKF) ===\r\n\
         UID={} | BRD={} | BOOT={} | FRAM={} ({}, seq={}, PARAMS={})\r\n\
         [IMU ] ICM42688P=0x{:02X}(ID={}) | ICM20689#1=0x{:02X}(ID={}) | ICM20689#2=0x{:02X}(ID={})\r\n\
         [BARO] MS5611#1 crc4={}(ID={}) | MS5611#2 crc4={}(ID={})\r\n\
         [MAG ] SPI1_RM3100=0x{:02X} | SPI2_RM3100=0x{:02X} | I2C3={} | DEV_ID={}\r\n\
         [PWR ] 5V={:.2}V | 3V3={:.2}V | VServo={:.2}V | Batt={:.2}V ({}) | Safe={} | Buzz={}\r\n\
         [BUS ] RCIN=PB4(TIM3+DMA2)+UART8 | USART2=TELEM1_{}k | USART1=UBX_{}k | FDCAN1=1M | SDMMC1=FAT32\r\n\
         [OUT ] {}\r",
        BOARD_NAME,
        uid_str,
        params.brd_type,
        params.stat_bootcnt,
        if fram_ok { "FM25V02A" } else { "SPI2_FRAM" },
        fram_load_tag,
        STORAGE.fram_save_seq.load(Ordering::Relaxed),
        CoreParams::param_count(),
        imu.icm42688_id,
        params.ins_acc_id,
        imu.icm20689_1_id,
        params.ins_acc2_id,
        imu.icm20689_2_id,
        params.ins_acc3_id,
        imu.baro_ok as u8,
        params.baro1_devid,
        imu.baro2_ok as u8,
        params.baro2_devid,
        probe.rm3100.spi1_rev,
        probe.rm3100.spi2_rev,
        probe.i2c_mag_kind.as_str(),
        params.compass_dev_id,
        power.vdd_5v_v,
        power.vdd_3v3_v,
        power.vservo_v,
        power.batt_voltage_v,
        if power.batt_healthy { "BATT" } else { "USB" },
        params.brd_safety_deflt as u8,
        params.ntf_buzz_types,
        const { uart_baud("USART2") / 1000 },
        const { uart_baud("USART1") / 1000 },
        output_desc,
    );
    rep_str
}

/// 打印并保存报告，按 IMU 自检结果设置指示灯。
pub(super) async fn publish(
    dbg_uart: &mut Uart<'_, Blocking>,
    rep_str: &str,
    params: &CoreParams,
    imu_ok: bool,
) {
    uart_print(dbg_uart, rep_str);
    {
        let mut br = BOOT_REPORT.lock().await;
        br.clear();
        let _ = br.push_str(rep_str);
    }
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(rep_str);
        bb.write_boot_header(params, "RustPilot X7+ v0.8 MP-Full-Parity");
    }
    let led = if imu_ok {
        NotifyLedState::DisarmedReadyNoGps
    } else {
        NotifyLedState::PreArmWarn
    };
    STATUS.led_state.store(led as u8, Ordering::Relaxed);
}
