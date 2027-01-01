//! 真机上电流程：时钟树、电源轨与片选、外设探测，最后启动全部任务。

mod comms;
mod outputs;
mod params;
mod report;
mod sensors;
mod usb;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, Speed};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{Config as UartConfig, Uart};
use embassy_stm32::Peripherals;
use embassy_time::Timer;
use heapless::String;

use crate::board_generated::{self, BOARD_NAME, HSE_HZ, M7_CORE_HZ};
use crate::mavlink_tasks::{
    blackbox_sd_task, cal_commit_task, fram_and_spi2_mag_task, rgb_notify_task, telem1_mavlink_task,
};
use crate::safety_buzzer::TonePattern as BuzzerTonePattern;
use crate::{periph, power_adc, rt_loop, safety_buzzer, uart_print};

// 下面 PLL 分频系数只对这组 HSE / 内核频率成立：board.toml 改动时在此编译失败。
const _: () = assert!(HSE_HZ / 2 * 120 / 2 == M7_CORE_HZ); // PLL1_P = SYSCLK
const _: () = assert!(HSE_HZ / 4 * 72 / 6 == 48_000_000); // PLL3_Q = USB

/// `board.toml` 中某串口的 `default_baud`；在常量上下文求值，缺失即编译失败。
const fn uart_baud(periph: &str) -> u32 {
    let mut i = 0;
    while i < board_generated::UARTS.len() {
        let uart = &board_generated::UARTS[i];
        let (a, b) = (uart.periph.as_bytes(), periph.as_bytes());
        let mut n = 0;
        while n < a.len() && n < b.len() && a[n] == b[n] {
            n += 1;
        }
        if n == a.len() && n == b.len() {
            if let Some(baud) = uart.default_baud {
                return baud;
            }
        }
        i += 1;
    }
    panic!("board.toml: no default_baud for this UART");
}

/// SYSCLK 取 `M7_CORE_HZ`（480 MHz），USB 48 MHz 与 ADC 36 MHz 取自 PLL3。
pub(crate) fn clock_config() -> embassy_stm32::Config {
    let mut config = embassy_stm32::Config::default();
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.hse = Some(Hse {
        freq: Hertz(HSE_HZ),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV2,   // 8 MHz
        mul: PllMul::MUL120,       // 960 MHz VCO
        divp: Some(PllDiv::DIV2),  // 480 MHz SYSCLK
        divq: Some(PllDiv::DIV20), // 48 MHz SPI1/2/3 & SDMMC1 & FDCAN1
        divr: Some(PllDiv::DIV2),
        fracn: None,
    });
    config.rcc.pll3 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV4, // 4 MHz
        mul: PllMul::MUL72,      // 288 MHz VCO
        divp: None,
        divq: Some(PllDiv::DIV6), // 48.000 MHz USB_OTG_FS
        divr: Some(PllDiv::DIV8), // 36.000 MHz ADC1
        fracn: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2; // 240 MHz
    config.rcc.apb1_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb2_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb3_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb4_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.mux.usbsel = embassy_stm32::rcc::mux::Usbsel::PLL3_Q;
    config.rcc.mux.fdcansel = embassy_stm32::rcc::mux::Fdcansel::PLL1_Q;
    config.rcc.mux.adcsel = embassy_stm32::rcc::mux::Adcsel::PLL3_R;
    config
}

/// 探测硬件并启动全部任务，永不返回。
///
/// `Output` 与串口半边在 drop 时会把引脚断开，所以电源使能脚、闲置片选和 `_rc_tx`
/// 都必须留在本函数的局部变量里。
pub(crate) async fn start(spawner: Spawner, p: Peripherals) {
    rp_hal_stm32::boot::init_iwdg();
    spawner.spawn(periph::imu_heater_task(Output::new(p.PA8, Level::Low, Speed::Low)).unwrap());
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());
    let cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);
    let _cs_bmi088_a = Output::new(p.PF3, Level::High, Speed::Low);
    let _cs_bmi088_g = Output::new(p.PF4, Level::High, Speed::Low);
    let cs_icm20689_1 = Output::new(p.PG6, Level::High, Speed::VeryHigh);
    let _cs_adis = Output::new(p.PF10, Level::High, Speed::Low);
    let cs_rm3100 = Output::new(p.PF2, Level::High, Speed::High);
    let cs_icm20689_board = Output::new(p.PE15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_board = Output::new(p.PI8, Level::High, Speed::High);
    let _cs_icm20649 = Output::new(p.PI12, Level::High, Speed::Low);
    let cs_fram = Output::new(p.PF5, Level::High, Speed::High);
    let _vdd_3v3_sensors_en = Output::new(p.PE3, Level::Low, Speed::Low);
    let _vdd_3v3_sd_en = Output::new(p.PG7, Level::High, Speed::Low);
    let _vdd_5v_hipower_en = Output::new(p.PD11, Level::High, Speed::Low);
    let _vdd_5v_periph_en = Output::new(p.PG4, Level::High, Speed::Low);
    let _vdd_5v_rc_en = Output::new(p.PG5, Level::High, Speed::Low);
    let _usb_fs_sel = Output::new(p.PH15, Level::High, Speed::Low);
    let _can1_silent = Output::new(p.PH2, Level::Low, Speed::Low);
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = const { uart_baud("UART7") };
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();
    let mut uid_str: String<32> = String::new();
    rp_hal_stm32::boot::format_stm32_uid(&mut uid_str);
    uart_print(&mut dbg_uart, "\r\n=== RustPilot v1.0.0 | ");
    uart_print(&mut dbg_uart, BOARD_NAME);
    uart_print(&mut dbg_uart, " (Euler-Free SO3/SE3 + 248 Params) ===\r\n");
    Timer::after_millis(80).await;

    // SPI 总线 → FRAM 参数 → 电源监测 → 输出级 → 传感器探测（顺序与时序相关，勿调换）
    let spi4 = sensors::new_spi4(p.SPI4, p.PE2, p.PE6, p.PE13, p.DMA1_CH1, p.DMA1_CH2);
    let spi1 = sensors::new_spi1(p.SPI1, p.PG11, p.PD7, p.PA6, p.DMA1_CH3, p.DMA1_CH4);
    let spi6 = sensors::new_spi6(p.SPI6, p.PG13, p.PA7, p.PG12, p.BDMA_CH0, p.BDMA_CH1);
    let (mut fram, mut boot_params) =
        params::load_from_fram(p.SPI2, p.PI1, p.PI3, p.PI2, cs_fram).await;
    let (power_adc_dev, boot_pwr) =
        params::start_power_monitor(&boot_params, p.ADC1, p.PA0, p.PA1, p.PC5, p.PC1, p.PB1);
    let (output_stage, output_desc) = outputs::new_output_stage(
        boot_params.mot_pwm_type,
        outputs::OutputPins {
            tim5: p.TIM5,
            ph10: p.PH10,
            ph11: p.PH11,
            ph12: p.PH12,
            pi0: p.PI0,
            dma1_ch0: p.DMA1_CH0,
            tim4: p.TIM4,
            pd12: p.PD12,
            pd13: p.PD13,
            pd14: p.PD14,
            pd15: p.PD15,
        },
    );
    let mut buses = sensors::SensorBuses {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        spi1,
        cs_icm20689_1,
        spi6,
        cs_icm20689_2: cs_icm20689_board,
    };
    let imu = sensors::probe_imu_baro(&mut buses, &mut cs_ms5611_board).await;
    let rm = sensors::probe_rm3100(&mut buses.spi1, &mut fram.dev, cs_rm3100).await;
    let (i2c3, i2c_mag_kind) = sensors::probe_compass(p.I2C3, p.PH7, p.PH8);
    let probe = sensors::ProbeReport {
        imu,
        rm3100: rm.report,
        i2c_mag_kind,
    };
    let uid_words = rp_hal_stm32::boot::read_stm32_uid_words();
    params::stamp_hardware_ids(&mut boot_params, &probe, uid_words);
    params::persist_and_publish(&mut fram, &boot_params, &probe, uid_words).await;

    let rc = comms::new_rc_uart(p.UART8, p.PE0, p.PE1);
    let (_rc_tx, rc_rx) = rc.split();
    let (telem1_tx, telem1_rx) = comms::new_telem1_uart(p.USART2, p.PD6, p.PD5).split();
    let (gps_tx, gps_rx) = comms::new_gps_uart(p.USART1, p.PB7, p.PB6).split();
    let can1 = comms::new_can1(p.FDCAN1, p.PI9, p.PH13);
    let osd_uart = comms::new_osd_uart(p.USART6, p.PG9, p.PG14);
    let rep_str = report::build(&report::ReportInput {
        uid_str: &uid_str,
        params: &boot_params,
        probe: &probe,
        fram_ok: fram.id_ok,
        fram_load_tag: fram.load_tag,
        power: &boot_pwr,
        output_desc,
    });
    report::publish(&mut dbg_uart, &rep_str, &boot_params, probe.any_imu_ok()).await;

    usb::start(spawner, p.USB_OTG_FS, p.PA12, p.PA11, uid_str);
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    spawner.spawn(fram_and_spi2_mag_task(fram.dev, rm.spi2_cs).unwrap());
    spawner.spawn(cal_commit_task().unwrap());
    spawner.spawn(crate::mavlink_tasks::am32_esc_param_task().unwrap());
    spawner.spawn(power_adc::power_adc_task(power_adc_dev).unwrap());
    spawner.spawn(safety_buzzer::safety_switch_task(p.PE10, p.PE12).unwrap());
    spawner.spawn(safety_buzzer::buzzer_tone_task(p.TIM15, p.PE5).unwrap());
    spawner.spawn(blackbox_sd_task(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11).unwrap());
    spawner.spawn(periph::i2c3_compass_task(i2c3, i2c_mag_kind).unwrap());
    spawner.spawn(periph::rcin_pb4_sbus_task(p.PB4, p.TIM3, p.DMA2_CH0).unwrap());
    spawner.spawn(periph::rc_uart8_task(rc_rx, boot_params.rc_protocols).unwrap());
    spawner.spawn(telem1_mavlink_task(telem1_tx, telem1_rx).unwrap());
    spawner.spawn(periph::gps_ubx_task(gps_tx, gps_rx).unwrap());
    spawner.spawn(periph::dronecan_task(can1).unwrap());
    spawner.spawn(periph::osd_displayport_task(osd_uart).unwrap());
    spawner.spawn(periph::script_sandbox_task().unwrap());
    safety_buzzer::play_tone(BuzzerTonePattern::Startup);

    let rt_sensors = rt_loop::RtSensors {
        spi4: buses.spi4,
        cs_icm42688: buses.cs_icm42688,
        cs_ms5611_imu: buses.cs_ms5611_imu,
        icm42688_ok: probe.imu.icm42688_ok,
        baro_ok: probe.imu.baro_ok,
        spi1: buses.spi1,
        cs_icm20689_1: buses.cs_icm20689_1,
        cs_rm3100: rm.rt_cs,
        icm20689_1_ok: probe.imu.icm20689_1_ok,
        rm3100_ok: probe.rm3100.spi1_ok,
        spi6: buses.spi6,
        cs_icm20689_2: buses.cs_icm20689_2,
        icm20689_2_ok: probe.imu.icm20689_2_ok,
    };
    let (p1_spawner, p2_spawner) = rt_loop::start_rt_executors();
    p2_spawner.spawn(
        rt_loop::p2_eskf_fusion_task(
            probe.imu.baro_prom,
            probe.imu.baro_ok,
            probe.rm3100.spi1_ok,
            boot_params,
        )
        .unwrap(),
    );
    p1_spawner.spawn(rt_loop::p1_fast_control_task(rt_sensors, output_stage, boot_params).unwrap());
    core::future::pending::<()>().await;
}
