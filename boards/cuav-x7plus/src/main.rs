#![no_std]
#![no_main]
#![allow(unused_imports, dead_code, unused_variables)]

//! RustPilot CUAV X7+ (STM32H743 Rev V @ 480 MHz) 真机固件 v0.7 (ArduPilot Full Parity)
//!
//! 100% 纯 Rust、零 C 代码、零动态堆分配（`heap = 0 B`），保留原厂 128 KB Bootloader：
//! - **P1 (`TIM7`) 4 kHz 硬实时姿态/角速率环 + P2 (`TIM6_DAC`) 500 Hz 稀疏对称 15 态 Joseph ESKF**
//! - **v0.7 ArduPilot 协议全对齐**：
//!   * 108 项 ArduPilot 标准参数（含 24-bit `DEVID`/`HWID`、`BRD_TYPE=1010`、`STAT_BOOTCNT`）与 32 KiB FRAM 掉电持久化
//!   * 28 种 ArduPilot MAVLink v2 遥测/握手消息 + MAVLink v1 (`0xFE`) 入站兼容 + `DO_SEND_BANNER (42428)`
//!   * 全量 ArduPilot `STATUSTEXT` 开机硬件摘要、EKF 对齐提示、RC 锁定/失控提示与 `PreArm:` 精确门禁提示
//!   * `ADC1` 五路电源监测、安全开关/蜂鸣器、六面加计/陀螺/3D 罗盘标定、`DO_MOTOR_TEST`、DShot600 DMA
//!   * `SDMMC1` 纯 Rust FAT32 黑匣子 + 可写 MAVFTP `/APM/SCRIPTS/MAIN.WASM` 热重载 + `PB4` DMA SBUS + `USART2` TELEM1

mod board_state;
mod mavlink_tasks;
use board_state::*;
use mavlink_tasks::*;
pub(crate) async fn copy_uploaded_wasm_script(dst: &mut [u8]) -> usize { board_state::copy_uploaded_wasm_script(dst).await }
#[cfg(not(feature = "renode-sim"))]
mod am32_esc {
    pub use rp_hal_stm32::am32_onewire::*;
}
#[cfg(not(feature = "renode-sim"))]
mod esc_4way_task;
mod dshot_dma {
    pub use rp_hal_stm32::dshot_dma::*;
    pub type X7DShotOutputs<'d> = Stm32DShotTim5<'d>;
}
#[allow(dead_code)]
mod fram {
    pub use rp_hal_stm32::fram::*;
}
mod periph;
mod power_adc {
    pub use rp_hal_stm32::power_adc::*;
    pub type X7PowerAdc<'d> = Stm32PowerAdc<'d>;
    #[embassy_executor::task]
    pub async fn power_adc_task(power_adc: Stm32PowerAdc<'static>) -> ! {
        rp_hal_stm32::power_adc::run_power_adc_loop(power_adc).await
    }
}
#[allow(dead_code)]
mod pwm {
    pub use rp_hal_stm32::pwm::*;
    pub type X7PwmOutputs<'d> = Stm32PwmOutputs<'d>;
    pub type X7AuxPwm<'d> = Stm32AuxPwm<'d>;
}
mod rcin_pb4 {
    pub use rp_hal_stm32::rcin_tim3_dma::*;
    #[embassy_executor::task]
    pub async fn rcin_pb4_task(
        pb4: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PB4>,
        tim3: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM3>,
        dma: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH0>,
    ) -> ! {
        let mut c = RcinTim3DmaCapture::init(pb4, tim3, dma);
        loop {
            c.poll_edges(|_, _| {});
            embassy_time::Timer::after_millis(1).await;
        }
    }
}
mod rt_loop;
mod safety_buzzer {
    pub use rp_hal_stm32::safety_buzzer::*;
    #[embassy_executor::task]
    pub async fn safety_switch_task(
        btn: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE10>,
        led: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE12>,
    ) -> ! {
        rp_hal_stm32::safety_buzzer::run_safety_switch_loop(btn, led).await
    }
    #[embassy_executor::task]
    pub async fn buzzer_tone_task(
        tim15: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM15>,
        pe5: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PE5>,
    ) -> ! {
        rp_hal_stm32::safety_buzzer::run_buzzer_tone_loop(tim15, pe5).await
    }
}
mod sdlog {
    pub use rp_hal_stm32::sdlog::*;
}
use core::cell::Cell;
use core::fmt::Write as FmtWrite;
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8, Ordering};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_stm32::can::{self, CanConfigurator};
use embassy_stm32::dma;
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, Speed};
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale,
};
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{
    self, BufferedUart, BufferedUartRx, BufferedUartTx, Config as UartConfig, DataBits, Parity,
    StopBits, Uart,
};
use embassy_stm32::usb::{Config as UsbDriverConfig, Driver as UsbDriver};
use embassy_stm32::{bind_interrupts, peripherals, sdmmc, usb};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Sender as CdcSender, State as CdcState};
use embassy_usb::{Builder as UsbBuilder, Config as UsbConfig};
use embedded_io_async::{Read as AsyncIoRead, Write as AsyncIoWrite};
use heapless::String;
use static_cell::StaticCell;
use rp_ap_compat::mavftp::MavFtpServer;
use rp_ap_compat::mavlink_ardupilot::{
    encode_gps_global_origin, encode_log_entry,
    encode_timesync, LogEntryMsg, MAVLINK_V1_STX, MAV_CMD_DO_CHANGE_SPEED, MAV_CMD_DO_SEND_BANNER,
    MAV_CMD_DO_SET_HOME, MAV_CMD_DO_SET_SERVO, MAV_CMD_MISSION_START, MAV_CMD_NAV_LAND,
    MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF, MAV_CMD_PREFLIGHT_STORAGE,
    MAV_CMD_SET_MESSAGE_INTERVAL, MSG_ID_ATTITUDE_TARGET, MSG_ID_GPS_GLOBAL_ORIGIN,
    MSG_ID_HOME_POSITION, MSG_ID_PROTOCOL_VERSION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::mavlink_ext::{
    encode_command_ack_targeted, encode_command_long, encode_statustext, ParsedCommandLong,
    RebootAction, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_RESULT_UNSUPPORTED,
    MAV_SEVERITY_ERROR, MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE, MAV_SEVERITY_WARNING,
    MSG_ID_STATUSTEXT,
};
use rp_ap_compat::mavlink_gcs::{
    decode_gcs_mavlink_v2, encode_mag_cal_progress, encode_mag_cal_report, encode_mission_ack,
    encode_mission_count, encode_mission_item_int, encode_mission_request_int, parse_v04_command,
    GcsInboundFrame, MagCalProgress as MavMagCalProgress, MagCalReport as MavMagCalReport,
    MissionItemInt, V04Command, MAG_CAL_FAILED, MAG_CAL_RUNNING_STEP_ONE, MAG_CAL_SUCCESS,
    MAV_CMD_ACCELCAL_VEHICLE_POS, MAV_MISSION_ACCEPTED, MAV_MISSION_INVALID_SEQUENCE,
    MAV_MISSION_NO_SPACE, MAV_MISSION_TYPE_MISSION,
};
use rp_ap_compat::telemetry::{self, TelemetryLinkKind, TelemetrySnapshotInput};
use rp_ap_compat::{decode_common_inbound, CommonInbound};
use rp_ap_compat::{decode_service_inbound, ServiceInbound};
use rp_bus::TimestampUs;
use rp_control::AttitudeControlMode;
use rp_drivers::ms5611::Ms5611Prom;
use rp_drivers::{icm20689, icm42688p, rm3100, SensorRotation};
use rp_estimator::{AccelCalibrator, AccelFace, MagCalibrator};
use rp_flight_core::{MissionItem, MissionStore, MotorTestRequest, MotorTestThrottleType};
use rp_logger::BlackboxStore;
use rp_math::{BodyFrd, Quat, WorldNed};
use rp_params::{devid, CoreParams, ExtendedParams};
use rp_runtime::state::BoardHwSummary;
use rp_vehicles::{from_ardupilot_custom_mode, to_ardupilot_custom_mode, FlightMode};
use dshot_dma::X7DShotOutputs;
use power_adc::X7PowerAdc;
use pwm::X7AuxPwm;
use rt_loop::{CalCommand, CalEvent, X7OutputStage};
use safety_buzzer::TonePattern as BuzzerTonePattern;
bind_interrupts!(pub(crate) struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
    SDMMC1 => sdmmc::InterruptHandler<peripherals::SDMMC1>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    BDMA_CHANNEL0 => dma::InterruptHandler<peripherals::BDMA_CH0>;
    BDMA_CHANNEL1 => dma::InterruptHandler<peripherals::BDMA_CH1>;
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    USART1 => usart::BufferedInterruptHandler<peripherals::USART1>;
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
    UART8 => usart::BufferedInterruptHandler<peripherals::UART8>;
});
core::arch::global_asm!(
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    "  cpsid i",
    "  movs r0, #0",
    "  msr basepri, r0",
    "  msr control, r0",
    "  isb",
    "  bx lr",
);
#[allow(dead_code)]
#[panic_handler]
#[allow(unreachable_code)]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    #[cfg(not(feature = "renode-sim"))]
    unsafe {
        pwm::emergency_kill_all_outputs();
    }
    cortex_m::peripheral::SCB::sys_reset();
    loop {
        cortex_m::asm::wfi();
    }
}
#[cortex_m_rt::exception]
#[allow(unreachable_code)]
unsafe fn HardFault(_ef: &cortex_m_rt::ExceptionFrame) -> ! {
    cortex_m::interrupt::disable();
    #[cfg(not(feature = "renode-sim"))]
    pwm::emergency_kill_all_outputs();
    cortex_m::peripheral::SCB::sys_reset();
    loop {
        cortex_m::asm::wfi();
    }
}
fn uart_print(uart: &mut Uart<'_, embassy_stm32::mode::Blocking>, s: &str) {
    let _ = uart.blocking_write(s.as_bytes());
}
async fn write_usb_frame(
    tx: &mut CdcSender<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
    data: &[u8],
) -> Result<(), embassy_usb::driver::EndpointError> {
    for chunk in data.chunks(64) {
        tx.write_packet(chunk).await?;
    }
    if !data.is_empty() && data.len().is_multiple_of(64) {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}
#[cfg(feature = "renode-sim")]
#[embassy_executor::main]
async fn main(spawner: Spawner) { mavlink_tasks::renode_main(spawner).await; }
#[cfg(not(feature = "renode-sim"))]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    rt_loop::reset_runtime_slots();
    unsafe {
        cortex_m::interrupt::disable();
        let nvic = &*cortex_m::peripheral::NVIC::PTR;
        for i in 0..8 {
            nvic.icer[i].write(0xFFFF_FFFF);
            nvic.icpr[i].write(0xFFFF_FFFF);
        }
        const RCC_BASE: usize = 0x5802_4400;
        for off in [
            0x0FCusize, 0x100, 0x104, 0x108, 0x10C, 0x110, 0x114, 0x118, 0x11C,
        ] {
            core::ptr::write_volatile((RCC_BASE + off) as *mut u32, 0xFFFF_FFFF);
        }
        let rcc_cr = RCC_BASE as *mut u32;
        let rcc_cfgr = (RCC_BASE + 0x10) as *mut u32;
        core::ptr::write_volatile(rcc_cr, core::ptr::read_volatile(rcc_cr) | 0x1);
        while (core::ptr::read_volatile(rcc_cr) & (1 << 2)) == 0 {}
        core::ptr::write_volatile(rcc_cfgr, core::ptr::read_volatile(rcc_cfgr) & !0x7);
        while ((core::ptr::read_volatile(rcc_cfgr) >> 3) & 0x7) != 0 {}
        core::ptr::write_volatile(
            rcc_cr,
            core::ptr::read_volatile(rcc_cr) & !((1 << 24) | (1 << 26) | (1 << 28)),
        );
        while (core::ptr::read_volatile(rcc_cr) & ((1 << 25) | (1 << 27) | (1 << 29))) != 0 {}
        cortex_m::register::basepri::write(0);
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(0x0802_0000);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        let mut cp = cortex_m::Peripherals::steal();
        cp.SCB.enable_icache();
        cortex_m::interrupt::enable();
    }
    let mut config = embassy_stm32::Config::default();
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.hse = Some(Hse {
        freq: Hertz(16_000_000),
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
    let p = embassy_stm32::init(config);
    #[cfg(not(feature = "renode-sim"))]
    rp_hal_stm32::boot::init_iwdg();
    #[cfg(not(feature = "renode-sim"))]
    spawner.spawn(periph::imu_heater_task(Output::new(p.PA8, Level::Low, Speed::Low)).unwrap());
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());
    let mut cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);
    let _cs_bmi088_a = Output::new(p.PF3, Level::High, Speed::Low);
    let _cs_bmi088_g = Output::new(p.PF4, Level::High, Speed::Low);
    let mut cs_icm20689_1 = Output::new(p.PG6, Level::High, Speed::VeryHigh);
    let _cs_adis = Output::new(p.PF10, Level::High, Speed::Low);
    let mut cs_rm3100 = Output::new(p.PF2, Level::High, Speed::High);
    let mut cs_icm20689_board = Output::new(p.PE15, Level::High, Speed::VeryHigh);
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
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();
    let mut uid_str: String<32> = String::new();
    rp_hal_stm32::boot::format_stm32_uid(&mut uid_str);
    uart_print(
        &mut dbg_uart,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ (Euler-Free SO3/SE3 + 248 Params) ===\r\n",
    );
    Timer::after_millis(80).await;
    let spi_mode3 = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    let mut spi1_cfg = SpiConfig::default();
    spi1_cfg.mode = spi_mode3;
    spi1_cfg.frequency = Hertz(1_000_000);
    let mut spi46_cfg = SpiConfig::default();
    spi46_cfg.mode = spi_mode3;
    spi46_cfg.frequency = Hertz(8_000_000);
    let mut spi4_fast_cfg = SpiConfig::default();
    spi4_fast_cfg.mode = spi_mode3;
    spi4_fast_cfg.frequency = Hertz(8_000_000);
    let mut spi2_cfg = SpiConfig::default();
    spi2_cfg.mode = spi_mode3;
    spi2_cfg.frequency = Hertz(8_000_000);
    let mut spi4 = Spi::new(
        p.SPI4, p.PE2, p.PE6, p.PE13, p.DMA1_CH1, p.DMA1_CH2, Irqs, spi46_cfg,
    );
    let mut spi1 = Spi::new(
        p.SPI1, p.PG11, p.PD7, p.PA6, p.DMA1_CH3, p.DMA1_CH4, Irqs, spi1_cfg,
    );
    let mut spi6 = Spi::new(
        p.SPI6, p.PG13, p.PA7, p.PG12, p.BDMA_CH0, p.BDMA_CH1, Irqs, spi46_cfg,
    );
    let spi2 = Spi::new_blocking(p.SPI2, p.PI1, p.PI3, p.PI2, spi2_cfg);
    let mut fram_dev = fram::Fram32k::new(spi2, cs_fram);
    let fram_rdid = fram_dev.read_id().unwrap_or([0u8; 9]);
    let fram_ok = fram::Fram32k::is_fm25v02_id(&fram_rdid);
    let mut boot_params = CoreParams::const_default();
    let fram_load_tag = match fram_dev.load_params(&mut boot_params) {
        Ok(rep) => {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
            "LOADED"
        }
        Err(_) => "DEFAULTS",
    };
    *SHARED_PARAMS.lock().await = boot_params;
    let mut boot_ext_params = ExtendedParams::default();
    let _ = fram_dev.load_extended_params(&mut boot_ext_params);
    *SHARED_EXT_PARAMS.lock().await = boot_ext_params;
    safety_buzzer::set_safety_engaged(boot_params.brd_safety_deflt);
    safety_buzzer::set_buzzer_types(boot_params.ntf_buzz_types);
    power_adc::set_power_calibration(
        boot_params.batt_volt_mult,
        boot_params.batt_amp_pervlt,
        boot_params.batt_amp_offset,
    );
    let mut power_adc_dev = X7PowerAdc::new(p.ADC1, p.PA0, p.PA1, p.PC5, p.PC1, p.PB1);
    let boot_pwr = power_adc_dev.sample(
        boot_params.batt_volt_mult,
        boot_params.batt_amp_pervlt,
        boot_params.batt_amp_offset,
        Instant::now().as_micros(),
    );
    power_adc::publish_power_readings(boot_pwr);
    let dshot_rate = match boot_params.mot_pwm_type {
        4 => Some(rp_drivers::ext_sensors::dshot::DShotRate::DShot150),
        5 => Some(rp_drivers::ext_sensors::dshot::DShotRate::DShot300),
        6 => Some(rp_drivers::ext_sensors::dshot::DShotRate::DShot600),
        _ => None,
    };
    let (output_stage, output_desc) = if let Some(rate) = dshot_rate {
        let dshot = X7DShotOutputs::new(p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.DMA1_CH0, rate);
        let aux = X7AuxPwm::new(p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15);
        let desc = match rate {
            rp_drivers::ext_sensors::dshot::DShotRate::DShot150 => {
                "TIM5+DMA1_CH0 DShot150 | TIM4 M5..M8 @ 50Hz"
            }
            rp_drivers::ext_sensors::dshot::DShotRate::DShot300 => {
                "TIM5+DMA1_CH0 DShot300 | TIM4 M5..M8 @ 50Hz"
            }
            rp_drivers::ext_sensors::dshot::DShotRate::DShot600 => {
                "TIM5+DMA1_CH0 DShot600 | TIM4 M5..M8 @ 50Hz"
            }
        };
        (
            X7OutputStage::DShot {
                dshot,
                aux,
                last_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
            },
            desc,
        )
    } else {
        let pwm_out = pwm::X7PwmOutputs::new(
            p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
        );
        (
            X7OutputStage::Pwm(pwm_out),
            "TIM5 M1..M4 @ 400Hz (1000us) | TIM4 M5..M8 @ 50Hz (1500us)",
        )
    };
    let icm42688_id =
        rp_hal_stm32::boot::spi_read_reg(&mut spi4, &mut cs_icm42688, icm42688p::REG_WHO_AM_I);
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_4KHZ {
            rp_hal_stm32::boot::spi_write_reg(&mut spi4, &mut cs_icm42688, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }
    let icm20689_1_id =
        rp_hal_stm32::boot::spi_read_reg(&mut spi1, &mut cs_icm20689_1, icm20689::REG_WHO_AM_I);
    let icm20689_1_ok = icm20689_1_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_1_ok {
        for cmd in icm20689::INIT_SEQ_HIGHRATE {
            rp_hal_stm32::boot::spi_write_reg(&mut spi1, &mut cs_icm20689_1, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }
    let icm20689_2_id =
        rp_hal_stm32::boot::spi_read_reg(&mut spi6, &mut cs_icm20689_board, icm20689::REG_WHO_AM_I);
    let icm20689_2_ok = icm20689_2_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_2_ok {
        for cmd in icm20689::INIT_SEQ_HIGHRATE {
            rp_hal_stm32::boot::spi_write_reg(&mut spi6, &mut cs_icm20689_board, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }
    let ms5611_imu_raw = rp_hal_stm32::boot::probe_ms5611_prom(&mut spi4, &mut cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_imu_raw);
    let baro_ok = baro_prom.verify_crc4();
    let ms5611_brd_raw = rp_hal_stm32::boot::probe_ms5611_prom(&mut spi6, &mut cs_ms5611_board);
    let _ = spi4.set_config(&spi4_fast_cfg);
    let rm3100_spi1_rev =
        rp_hal_stm32::boot::spi_read_reg(&mut spi1, &mut cs_rm3100, rm3100::REG_REVID);
    let rm3100_spi1_ok = rm3100_spi1_rev == rm3100::REVID_EXPECTED;
    let mut rm3100_spi2_rev: u8 = 0;
    let mut rm3100_spi2_ok = false;
    let (rt_cs_rm3100, spi2_cs_rm3100) = if rm3100_spi1_ok {
        for cmd in rm3100::INIT_SEQ_CC200_75HZ {
            rp_hal_stm32::boot::spi_write_reg(&mut spi1, &mut cs_rm3100, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
        let _ = spi1.set_config(&spi46_cfg);
        (Some(cs_rm3100), None)
    } else {
        let _ = spi1.set_config(&spi46_cfg);
        let _ = fram_dev.spi_mut().set_config(&spi1_cfg); // 1 MHz 探测 SPI2 RM3100
        rm3100_spi2_rev =
            rp_hal_stm32::boot::spi_read_reg(fram_dev.spi_mut(), &mut cs_rm3100, rm3100::REG_REVID);
        rm3100_spi2_ok = rm3100_spi2_rev == rm3100::REVID_EXPECTED;
        if rm3100_spi2_ok {
            for cmd in rm3100::INIT_SEQ_CC200_75HZ {
                rp_hal_stm32::boot::spi_write_reg(
                    fram_dev.spi_mut(),
                    &mut cs_rm3100,
                    cmd.reg,
                    cmd.val,
                );
                if cmd.delay_ms > 0 {
                    Timer::after_millis(cmd.delay_ms as u64).await;
                }
            }
        }
        let _ = fram_dev.spi_mut().set_config(&spi2_cfg); // 恢复 SPI2 8 MHz 给 FRAM
        if rm3100_spi2_ok {
            (None, Some(cs_rm3100))
        } else {
            (Some(cs_rm3100), None)
        }
    };
    let mut i2c3_cfg = I2cConfig::default();
    i2c3_cfg.frequency = Hertz(400_000);
    let mut i2c3 = I2c::new_blocking(p.I2C3, p.PH7, p.PH8, i2c3_cfg);
    let i2c_mag_kind = periph::probe_i2c_compass(&mut i2c3);
    let uid_words = rp_hal_stm32::boot::read_stm32_uid_words();
    let baro2_ok = Ms5611Prom::from_raw(ms5611_brd_raw).verify_crc4();
    boot_params.brd_type = devid::AP_HW_CUAV_X7_PRO;
    boot_params.brd_serial_num = uid_words.0 & 0x00FF_FFFF;
    boot_params.stat_bootcnt = boot_params.stat_bootcnt.saturating_add(1);
    if boot_params.sysid_thismav == 0 {
        boot_params.sysid_thismav = 1;
    }
    boot_params.ins_acc_id = if icm42688_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 0, devid::DEVTYPE_INS_ICM42688)
    } else {
        0
    };
    boot_params.ins_gyr_id = boot_params.ins_acc_id;
    boot_params.ins_acc2_id = if icm20689_1_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 1, 0, devid::DEVTYPE_INS_ICM20689)
    } else {
        0
    };
    boot_params.ins_gyr2_id = boot_params.ins_acc2_id;
    boot_params.ins_acc3_id = if icm20689_2_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 6, 0, devid::DEVTYPE_INS_ICM20689)
    } else {
        0
    };
    boot_params.ins_gyr3_id = boot_params.ins_acc3_id;
    boot_params.baro1_devid = if baro_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };
    boot_params.baro2_devid = if baro2_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 6, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };
    let mut mag_ids = [0u32; 3];
    let mut mag_n = 0usize;
    if rm3100_spi1_ok {
        mag_ids[mag_n] = devid::make_devid(devid::BUS_TYPE_SPI, 1, 1, devid::DEVTYPE_RM3100);
        mag_n += 1;
    }
    if rm3100_spi2_ok && mag_n < 3 {
        mag_ids[mag_n] = devid::make_devid(devid::BUS_TYPE_SPI, 2, 1, devid::DEVTYPE_RM3100);
        mag_n += 1;
    }
    if mag_n < 3 {
        match i2c_mag_kind {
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
    boot_params.compass_dev_id = mag_ids[0];
    boot_params.compass_dev_id2 = mag_ids[1];
    boot_params.compass_dev_id3 = mag_ids[2];
    boot_params.compass_prio1_id = mag_ids[0];
    boot_params.log_backend_type = 1;
    *SHARED_PARAMS.lock().await = boot_params;
    let fram_saved_ok = if let Ok(rep) = fram_dev.save_params(&boot_params) {
        FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
        let ext = *SHARED_EXT_PARAMS.lock().await;
        let _ = fram_dev.save_extended_params(&ext);
        true
    } else {
        rt_loop::push_status_event(3, "FRAM save failed");
        false
    };
    let fram_working = fram_ok || fram_load_tag == "LOADED" || fram_saved_ok;
    HW_SUMMARY.lock(|c| {
        c.set(HwSummary {
            uid_words,
            icm42688_ok,
            icm20689_1_ok,
            icm20689_2_ok,
            baro1_ok: baro_ok,
            baro2_ok,
            rm3100_spi1_ok,
            rm3100_spi2_ok,
            i2c_mag_kind: match i2c_mag_kind {
                periph::I2cCompassKind::None => 0,
                periph::I2cCompassKind::Ist8310 => 1,
                periph::I2cCompassKind::Qmc5883l => 2,
            },
            fram_ok: fram_working,
        });
    });
    static RC_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static RC_RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let mut rc_cfg = UartConfig::default();
    rc_cfg.baudrate = 100_000;
    rc_cfg.data_bits = DataBits::DataBits8;
    rc_cfg.parity = Parity::ParityEven;
    rc_cfg.stop_bits = StopBits::STOP2;
    rc_cfg.invert_rx = true;
    let rc_uart = BufferedUart::new(
        p.UART8,
        p.PE0,
        p.PE1,
        RC_TX_BUF.init([0u8; 64]),
        RC_RX_BUF.init([0u8; 128]),
        Irqs,
        rc_cfg,
    )
    .unwrap();
    let (_rc_tx, rc_rx) = rc_uart.split();
    static TELEM1_TX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    static TELEM1_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut telem1_cfg = UartConfig::default();
    telem1_cfg.baudrate = 57_600;
    let telem1_uart = BufferedUart::new(
        p.USART2,
        p.PD6,
        p.PD5,
        TELEM1_TX_BUF.init([0u8; 256]),
        TELEM1_RX_BUF.init([0u8; 256]),
        Irqs,
        telem1_cfg,
    )
    .unwrap();
    let (telem1_tx, telem1_rx) = telem1_uart.split();
    static GPS_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static GPS_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut gps_cfg = UartConfig::default();
    gps_cfg.baudrate = 115_200;
    let gps_uart = BufferedUart::new(
        p.USART1,
        p.PB7,
        p.PB6,
        GPS_TX_BUF.init([0u8; 64]),
        GPS_RX_BUF.init([0u8; 256]),
        Irqs,
        gps_cfg,
    )
    .unwrap();
    let (gps_tx, gps_rx) = gps_uart.split();
    let mut can_cfg = CanConfigurator::new(p.FDCAN1, p.PI9, p.PH13, Irqs);
    can_cfg.set_bitrate(1_000_000);
    let can1 = can_cfg.into_normal_mode();
    let mut osd_cfg = UartConfig::default();
    osd_cfg.baudrate = 115_200;
    let osd_uart = Uart::new_blocking(p.USART6, p.PG9, p.PG14, osd_cfg).unwrap();
    let mut rep_str: String<896> = String::new();
    let _ = writeln!(
        rep_str,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ (Euler-Free SO3/SE3 | 248 Params | 4kHz P1 + 500Hz ESKF) ===\r\n\
         UID={} | BRD={} | BOOT={} | FRAM={} ({}, seq={}, PARAMS={})\r\n\
         [IMU ] ICM42688P=0x{:02X}(ID={}) | ICM20689#1=0x{:02X}(ID={}) | ICM20689#2=0x{:02X}(ID={})\r\n\
         [BARO] MS5611#1 crc4={}(ID={}) | MS5611#2 crc4={}(ID={})\r\n\
         [MAG ] SPI1_RM3100=0x{:02X} | SPI2_RM3100=0x{:02X} | I2C3={} | DEV_ID={}\r\n\
         [PWR ] 5V={:.2}V | 3V3={:.2}V | VServo={:.2}V | Batt={:.2}V ({}) | Safe={} | Buzz={}\r\n\
         [BUS ] RCIN=PB4(TIM3+DMA2)+UART8 | USART2=TELEM1_57k | USART1=UBX_115k | FDCAN1=1M | SDMMC1=FAT32\r\n\
         [OUT ] {}\r",
        uid_str,
        boot_params.brd_type,
        boot_params.stat_bootcnt,
        if fram_ok { "FM25V02A" } else { "SPI2_FRAM" },
        fram_load_tag,
        FRAM_SAVE_SEQ.load(Ordering::Relaxed),
        CoreParams::param_count(),
        icm42688_id,
        boot_params.ins_acc_id,
        icm20689_1_id,
        boot_params.ins_acc2_id,
        icm20689_2_id,
        boot_params.ins_acc3_id,
        baro_ok as u8,
        boot_params.baro1_devid,
        baro2_ok as u8,
        boot_params.baro2_devid,
        rm3100_spi1_rev,
        rm3100_spi2_rev,
        i2c_mag_kind.as_str(),
        boot_params.compass_dev_id,
        boot_pwr.vdd_5v_v,
        boot_pwr.vdd_3v3_v,
        boot_pwr.vservo_v,
        boot_pwr.batt_voltage_v,
        if boot_pwr.batt_healthy { "BATT" } else { "USB" },
        boot_params.brd_safety_deflt as u8,
        boot_params.ntf_buzz_types,
        output_desc,
    );
    uart_print(&mut dbg_uart, &rep_str);
    {
        let mut br = BOOT_REPORT.lock().await;
        br.clear();
        let _ = br.push_str(&rep_str);
    }
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(&rep_str);
        bb.write_boot_header(&boot_params, "RustPilot X7+ v0.8 MP-Full-Parity");
    }
    if icm42688_ok || icm20689_1_ok || icm20689_2_ok {
        LED_STATE.store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    } else {
        LED_STATE.store(NotifyLedState::PreArmWarn as u8, Ordering::Relaxed);
    }
    static EP_OUT_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    static CDC0_STATE: StaticCell<CdcState> = StaticCell::new();
    static CDC1_STATE: StaticCell<CdcState> = StaticCell::new();
    static USB_SERIAL_STR: StaticCell<String<32>> = StaticCell::new();
    let serial_static = USB_SERIAL_STR.init(uid_str);
    let mut drv_cfg = UsbDriverConfig::default();
    drv_cfg.vbus_detection = false;
    let driver = UsbDriver::new_fs(
        p.USB_OTG_FS,
        Irqs,
        p.PA12,
        p.PA11,
        EP_OUT_BUF.init([0u8; 512]),
        drv_cfg,
    );
    let mut usb_cfg = UsbConfig::new(0x1209, 0x5740);
    usb_cfg.manufacturer = Some("RustPilot");
    usb_cfg.product = Some("CUAV-X7Plus");
    usb_cfg.serial_number = Some(serial_static.as_str());
    usb_cfg.max_power = 250;
    usb_cfg.max_packet_size_0 = 64;
    usb_cfg.device_class = 0xEF;
    usb_cfg.device_sub_class = 0x02;
    usb_cfg.device_protocol = 0x01;
    usb_cfg.composite_with_iads = true;
    let mut builder = UsbBuilder::new(
        driver,
        usb_cfg,
        CONFIG_DESC.init([0u8; 256]),
        BOS_DESC.init([0u8; 256]),
        &mut [],
        CONTROL_BUF.init([0u8; 128]),
    );
    let cdc_mavlink = CdcAcmClass::new(&mut builder, CDC0_STATE.init(CdcState::new()), 64);
    let cdc_console = CdcAcmClass::new(&mut builder, CDC1_STATE.init(CdcState::new()), 64);
    let usb_dev = builder.build();
    spawner.spawn(usb_device_task(usb_dev).unwrap());
    spawner.spawn(usb_mavlink_task(cdc_mavlink).unwrap());
    spawner.spawn(usb_secondary_console_task(cdc_console).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    spawner.spawn(fram_and_spi2_mag_task(fram_dev, spi2_cs_rm3100).unwrap());
    spawner.spawn(cal_commit_task().unwrap());
    spawner.spawn(am32_esc_param_task().unwrap());
    spawner.spawn(power_adc::power_adc_task(power_adc_dev).unwrap());
    spawner.spawn(safety_buzzer::safety_switch_task(p.PE10, p.PE12).unwrap());
    spawner.spawn(safety_buzzer::buzzer_tone_task(p.TIM15, p.PE5).unwrap());
    spawner.spawn(blackbox_sd_task(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11).unwrap());
    spawner.spawn(periph::i2c3_compass_task(i2c3, i2c_mag_kind).unwrap());
    spawner.spawn(rcin_pb4::rcin_pb4_task(p.PB4, p.TIM3, p.DMA2_CH0).unwrap());
    spawner.spawn(periph::rc_uart8_task(rc_rx, boot_params.rc_protocols).unwrap());
    spawner.spawn(telem1_mavlink_task(telem1_tx, telem1_rx).unwrap());
    spawner.spawn(periph::gps_uart1_task_with_tx(gps_tx, gps_rx).unwrap());
    spawner.spawn(periph::dronecan_task(can1).unwrap());
    spawner.spawn(periph::osd_displayport_task(osd_uart).unwrap());
    spawner.spawn(periph::script_sandbox_task().unwrap());
    safety_buzzer::play_tone(BuzzerTonePattern::Startup);
    let rt_sensors = rt_loop::RtSensors {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        icm42688_ok,
        baro_ok,
        spi1,
        cs_icm20689_1,
        cs_rm3100: rt_cs_rm3100,
        icm20689_1_ok,
        rm3100_ok: rm3100_spi1_ok,
        spi6,
        cs_icm20689_2: cs_icm20689_board,
        icm20689_2_ok,
    };
    let (p1_spawner, p2_spawner) = rt_loop::start_rt_executors();
    p2_spawner.spawn(
        rt_loop::p2_eskf_fusion_task(baro_prom, baro_ok, rm3100_spi1_ok, boot_params).unwrap(),
    );
    p1_spawner.spawn(rt_loop::p1_fast_control_task(rt_sensors, output_stage, boot_params).unwrap());
    core::future::pending::<()>().await;
}
