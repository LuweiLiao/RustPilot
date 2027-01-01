//! Renode STM32H743 联合仿真入口（64 MHz HSI，只启动仿真模型支持的外设）。

use core::fmt::Write as FmtWrite;
use core::sync::atomic::Ordering;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, Speed};
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{BufferedUart, Config as UartConfig, Uart};
use heapless::String;
use rp_drivers::icm42688p;
use rp_drivers::ms5611::Ms5611Prom;
use rp_params::{devid, CoreParams};
use static_cell::StaticCell;

use crate::board_generated;
use crate::board_state::{HwSummary, NotifyLedState, BLACKBOX, PARAMS, STATUS};
use crate::mavlink_tasks::{rgb_notify_task, telem1_mavlink_task};
use crate::rt_loop::X7OutputStage;
use crate::{periph, power_adc, pwm, rt_loop, safety_buzzer, uart_print, Irqs};

#[cfg(feature = "renode-sim")]
pub(crate) async fn run(spawner: Spawner) {
    rt_loop::reset_runtime_slots();
    unsafe {
        cortex_m::register::basepri::write(0);
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(board_generated::VTOR_ADDR);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        cortex_m::interrupt::enable();
    }
    let p = embassy_stm32::init(embassy_stm32::Config::default());
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());
    let mut cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();
    uart_print(
        &mut dbg_uart,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ STM32H743 Renode Co-Simulation (SO3/SE3) ===\r\n",
    );
    let mut spi4_cfg = SpiConfig::default();
    spi4_cfg.mode = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    spi4_cfg.frequency = Hertz(1_000_000);
    let mut spi4 = Spi::new_blocking(p.SPI4, p.PE2, p.PE6, p.PE13, spi4_cfg);
    let icm42688_id =
        rp_hal_stm32::boot::spi_read_reg(&mut spi4, &mut cs_icm42688, icm42688p::REG_WHO_AM_I);
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_1KHZ {
            rp_hal_stm32::boot::spi_write_reg(&mut spi4, &mut cs_icm42688, cmd.reg, cmd.val);
        }
    }
    let ms5611_raw = rp_hal_stm32::boot::probe_ms5611_prom(&mut spi4, &mut cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_raw);
    let baro_ok = baro_prom.verify_crc4();
    let mut boot_params = CoreParams::const_default();
    let uid_words = rp_hal_stm32::boot::read_stm32_uid_words();
    boot_params.brd_type = board_generated::BOARD_ID;
    boot_params.brd_serial_num = uid_words.0 & 0x00FF_FFFF;
    boot_params.stat_bootcnt = 1;
    boot_params.sysid_thismav = 1;
    boot_params.brd_safety_deflt = false;
    boot_params.mot_pwm_type = 0; // TIM5 400 Hz PWM 供 Renode 硬件读取 CCR1..4
    boot_params.ins_acc_id = if icm42688_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 0, devid::DEVTYPE_INS_ICM42688)
    } else {
        0
    };
    boot_params.ins_gyr_id = boot_params.ins_acc_id;
    boot_params.baro1_devid = if baro_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };
    *PARAMS.core.lock().await = boot_params;
    safety_buzzer::set_safety_engaged(false);
    power_adc::publish_power_readings(power_adc::PowerReadings {
        batt_voltage_v: 24.6,
        batt_current_a: 1.0,
        vdd_5v_v: 5.02,
        vdd_3v3_v: 3.30,
        vservo_v: 5.10,
        batt_healthy: true,
        timestamp_us: 1,
    });
    let mut ci = rt_loop::read_control_input();
    ci.rc.failsafe = false;
    ci.rc.link_quality = 100;
    ci.rc.throttle = 0.0;
    ci.rc_channels_us[2] = 1000;
    rt_loop::publish_control_input(ci);
    STATUS.hw_summary.lock(|c| {
        c.set(HwSummary {
            uid_words,
            icm42688_ok,
            icm20689_1_ok: false,
            icm20689_2_ok: false,
            baro1_ok: baro_ok,
            baro2_ok: false,
            rm3100_spi1_ok: false,
            rm3100_spi2_ok: false,
            i2c_mag_kind: 0,
            fram_ok: true,
        });
    });
    let pwm_out = pwm::X7PwmOutputs::new(
        p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
    );
    let output_stage = X7OutputStage::Pwm(pwm_out);
    static TELEM1_TX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static TELEM1_RX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    let mut telem1_cfg = UartConfig::default();
    telem1_cfg.baudrate = 115_200;
    let telem1_uart = BufferedUart::new(
        p.USART2,
        p.PD6,
        p.PD5,
        TELEM1_TX_BUF.init([0u8; 512]),
        TELEM1_RX_BUF.init([0u8; 512]),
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
    let mut rep_str: String<512> = String::new();
    let _ = writeln!(
        rep_str,
        "[RENODE-STM32H743] ICM42688P=0x{:02X}(ok={},ID={}) MS5611(crc4={},ID={}) PARAMS={} P1=200Hz P2=100Hz\r\n\
         [RENODE-STM32H743] USART2=MAVLink(TCP:5760) USART1=UBX-GPS TIM5=PWM400(CCR1..4->UDP:9002)\r",
        icm42688_id,
        icm42688_ok as u8,
        boot_params.ins_acc_id,
        baro_ok as u8,
        boot_params.baro1_devid,
        CoreParams::param_count(),
    );
    uart_print(&mut dbg_uart, &rep_str);
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(&rep_str);
        bb.write_boot_header(&boot_params, "RustPilot STM32H743 Renode Co-Sim");
    }
    STATUS
        .led_state
        .store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    spawner.spawn(telem1_mavlink_task(telem1_tx, telem1_rx).unwrap());
    spawner.spawn(periph::gps_ubx_task(gps_tx, gps_rx).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    let rt_sensors = rt_loop::RtSensors {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        icm42688_ok,
        baro_ok,
    };
    let (p1_spawner, p2_spawner) = rt_loop::start_rt_executors();
    p2_spawner.spawn(rt_loop::p2_eskf_fusion_task(baro_prom, baro_ok, false, boot_params).unwrap());
    p1_spawner.spawn(rt_loop::p1_fast_control_task(rt_sensors, output_stage, boot_params).unwrap());
    core::future::pending::<()>().await;
}
