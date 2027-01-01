//! 通信口建立：遥控、数传、GPS、OSD 串口与 FDCAN1。

use embassy_stm32::can::{Can, CanConfigurator};
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::{BufferedUart, Config as UartConfig, DataBits, Parity, StopBits, Uart};
use embassy_stm32::{peripherals, Peri};
use static_cell::StaticCell;

use super::uart_baud;
use crate::Irqs;

/// `UART8`：初始按 SBUS 反相配置，之后由 `rc_uart8_task` 自适应切换。
pub(super) fn new_rc_uart(
    uart: Peri<'static, peripherals::UART8>,
    rx: Peri<'static, peripherals::PE0>,
    tx: Peri<'static, peripherals::PE1>,
) -> BufferedUart<'static> {
    static RC_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static RC_RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let mut cfg = UartConfig::default();
    cfg.baudrate = const { uart_baud("UART8") };
    cfg.data_bits = DataBits::DataBits8;
    cfg.parity = Parity::ParityEven;
    cfg.stop_bits = StopBits::STOP2;
    cfg.invert_rx = true;
    BufferedUart::new(
        uart,
        rx,
        tx,
        RC_TX_BUF.init([0u8; 64]),
        RC_RX_BUF.init([0u8; 128]),
        Irqs,
        cfg,
    )
    .unwrap()
}

pub(super) fn new_telem1_uart(
    uart: Peri<'static, peripherals::USART2>,
    rx: Peri<'static, peripherals::PD6>,
    tx: Peri<'static, peripherals::PD5>,
) -> BufferedUart<'static> {
    static TELEM1_TX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    static TELEM1_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut cfg = UartConfig::default();
    cfg.baudrate = const { uart_baud("USART2") };
    BufferedUart::new(
        uart,
        rx,
        tx,
        TELEM1_TX_BUF.init([0u8; 256]),
        TELEM1_RX_BUF.init([0u8; 256]),
        Irqs,
        cfg,
    )
    .unwrap()
}

pub(super) fn new_gps_uart(
    uart: Peri<'static, peripherals::USART1>,
    rx: Peri<'static, peripherals::PB7>,
    tx: Peri<'static, peripherals::PB6>,
) -> BufferedUart<'static> {
    static GPS_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static GPS_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut cfg = UartConfig::default();
    cfg.baudrate = const { uart_baud("USART1") };
    BufferedUart::new(
        uart,
        rx,
        tx,
        GPS_TX_BUF.init([0u8; 64]),
        GPS_RX_BUF.init([0u8; 256]),
        Irqs,
        cfg,
    )
    .unwrap()
}

pub(super) fn new_can1(
    can: Peri<'static, peripherals::FDCAN1>,
    rx: Peri<'static, peripherals::PI9>,
    tx: Peri<'static, peripherals::PH13>,
) -> Can<'static> {
    let mut cfg = CanConfigurator::new(can, rx, tx, Irqs);
    cfg.set_bitrate(1_000_000);
    cfg.into_normal_mode()
}

pub(super) fn new_osd_uart(
    uart: Peri<'static, peripherals::USART6>,
    rx: Peri<'static, peripherals::PG9>,
    tx: Peri<'static, peripherals::PG14>,
) -> Uart<'static, Blocking> {
    let mut cfg = UartConfig::default();
    cfg.baudrate = const { uart_baud("USART6") };
    Uart::new_blocking(uart, rx, tx, cfg).unwrap()
}
