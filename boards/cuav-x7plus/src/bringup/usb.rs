//! USB OTG FS 双 CDC 复合设备（CDC0 = MAVLink，CDC1 = 调试控制台）及其任务。

use embassy_executor::Spawner;
use embassy_stm32::usb::{Config as UsbDriverConfig, Driver as UsbDriver};
use embassy_stm32::{peripherals, Peri};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State as CdcState};
use embassy_usb::{Builder as UsbBuilder, Config as UsbConfig};
use heapless::String;
use static_cell::StaticCell;

use crate::mavlink_tasks::{usb_device_task, usb_mavlink_task, usb_secondary_console_task};
use crate::Irqs;

pub(super) fn start(
    spawner: Spawner,
    usb: Peri<'static, peripherals::USB_OTG_FS>,
    dp: Peri<'static, peripherals::PA12>,
    dm: Peri<'static, peripherals::PA11>,
    serial: String<32>,
) {
    static EP_OUT_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    static CDC0_STATE: StaticCell<CdcState> = StaticCell::new();
    static CDC1_STATE: StaticCell<CdcState> = StaticCell::new();
    static USB_SERIAL_STR: StaticCell<String<32>> = StaticCell::new();
    let serial_static = USB_SERIAL_STR.init(serial);
    let mut drv_cfg = UsbDriverConfig::default();
    drv_cfg.vbus_detection = false;
    let driver = UsbDriver::new_fs(usb, Irqs, dp, dm, EP_OUT_BUF.init([0u8; 512]), drv_cfg);
    let mut usb_cfg = UsbConfig::new(0x1209, 0x5740);
    usb_cfg.manufacturer = Some("RustPilot");
    usb_cfg.product = Some(crate::board_generated::BOARD_NAME);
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
}
