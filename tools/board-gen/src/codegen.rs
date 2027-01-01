//! 把已校验的 `BoardSpec` 生成为固件 `include!` 的 Rust 常量。
//!
//! `include!` 的文件不允许内部属性 (`#![...]`)，所以 `allow(dead_code)` 写在每个条目上。

use std::fmt::{Debug, Display, Write};

use crate::schema::BoardSpec;

const ALLOW: &str = "#[allow(dead_code)]";

const DESCRIPTORS: &str = r#"
#[allow(dead_code)]
#[derive(Debug, Clone, Copy)]
pub struct BoardImuDesc {
    pub id: u8,
    pub driver: &'static str,
    pub bus: &'static str,
    pub cs_pin: &'static str,
    pub drdy_pin: Option<&'static str>,
    pub dma_tx: Option<&'static str>,
    pub dma_rx: Option<&'static str>,
    pub rotation: &'static str,
    pub sample_rate_hz: u32,
}

#[allow(dead_code)]
#[derive(Debug, Clone, Copy)]
pub struct BoardUartDesc {
    pub ap_serial_index: u8,
    pub periph: &'static str,
    pub tx_pin: Option<&'static str>,
    pub rx_pin: Option<&'static str>,
    pub default_protocol: Option<&'static str>,
    pub default_baud: Option<u32>,
}

#[allow(dead_code)]
#[derive(Debug, Clone, Copy)]
pub struct BoardPwmGroupDesc {
    pub group: u8,
    pub timer: &'static str,
    pub channels: &'static [u8],
    pub pins: &'static [&'static str],
    pub dshot_capable: bool,
    pub dma_up: Option<&'static str>,
    /// 固件是否实际初始化该组输出。
    pub driven: bool,
}
"#;

fn constant(out: &mut String, name: &str, ty: &str, value: impl Display) {
    // 向 String 写入不会失败。
    let _ = writeln!(out, "{ALLOW}\npub const {name}: {ty} = {value};");
}

fn quoted(value: impl Debug) -> String {
    format!("{value:?}")
}

fn table(out: &mut String, name: &str, ty: &str, rows: impl Iterator<Item = String>) {
    let body: String = rows.map(|row| format!("\n    {row},")).collect();
    constant(out, name, &format!("&[{ty}]"), format!("&[{body}\n]"));
}

/// 生成板级常量与 IMU / UART / PWM 描述表。没有 `[flash]` 的板卡不生成 `VTOR_ADDR`。
pub fn generate_board_rs(spec: &BoardSpec) -> String {
    let mut out = String::from("// 由 board-gen 根据 board.toml 生成，请勿手工修改。\n");
    out.push_str(DESCRIPTORS);

    let board = &spec.board;
    let name = board.display_name.as_ref().unwrap_or(&board.name);
    let core_hz = spec.clocks.as_ref().map_or(0, |c| c.m7_core_hz);
    let nocache = u64::from(spec.memory.dma_nocache_kb) * 1024;
    let channels: usize = spec.pwm_group.iter().map(|g| g.channels.len()).sum();

    constant(&mut out, "BOARD_NAME", "&str", quoted(name));
    constant(&mut out, "BOARD_ARCH", "&str", quoted(&board.arch));
    constant(&mut out, "BOARD_ID", "u16", board.board_id);
    constant(&mut out, "HSE_HZ", "u32", board.hse_hz);
    constant(&mut out, "M7_CORE_HZ", "u32", core_hz);
    if let Some(flash) = &spec.flash {
        let vtor = format!("{:#010x}", flash.vtor_offset);
        constant(&mut out, "VTOR_ADDR", "u32", vtor);
    }
    constant(&mut out, "DMA_NOCACHE_BYTES", "u64", nocache);
    constant(&mut out, "IMU_COUNT", "usize", spec.imu.len());
    constant(&mut out, "UART_COUNT", "usize", spec.uart.len());
    constant(&mut out, "CAN_COUNT", "usize", spec.can.len());
    constant(&mut out, "PWM_CHANNEL_COUNT", "usize", channels);

    let imus = spec.imu.iter().map(|i| {
        format!(
            "BoardImuDesc {{ id: {}, driver: {:?}, bus: {:?}, cs_pin: {:?}, drdy_pin: {:?}, \
             dma_tx: {:?}, dma_rx: {:?}, rotation: {:?}, sample_rate_hz: {} }}",
            i.id,
            i.driver,
            i.bus,
            i.cs_pin,
            i.drdy_pin,
            i.dma_tx,
            i.dma_rx,
            i.rotation,
            i.sample_rate_hz
        )
    });
    table(&mut out, "IMUS", "BoardImuDesc", imus);

    let uarts = spec.uart.iter().map(|u| {
        format!(
            "BoardUartDesc {{ ap_serial_index: {}, periph: {:?}, tx_pin: {:?}, rx_pin: {:?}, \
             default_protocol: {:?}, default_baud: {:?} }}",
            u.ap_serial_index, u.periph, u.tx_pin, u.rx_pin, u.default_protocol, u.default_baud
        )
    });
    table(&mut out, "UARTS", "BoardUartDesc", uarts);

    let groups = spec.pwm_group.iter().map(|g| {
        format!(
            "BoardPwmGroupDesc {{ group: {}, timer: {:?}, channels: &{:?}, pins: &{:?}, \
             dshot_capable: {}, dma_up: {:?}, driven: {} }}",
            g.group, g.timer, g.channels, g.pins, g.dshot_capable, g.dma_up, g.driven
        )
    });
    table(&mut out, "PWM_GROUPS", "BoardPwmGroupDesc", groups);
    out
}
