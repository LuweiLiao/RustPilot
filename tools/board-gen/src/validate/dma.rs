//! R02：DMA 通道独占；R03：STM32H7 D3 域 `SPI6` 与 `BDMA` / SRAM4 的绑定。

use std::collections::BTreeMap;

use crate::schema::BoardSpec;

struct DmaUse<'a> {
    stream: &'a str,
    /// 同一 `user` 重复出现（共享 SPI 总线的多个 IMU）不算冲突。
    user: String,
    on_spi6: bool,
}

fn uses(spec: &BoardSpec) -> Vec<DmaUse<'_>> {
    let mut out = Vec::new();
    for imu in &spec.imu {
        let bus = imu.bus.to_ascii_uppercase();
        for (stream, dir) in [(&imu.dma_tx, "tx"), (&imu.dma_rx, "rx")] {
            out.extend(stream.as_deref().map(|stream| DmaUse {
                stream,
                user: format!("{bus}.{dir}"),
                on_spi6: bus == "SPI6",
            }));
        }
    }
    for uart in &spec.uart {
        for (stream, dir) in [(&uart.dma_tx, "tx"), (&uart.dma_rx, "rx")] {
            out.extend(stream.as_deref().map(|stream| DmaUse {
                stream,
                user: format!("SERIAL{} ({}).{dir}", uart.ap_serial_index, uart.periph),
                on_spi6: false,
            }));
        }
    }
    for group in &spec.pwm_group {
        out.extend(group.dma_up.as_deref().map(|stream| DmaUse {
            stream,
            user: format!("{}.up", group.timer),
            on_spi6: false,
        }));
    }
    out
}

pub(super) fn check(spec: &BoardSpec, errors: &mut Vec<String>) {
    let mut taken: BTreeMap<String, String> = BTreeMap::new();
    for dma in uses(spec) {
        let key = dma.stream.to_ascii_uppercase();
        if let Some(prev) = taken.insert(key.clone(), dma.user.clone()) {
            if prev != dma.user {
                errors.push(format!(
                    "[R02] DMA conflict on `{}`: `{prev}` vs `{}`",
                    dma.stream, dma.user
                ));
            }
        }
        if !spec.is_stm32h7() {
            continue;
        }
        let bdma = key.starts_with("BDMA");
        if dma.on_spi6 && !bdma {
            errors.push(format!(
                "[R03] `{}` uses `{}`: SPI6 is in the D3 domain and must use BDMA",
                dma.user, dma.stream
            ));
        } else if !dma.on_spi6 && bdma {
            errors.push(format!(
                "[R03] `{}` claims `{}`: BDMA is reserved for SPI6",
                dma.user, dma.stream
            ));
        } else if dma.on_spi6 && spec.memory.sram4_kb == Some(0) {
            errors.push(format!(
                "[R03] `{}` needs BDMA buffers in SRAM4 but sram4_kb = 0",
                dma.user
            ));
        }
    }
}
