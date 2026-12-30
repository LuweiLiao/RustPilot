#![forbid(unsafe_code)]

//! `board-gen`: 声明式板级配置文件（`board.toml`）静态防冲突校验器。
//!
//! 自动检查：
//! 1. 引脚重复占用冲突（IMU / UART / CAN / PWM 全量交叉校验）
//! 2. DMA 通道重复占用冲突
//! 3. SERVO 编号冲突及通道/引脚数量一致性
//! 4. Cortex-M7 `dma_nocache_kb` 2^N 自然对齐（MPU 硬件要求）
//! 5. ArduPilot `ap_serial_index` 重复占用校验

use std::collections::{BTreeMap, BTreeSet};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process;

use serde::Deserialize;

#[derive(Debug, Deserialize)]
struct BoardSpec {
    board: BoardHeader,
    memory: MemorySpec,
    #[serde(default)]
    imu: Vec<ImuSpec>,
    #[serde(default)]
    uart: Vec<UartSpec>,
    #[serde(default)]
    can: Vec<CanSpec>,
    #[serde(default)]
    pwm_group: Vec<PwmGroupSpec>,
}

#[derive(Debug, Deserialize)]
struct BoardHeader {
    name: String,
    arch: String,
    topology: String,
}

#[derive(Debug, Deserialize)]
struct MemorySpec {
    dma_nocache_kb: u32,
}

#[derive(Debug, Deserialize)]
struct ImuSpec {
    id: u8,
    bus: String,
    cs_pin: String,
    drdy_pin: Option<String>,
    dma_tx: Option<String>,
    dma_rx: Option<String>,
}

#[derive(Debug, Deserialize)]
struct UartSpec {
    ap_serial_index: u8,
    periph: String,
    tx_pin: Option<String>,
    rx_pin: Option<String>,
    dma_tx: Option<String>,
    dma_rx: Option<String>,
}

#[derive(Debug, Deserialize)]
struct CanSpec {
    index: u8,
    periph: String,
    tx_pin: String,
    rx_pin: String,
}

#[derive(Debug, Deserialize)]
struct PwmGroupSpec {
    group: u8,
    timer: String,
    channels: Vec<u8>,
    pins: Vec<String>,
}

fn claim_resource(
    map: &mut BTreeMap<String, String>,
    errors: &mut Vec<String>,
    kind: &str,
    key: &str,
    owner: String,
) {
    if let Some(prev) = map.insert(key.to_string(), owner.clone()) {
        errors.push(format!("{kind} conflict on `{key}`: `{prev}` vs `{owner}`"));
    }
}

fn validate_board(spec: &BoardSpec) -> Result<(), Vec<String>> {
    let mut errors = Vec::new();
    let mut pins: BTreeMap<String, String> = BTreeMap::new();
    let mut dmas: BTreeMap<String, String> = BTreeMap::new();
    let mut serials: BTreeSet<u8> = BTreeSet::new();
    let mut servos: BTreeSet<u8> = BTreeSet::new();
    let mut timers: BTreeSet<String> = BTreeSet::new();

    // MPU 2^N alignment check for MCU targets
    if spec.board.topology != "host-sim" {
        let kb = spec.memory.dma_nocache_kb;
        if kb == 0 || !kb.is_power_of_two() {
            errors.push(format!(
                "MPU alignment error: dma_nocache_kb={kb} must be a non-zero power of two"
            ));
        }
    }

    for imu in &spec.imu {
        claim_resource(&mut pins, &mut errors, "Pin", &imu.cs_pin, format!("IMU{}.cs ({})", imu.id, imu.bus));
        if let Some(ref drdy) = imu.drdy_pin {
            claim_resource(&mut pins, &mut errors, "Pin", drdy, format!("IMU{}.drdy", imu.id));
        }
        if let Some(ref tx) = imu.dma_tx {
            claim_resource(&mut dmas, &mut errors, "DMA", tx, format!("IMU{}.dma_tx", imu.id));
        }
        if let Some(ref rx) = imu.dma_rx {
            claim_resource(&mut dmas, &mut errors, "DMA", rx, format!("IMU{}.dma_rx", imu.id));
        }
    }

    for uart in &spec.uart {
        if !serials.insert(uart.ap_serial_index) {
            errors.push(format!(
                "Duplicate ArduPilot SERIAL{} assignment ({})",
                uart.ap_serial_index, uart.periph
            ));
        }
        if let Some(ref tx) = uart.tx_pin {
            claim_resource(&mut pins, &mut errors, "Pin", tx, format!("SERIAL{}.tx ({})", uart.ap_serial_index, uart.periph));
        }
        if let Some(ref rx) = uart.rx_pin {
            claim_resource(&mut pins, &mut errors, "Pin", rx, format!("SERIAL{}.rx ({})", uart.ap_serial_index, uart.periph));
        }
        if let Some(ref tx) = uart.dma_tx {
            claim_resource(&mut dmas, &mut errors, "DMA", tx, format!("SERIAL{}.dma_tx", uart.ap_serial_index));
        }
        if let Some(ref rx) = uart.dma_rx {
            claim_resource(&mut dmas, &mut errors, "DMA", rx, format!("SERIAL{}.dma_rx", uart.ap_serial_index));
        }
    }

    for can in &spec.can {
        claim_resource(&mut pins, &mut errors, "Pin", &can.tx_pin, format!("CAN{}.tx ({})", can.index, can.periph));
        claim_resource(&mut pins, &mut errors, "Pin", &can.rx_pin, format!("CAN{}.rx ({})", can.index, can.periph));
    }

    for grp in &spec.pwm_group {
        if !timers.insert(grp.timer.clone()) {
            errors.push(format!("Duplicate PWM timer `{}` in group {}", grp.timer, grp.group));
        }
        if grp.channels.len() != grp.pins.len() {
            errors.push(format!(
                "PWM group {} channel/pin count mismatch ({} vs {})",
                grp.group,
                grp.channels.len(),
                grp.pins.len()
            ));
        }
        for (&ch, pin) in grp.channels.iter().zip(grp.pins.iter()) {
            if ch == 0 || ch > 16 {
                errors.push(format!("SERVO{ch} out of supported 1..=16 range"));
            }
            if !servos.insert(ch) {
                errors.push(format!("Duplicate SERVO{ch} assignment in PWM group {}", grp.group));
            }
            claim_resource(&mut pins, &mut errors, "Pin", pin, format!("SERVO{ch} ({})", grp.timer));
        }
    }

    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors)
    }
}

fn collect_board_tomls(root: &Path, out: &mut Vec<PathBuf>) {
    if root.is_file() {
        out.push(root.to_path_buf());
        return;
    }
    if let Ok(entries) = fs::read_dir(root) {
        let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
        paths.sort();
        for p in paths {
            if p.is_dir() {
                let candidate = p.join("board.toml");
                if candidate.is_file() {
                    out.push(candidate);
                }
            }
        }
    }
}

fn main() {
    let target = env::args().nth(1).unwrap_or_else(|| "boards".to_string());
    let mut files = Vec::new();
    collect_board_tomls(Path::new(&target), &mut files);
    if files.is_empty() {
        eprintln!("[board-gen] No board.toml found under `{target}`");
        process::exit(1);
    }

    let mut failed = false;
    for path in &files {
        let raw = fs::read_to_string(path).unwrap_or_else(|e| {
            eprintln!("[board-gen] Failed to read {}: {e}", path.display());
            process::exit(1);
        });
        let spec: BoardSpec = toml::from_str(&raw).unwrap_or_else(|e| {
            eprintln!("[board-gen] Invalid TOML in {}: {e}", path.display());
            process::exit(1);
        });
        match validate_board(&spec) {
            Ok(()) => {
                println!(
                    "[board-gen] OK  {:20} arch={:12} topology={:11} imus={} uarts={} cans={} pwm_groups={}",
                    spec.board.name,
                    spec.board.arch,
                    spec.board.topology,
                    spec.imu.len(),
                    spec.uart.len(),
                    spec.can.len(),
                    spec.pwm_group.len()
                );
            }
            Err(errs) => {
                failed = true;
                eprintln!("[board-gen] ERR {} ({}):", spec.board.name, path.display());
                for err in errs {
                    eprintln!("  - {err}");
                }
            }
        }
    }

    if failed {
        process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_pin_and_mpu_conflicts() {
        let bad_toml = r#"
            [board]
            name = "bad-fc"
            arch = "gd32h757"
            topology = "single-core"

            [memory]
            dma_nocache_kb = 48

            [[imu]]
            id = 0
            bus = "SPI0"
            cs_pin = "PA4"
            dma_tx = "DMA0_CH0"

            [[uart]]
            ap_serial_index = 1
            periph = "USART0"
            tx_pin = "PA4"
            dma_tx = "DMA0_CH0"
        "#;
        let spec: BoardSpec = toml::from_str(bad_toml).unwrap();
        let errs = validate_board(&spec).unwrap_err();
        assert_eq!(errs.len(), 3, "expected MPU + pin + DMA errors: {errs:?}");
    }
}
