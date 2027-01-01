use crate::elf32::Elf;
use board_gen::BoardSpec;
use std::{fs, path::Path};

pub fn read_board(dir: &Path) -> Result<BoardSpec, String> {
    let path = dir.join("board.toml");
    let text = fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    board_gen::parse_board_toml(&text).map_err(|e| e.to_string())
}

pub fn check(spec: &BoardSpec, elf: &Elf<'_>) -> Result<Vec<u8>, String> {
    let flash = spec.flash.as_ref().ok_or("missing Flash configuration")?;
    let mem = &spec.memory;
    let vector = elf
        .sections
        .get(".vector_table")
        .filter(|s| s.size != 0)
        .ok_or("missing or empty .vector_table")?;
    if vector.addr != flash.vtor_offset || vector.addr != flash.flash_origin {
        return Err(format!(
            ".vector_table {:#010x} != VTOR {:#010x} / Flash origin {:#010x}",
            vector.addr, flash.vtor_offset, flash.flash_origin
        ));
    }
    println!("{}  VTOR {:#010x}", spec.board.name, vector.addr);
    let size = |name: &str| elf.sections.get(name).map_or(0, |s| u64::from(s.size));
    let regions = [
        (
            "Flash",
            size(".vector_table") + size(".text") + size(".rodata") + size(".data"),
            flash.flash_kb,
        ),
        ("DTCM", size(".dtcm"), mem.dtcm_kb),
        (
            "AXI SRAM",
            size(".data") + size(".bss"),
            mem.axi_sram_kb.ok_or("missing axi_sram_kb")?,
        ),
        (
            "SRAM4",
            size(".sram4"),
            mem.sram4_kb.ok_or("missing sram4_kb")?,
        ),
    ];
    println!(
        "{:<10} {:>9} {:>10} {:>11} {:>8}",
        "Region", "Bytes", "KiB", "Budget KiB", "% used"
    );
    let mut errors = Vec::new();
    for (name, used, kb) in regions {
        if kb == 0 {
            return Err(format!("missing {name} budget"));
        }
        let limit = u64::from(kb) * 1024;
        let pct = used as f64 * 100.0 / limit as f64;
        println!(
            "{name:<10} {used:>9} {:>10.2} {kb:>11} {pct:>7.2}%",
            used as f64 / 1024.0
        );
        if used * 10 > limit * 9 {
            errors.push(format!("{name} exceeds 90% ({used}/{limit} bytes)"));
        }
    }
    if !errors.is_empty() {
        return Err(errors.join(", "));
    }
    let capacity = flash
        .flash_kb
        .checked_mul(1024)
        .ok_or("Flash size overflow")?;
    elf.flat_image(flash.flash_origin, capacity)
}
