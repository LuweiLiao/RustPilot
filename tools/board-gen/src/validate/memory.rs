//! R06：MPU 区域大小；R07：Flash / VTOR 布局；R12：内存区域预算。

use crate::schema::{BoardSpec, FlashSpec};

/// STM32H743 / H753 片内 Flash 地址范围（2 MiB 双 Bank）。
const STM32_FLASH: std::ops::RangeInclusive<u64> = 0x0800_0000..=0x0820_0000;

pub(super) fn check(spec: &BoardSpec, errors: &mut Vec<String>) {
    let mem = &spec.memory;
    let nocache = mem.dma_nocache_kb;
    if !spec.is_host_sim() && !nocache.is_power_of_two() {
        errors.push(format!(
            "[R06] dma_nocache_kb = {nocache} must be a non-zero power of two (MPU region)"
        ));
    }
    if let Some(flash) = &spec.flash {
        check_flash(spec, flash, errors);
    }

    let budgets = [
        ("dma_nocache_kb", nocache, "axi_sram_kb", mem.axi_sram_kb),
        ("dma_nocache_kb", nocache, "sram123_kb", mem.sram123_kb),
        (
            "script_arena_kb",
            mem.script_arena_kb,
            "axi_sram_kb",
            mem.axi_sram_kb,
        ),
    ];
    for (what, need, region, size) in budgets {
        if let Some(size) = size.filter(|&size| need > size) {
            errors.push(format!(
                "[R12] {what} = {need} does not fit in {region} = {size}"
            ));
        }
    }
}

fn check_flash(spec: &BoardSpec, flash: &FlashSpec, errors: &mut Vec<String>) {
    let (origin, vtor) = (flash.flash_origin, flash.vtor_offset);
    // 向量表按“不小于表长的 2 的幂”对齐：STM32H7 有 166 项 (664 B)，需要 0x400。
    let align = if spec.is_stm32h7() { 0x400 } else { 0x200 };
    if vtor % align != 0 {
        errors.push(format!(
            "[R07] vtor_offset {vtor:#010x} is not aligned to {align:#x}"
        ));
    }
    if vtor != origin {
        errors.push(format!(
            "[R07] vtor_offset {vtor:#010x} != flash_origin {origin:#010x}: \
             cortex-m-rt places the vector table at the FLASH origin"
        ));
    }
    let end = u64::from(origin) + u64::from(flash.flash_kb) * 1024;
    let inside = STM32_FLASH.contains(&u64::from(origin)) && STM32_FLASH.contains(&end);
    if flash.flash_kb == 0 || (spec.is_stm32() && !inside) {
        errors.push(format!(
            "[R07] flash {origin:#010x} + {} KiB is outside STM32 flash",
            flash.flash_kb
        ));
    }
    if !spec.is_stm32h7() {
        errors.push("[R07] [flash] is only supported for STM32H7 (memory.x layout)".into());
    }
    let mem = &spec.memory;
    let regions = [
        ("itcm_kb", mem.itcm_kb),
        ("dtcm_kb", mem.dtcm_kb),
        ("axi_sram_kb", mem.axi_sram_kb.unwrap_or(0)),
        ("sram4_kb", mem.sram4_kb.unwrap_or(0)),
    ];
    for (name, size) in regions {
        if size == 0 {
            errors.push(format!("[R07] [flash] requires a non-zero {name}"));
        }
    }
}
