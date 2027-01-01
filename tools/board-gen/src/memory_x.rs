//! STM32H7 (Cortex-M7) 链接脚本生成。区域基址由芯片决定，大小来自 `board.toml`。

use crate::schema::BoardSpec;

/// 链接脚本去掉注释和空行、压缩空白后的指令序列，用于比较两份脚本是否等价。
pub fn linker_directives(script: &str) -> Vec<String> {
    let mut code = String::new();
    let mut rest = script;
    while let Some((before, after)) = rest.split_once("/*") {
        code.push_str(before);
        rest = after.split_once("*/").map_or("", |(_, tail)| tail);
    }
    code.push_str(rest);
    code.lines()
        .map(|line| line.split_whitespace().collect::<Vec<_>>().join(" "))
        .filter(|line| !line.is_empty())
        .collect()
}

/// 没有 `[flash]` 时返回 `None`。输入应已通过 `validate_board`。
pub fn generate_memory_x(spec: &BoardSpec) -> Option<String> {
    let flash = spec.flash.as_ref()?;
    let mem = &spec.memory;
    Some(format!(
        r#"/* 由 board-gen 根据 board.toml 生成，请勿手工修改。 */
MEMORY
{{
    /* Application flash; the factory bootloader keeps everything below the origin */
    FLASH : ORIGIN = {origin:#010x}, LENGTH = {flash_kb}K
    /* AXI SRAM - DMA1/DMA2/USB/SDMMC accessible */
    RAM   : ORIGIN = 0x24000000, LENGTH = {axi}K
    /* DTCM - zero-wait CPU-only hot state */
    DTCM  : ORIGIN = 0x20000000, LENGTH = {dtcm}K
    /* ITCM - zero-wait instruction RAM */
    ITCM  : ORIGIN = 0x00000000, LENGTH = {itcm}K
    /* SRAM4 (Domain D3) - BDMA accessible (SPI6 DMA buffers) */
    SRAM4 : ORIGIN = 0x38000000, LENGTH = {sram4}K
}}

SECTIONS
{{
    .dtcm (NOLOAD) : ALIGN(8)
    {{
        *(.dtcm .dtcm.*);
        . = ALIGN(8);
    }} > DTCM

    .sram4 (NOLOAD) : ALIGN(8)
    {{
        *(.sram4 .sram4.*);
        . = ALIGN(8);
    }} > SRAM4
}} INSERT AFTER .got;
"#,
        origin = flash.flash_origin,
        flash_kb = flash.flash_kb,
        axi = mem.axi_sram_kb.unwrap_or(0),
        dtcm = mem.dtcm_kb,
        itcm = mem.itcm_kb,
        sram4 = mem.sram4_kb.unwrap_or(0),
    ))
}
