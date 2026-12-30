MEMORY
{
    /* Preserve CUAV X7+ factory 128KB ArduPilot Bootloader at 0x08000000..0x08020000 */
    FLASH : ORIGIN = 0x08020000, LENGTH = 1920K
    /* AXI SRAM (512KB) - DMA1/DMA2/USB/SDMMC accessible */
    RAM   : ORIGIN = 0x24000000, LENGTH = 512K
    /* DTCM (128KB) - 480MHz zero-wait CPU-only hot state (P1 4kHz control + P2 500Hz ESKF) */
    DTCM  : ORIGIN = 0x20000000, LENGTH = 128K
    /* ITCM (64KB) - 480MHz zero-wait instruction RAM */
    ITCM  : ORIGIN = 0x00000000, LENGTH = 64K
    /* SRAM4 (64KB, Domain D3) - BDMA accessible (SPI6 ICM-20689 #2 DMA buffers) */
    SRAM4 : ORIGIN = 0x38000000, LENGTH = 64K
}

SECTIONS
{
    .dtcm (NOLOAD) : ALIGN(8)
    {
        *(.dtcm .dtcm.*);
        . = ALIGN(8);
    } > DTCM

    .sram4 (NOLOAD) : ALIGN(8)
    {
        *(.sram4 .sram4.*);
        . = ALIGN(8);
    } > SRAM4
} INSERT AFTER .got;
