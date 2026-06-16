/* Minimal RV32 linker script. Adapted from ESP-IDF's esp32p4 linker. */

OUTPUT_ARCH("riscv")
ENTRY(_start)

MEMORY
{
    /* The P4 has internal SRAM (typically 128..768 KB) and PSRAM (8 MB).
       For first cut we lay everything into IRAM/DRAM/PSRAM via the
       default sections; the linker decides placement. */
    RAM (rwx)   : ORIGIN = 0x40800000, LENGTH = 256K
    PSRAM (rwx) : ORIGIN = 0x70000000, LENGTH = 8M
}

SECTIONS
{
    .text : ALIGN(4)
    {
        _text_start = .;
        *(.text.start)
        *(.text.gba)
        *(.text.gba_block)
        *(.text)
        *(.text.*)
        _text_end = .;
    } > RAM

    .rodata : ALIGN(4)
    {
        _rodata_start = .;
        *(.rodata)
        *(.rodata.*)
        /* The ROM blob lives here. */
        . = ALIGN(16);
        _gba_rom_start = .;
        *(.gba_rom)
        _gba_rom_end = .;
        _rodata_end = .;
    } > RAM

    .data : ALIGN(4)
    {
        _data_start = .;
        *(.data)
        *(.data.*)
        _data_end = .;
    } > RAM AT > RAM
    _data_load_start = LOADADDR(.data);

    .bss (NOLOAD) : ALIGN(4)
    {
        _bss_start = .;
        *(.bss)
        *(.bss.*)
        *(.gba_iwram)
        *(.gba_ewram)
        *(.gba_vram)
        *(.gba_oam)
        *(.gba_palette)
        _bss_end = .;
    } > RAM

    _stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
