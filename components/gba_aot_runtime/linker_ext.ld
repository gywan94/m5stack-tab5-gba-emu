/* linker_ext.ld — extra linker section definitions for the AOT runtime.
 *
 * Included by ESP-IDF's generated linker script via the
 * EXTRA_LDFLAGS / -T ... flag we set in CMakeLists.txt. Defines a custom
 * .gba_rom section that holds the embedded AOT ELF bytes (when present)
 * and pins the GBA memory regions into PSRAM with explicit alignment.
 *
 * Why a separate file? The standard ESP-IDF linker script lives in
 * $IDF_PATH/components/riscv/ld/esp32p4.ld and we don't want to fork
 * it. Instead we feed this fragment via -T after the default script;
 * the SECTIONS command merges by name, so any section declared here
 * gets added to the output binary in addition to IDF's defaults.
 *
 * NOTE: For the first cut, the AOT ELF is linked into .rodata (via the
 * generated gba_aot_blob.c). This linker fragment is reserved for a
 * future iteration where the AOT ELF is placed into a dedicated flash
 * partition and mmap'd via esp_partition_mmap(). The symbol exports
 * (gba_rom, gba_rom_size, block_table, block_table_size) work either
 * way because the linker resolves them at link time.
 */

SECTIONS {
    /* Reserved: future dedicated AOT payload section. The current
     * implementation just lets the linker place gba_rom/block_table
     * inside the standard .rodata section. Kept here so a switch to
     * flash-partition loading only requires editing this file + the
     * aot_runtime_init() boot sequence. */
    .gba_payload (NOLOAD) : ALIGN(16)
    {
        _gba_payload_start = .;
        KEEP(*(.gba_payload))
        _gba_payload_end = .;
    } > default_rodata_seg
}

INSERT AFTER .rodata;