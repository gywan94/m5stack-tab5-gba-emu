# ESP-IDF Integration — end-to-end guide for the AOT-compiled GBA app

This document walks through how a `.gba` ROM becomes a working binary on
the M5Stack Tab5 (ESP32-P4) via the AOT pipeline + the `apps/gba_aot_tab5/`
demo app. It complements the Python-side `README.md` (which describes
the translator) and `apps/gba_aot_tab5/README.md` (which describes the
app).

**Build verified** — `idf.py build` succeeds for the app as shipped (no
AOT blob linked) on ESP-IDF v5.5.2 with `C:\Espressif\tools\riscv32-esp-elf\
esp-14.2.0_20251107`. Output: `apps/gba_aot_tab5/build/gba_aot_tab5_app.bin`
≈ 639 KB, fits in the 4 MB factory partition (85% free).

## Pipeline overview

```
┌──────────────────┐    ┌─────────────────────┐    ┌──────────────────┐
│   .gba ROM       │ ─► │  python -m gba_aot   │ ─► │   game.elf       │
│  (cart header,   │    │  (ARM/THUMB → RV32,  │    │  (ELF32 LSB,     │
│   32 MB max,     │    │   link HAL stubs,    │    │   .text.gba +    │
│   code+data+tiles│    │   emit ELF writer)   │    │   .rodata +      │
│   +palette+IO)   │    │                      │    │   .data)         │
└──────────────────┘    └─────────────────────┘    └────────┬─────────┘
                                                            │  objcopy
                                                            ▼
                                                    ┌──────────────────┐
                                                    │   game.bin       │
                                                    │  (flat binary,   │
                                                    │   loadable segs) │
                                                    └────────┬─────────┘
                                                             │  xxd -i
                                                             ▼
                                                    ┌──────────────────┐
                                                    │  gba_aot_blob.c  │
                                                    │  const uint8_t   │
                                                    │   aot_blob_data[]│
                                                    │  const uint32_t  │
                                                    │   aot_blob_size  │
                                                    └────────┬─────────┘
                                                             │  idf.py build
                                                             ▼
                                                    ┌──────────────────┐
                                                    │  gba_aot_tab5.elf│
                                                    │  (links blob +   │
                                                    │   runtime HAL +  │
                                                    │   app + IDF)     │
                                                    └────────┬─────────┘
                                                             │  idf.py flash
                                                             ▼
                                                    ┌──────────────────┐
                                                    │  ESP32-P4 flash  │
                                                    │  runs gba_       │
                                                    │   aot_tab5.bin   │
                                                    └──────────────────┘
```

## Step-by-step

### 1. Python AOT compile (host)

```powershell
cd tools\gba_aot
python -m gba_aot C:\roms\tetris.gba -o ..\..\build\aot\tetris.elf --stats
```

What you get in `tetris.elf`:

- `.text.gba` — translated RV32 code, one subroutine per ARM/THUMB basic
  block. Each block symbol is `block_<guest_pc>` (e.g. `block_08000000`).
- `.rodata` — `block_table[]` (one entry per block: `{pc, fn_offset}`),
  the original `.gba` ROM bytes (used for game data the translator
  didn't recognize as instructions — strings, sprites, tilemaps), and
  the BIOS HLE stub sources emitted by `bios_hle.py`.
- `.data`, `.bss` — runtime statics.

The ELF is RV32 only and uses **the same memory layout** as the ESP-IDF
runtime HAL (IWRAM/EWRAM/VRAM/IO/Palette), so the symbols line up at
link time.

### 2. ELF → flat binary

```powershell
& "C:\Espressif\tools\riscv32-esp-elf\esp-14.2.0_20251107\riscv32-esp-elf\bin\riscv32-esp-elf-objcopy.exe" `
    -O binary build\aot\tetris.elf build\aot\tetris.bin
```

Why `-O binary` instead of using the ELF directly?
- The `.gba` ROM can be up to 32 MB. ELF headers + debug info would
  waste flash and complicate linking.
- `objcopy -O binary` lays out only the loaded segments, matching the
  P4 memory map (IRAM/DRAM/PSRAM). The runtime's symbols
  (`gba_rom`, `gba_rom_size`) point into this blob via the embedded C
  array.

### 3. Binary → C array

```powershell
xxd -i build\aot\tetris.bin > apps\gba_aot_tab5\main\gba_aot_blob.c
```

Produces:

```c
const uint8_t aot_blob_data[] = { 0x14, 0x00, 0x00, 0xea, ... };
const uint32_t aot_blob_size = 12345678;
```

`apps/gba_aot_tab5/main/CMakeLists.txt` auto-detects `gba_aot_blob.c`
at configure time and adds it to the app's source list. Without the
file, the runtime exposes weak stubs so the app still builds (it shows
the build-help splash on boot instead of running the game).

### 4. Build the firmware

```powershell
. C:\Espressif\frameworks\esp-idf-v5.5.2\export.ps1
cd apps\gba_aot_tab5
idf.py build
```

The ESP-IDF RV32 linker pulls in:

- `components/gba_aot_runtime/app_hal.c` — defines `block_entry`,
  `block_table`, `block_table_size`, `gba_rom`, `gba_rom_size`,
  `gba_iwram/ewram/vram/oam/palette`, `hal_lw/sw/lbu/sb/lhu/sh/lb/lh`,
  `hal_jump_to`, `hal_frame_tick`, `hal_swi_hle`, `gba_state_t`.
- `apps/gba_aot_tab5/main/main.c` — boot + frame loop.
- `apps/gba_aot_tab5/main/gba_aot_blob.c` — the embedded blob, linked
  into `.rodata`.

When the blob is present, the linker resolves `gba_rom[]` to point at
`aot_blob_data + offset_in_blob` (the offset is computed by the AOT
ELF writer based on where `.rodata` lands in the loaded image).
Without the blob, the runtime's weak stubs satisfy the symbols with
zero/sentinel values and the app shows the splash.

### 5. Flash & run

```powershell
idf.py -p COM4 -b 460800 flash
```

On boot:

1. `app_init()` (from `components/app_common/`) — NVS, bsp init, PPA
   engine, ES8388 audio codec, ST7701 panel, SD card, USB HID gamepad.
2. `aot_runtime_init()` — allocates 32K+256K+96K+1K+1K = 386 KB of
   PSRAM for the GBA memory regions; clears them; initializes
   `gba_state_t` (SP = IWRAM[0x7FF8], CPSR = SVC mode); resets
   `hal_vblank_count` and `s_keyinput`.
3. If `aot_blob_size > 0 && block_table_size > 0`: enters the render
   loop. Otherwise: shows the red "GBA AOT TAB5 / NO AOT PAYLOAD FOUND"
   splash and blocks on MENU.
4. The render loop calls `aot_runtime_run_one_frame()`:
   - `hal_frame_tick()` — increments `hal_vblank_count`.
   - `block_entry(state)` — runs the translated entry block (PC 0x08000000
     for most carts). The block sets `state.next_pc` to the next block
     to execute.
   - `while (!state.halt) hal_jump_to(state, state.next_pc)` — linear
     scan of `block_table[]`, calls the matching block fn.
5. After each frame: blit `gba_vram[0..240*160*2]` (RGB565 LE) to the
   panel via `ili9341_write_frame_rgb565_custom(buf, 240, 160, 3.0f,
   false)` — 3× scale → 720×480 portrait, matching `apps/gba_tab5/`.
   Then read USB gamepad, convert to GBA KEYINPUT layout, and write to
   the runtime via `aot_runtime_set_keys()`.
6. MENU pressed → `app_return_to_launcher()` → `esp_restart()`.

## Link-time symbol map

| AOT ELF symbol     | Provided by                                |
|--------------------|--------------------------------------------|
| `block_entry`      | `components/gba_aot_runtime/app_hal.c` (weak) → `gba_aot_blob.c` (strong, when present) |
| `block_<pc>`       | `gba_aot_blob.c` (one per block)           |
| `block_table[]`    | `gba_aot_blob.c` → weak fallback in runtime |
| `block_table_size` | `gba_aot_blob.c` → weak fallback 0 in runtime |
| `gba_rom[]`        | `gba_aot_blob.c` → weak fallback empty in runtime |
| `gba_rom_size`     | `gba_aot_blob.c` → weak fallback 0 in runtime |
| `gba_iwram`/`ewram`/`vram`/`oam`/`palette` | runtime (heap_caps PSRAM) |
| `hal_lw`/`sw`/`lbu`/`sb`/`lhu`/`sh`/`lb`/`lh` | runtime |
| `hal_jump_to`      | runtime                                    |
| `hal_frame_tick`   | runtime                                    |
| `hal_swi_hle`      | runtime (minimal) → future full impl in blob |
| `gba_state_t`      | runtime (152 bytes, _Static_assert'd)      |
| `hal_vblank_count` | runtime (`volatile uint32_t`)              |

When `gba_aot_blob.c` is present, every "weak fallback" row in the
right column is overridden by the blob's strong definition. When it's
absent, the weak defaults keep the linker happy and the app falls back
to the splash.

## Future work / open items

- **Full ARM/THUMB decoder coverage** — currently a subset (DP/MUL/
  load-store/branch/MRS-MSR/SWI) translates; THUMB high-register and
  long-branch merging are placeholders. Owned by other coder session.
- **SMC (self-modifying code) detection** — `hal_sw`/`hal_sb`/`hal_sh`
  need hooks into a block-cache invalidator. Other session.
- **PPU integration** — mGBA's `video-software.c` as a static lib
  linked into the AOT ELF (or into the runtime as a separate component).
  Currently the AOT runtime has no software renderer; the display blit
  shows whatever the AOT code happens to write into `gba_vram`.
- **Audio** — `odroid_audio_init(48000)` is called but `hal_apu_submit`
  isn't implemented. The runtime has a hook for it; needs the APU
  translation layer.
- **Save (.sav) I/O** — `.sav` next to the ROM, mapped into
  `gba_sram`/`gba_flash` regions. Future.
- **Linker script for flash partition** — `components/gba_aot_runtime/
  linker_ext.ld` reserves a `.gba_payload` section for a future
  `esp_partition_mmap()` approach. Today's blobs go in `.rodata`.
- **BIOS HLE** — the inline stub in `app_hal.c` covers Halt, VBlank,
  Div, Sqrt, CpuSet. `bios_hle.py` emits the full set as C source
  (`SWI_HANDLERS_C`); when linked, its `gba_state_t` typedef will
  collide with the one in `app_hal.c`. Move the typedef to a shared
  header before adding the generated source.

## Quick reference

| Action                          | Command                                                                              |
|---------------------------------|--------------------------------------------------------------------------------------|
| List translatable blocks        | `python -m gba_aot game.gba --list --stats`                                          |
| AOT compile ROM                 | `python -m gba_aot game.gba -o game.elf --stats`                                     |
| Strip ELF → binary              | `riscv32-esp-elf-objcopy -O binary game.elf game.bin`                                |
| Convert to C array              | `xxd -i game.bin > apps\gba_aot_tab5\main\gba_aot_blob.c`                            |
| One-shot wrapper (does all 4)   | `.\tools\build_aot.ps1 -Rom game.gba`                                                |
| Build app (verified)            | `cd apps\gba_aot_tab5 && idf.py build`                                               |
| Flash                           | `idf.py -p COM4 -b 460800 flash`                                                     |
| Iterate on app code only        | `idf.py build` (skip build_aot.ps1)                                                  |
| Build + flash (project wrapper) | `.\tools\build_flash.ps1 -App gba_aot_tab5 -Port COM4`                               |

## Verified build configurations

- ✅ No `gba_aot_blob.c` present (splash fallback) — `gba_aot_tab5_app.bin` 639 KB
- ✅ Synthetic 64-byte test blob present — links, blob path exercised
- ✅ Empty placeholder `gba_aot_blob.c` present — links via weak defaults