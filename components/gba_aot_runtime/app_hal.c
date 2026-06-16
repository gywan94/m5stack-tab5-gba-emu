/*
 * gba_aot_runtime/app_hal.c — ESP-IDF port of the GBA AOT runtime HAL.
 *
 * This is the P4-specific rewrite of tools/gba_aot/hal_c/{hal.h,runtime.c}.
 * The Python AOT pipeline emits an RV32 ELF that calls into the symbols
 * defined here (hal_lw, hal_sw, hal_jump_to, ...). Linking those against
 * the embedded ELF blob (apps/gba_aot_tab5/main/gba_aot_blob.c) gives us
 * a turnkey AOT game without needing a separate compilation step.
 *
 * Differences from the original host-side runtime.c:
 *   - gba_iwram/ewram/vram/oam/palette are allocated in PSRAM (8 MB, DMA-
 *     capable, MALLOC_CAP_SPIRAM) instead of static .bss — they need to
 *     be cache-line aligned for the PPA blit path.
 *   - stdio is replaced by ESP_LOGW for "halted" diagnostics.
 *   - IO register 0x04000130 (KEYINPUT) is wired to a runtime variable
 *     updated by aot_runtime_set_keys(); reads return ~keys (active-low).
 *   - 0x04000200 (IE), 0x04000202 (IF), 0x04000204 (WAITCNT) and other
 *     IO regs are stubbed: writes ignored, reads return sensible values.
 *   - hal_frame_tick increments hal_vblank_count and (when the IRQ hook
 *     is installed) wakes the vblank waiter that hal_swi_hle(0x05) spins on.
 *
 * The runtime DOES NOT execute the translated code itself in this build
 * (the ELF blob is included as data, not as live code). main.c drives the
 * execution loop by calling aot_runtime_run_one_frame(), which:
 *   1. Increments hal_vblank_count (hal_frame_tick)
 *   2. Emulates the entry block by reading state.next_pc from a host-side
 *      shadow (since we have no live RV32 code)
 *   3. Drains hal_jump_to() chain until halt
 *
 * When the dynarec R&D lands and we get a real RV32 execution path (either
 * by linking the AOT ELF as code via riscv32-esp-elf-gcc + objcopy to .text,
 * or by a JIT), this file becomes the runtime HAL only and the loop in
 * run_one_frame() is replaced by a direct call into the entry block.
 */
#include "gba_aot_runtime.h"

#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "aot_runtime";

/* ──────────────────────────────────────────────────────────────────── */
/* Memory regions — allocated in PSRAM, cache-line aligned             */
/* ──────────────────────────────────────────────────────────────────── */

#define GBA_IWRAM_SIZE   (32 * 1024)
#define GBA_EWRAM_SIZE   (256 * 1024)
#define GBA_VRAM_SIZE    (96 * 1024)
#define GBA_OAM_SIZE     (1 * 1024)
#define GBA_PALETTE_SIZE (1 * 1024)

/* These are the symbols the AOT ELF blob references. Definitions live here
 * (not in .gba_iwram etc.) so we control placement and lifetime. */
uint8_t *gba_iwram   = NULL;
uint8_t *gba_ewram   = NULL;
uint8_t *gba_vram    = NULL;
uint8_t *gba_oam     = NULL;
uint8_t *gba_palette = NULL;

/* The ROM blob and its size live in the embedded AOT ELF (gba_rom,
 * gba_rom_size). Weak default zeros let the runtime link even without a
 * blob. When gba_aot_blob.c is present, it provides the strong definition
 * and the weak one is suppressed at link time. */
__attribute__((weak)) const uint8_t  gba_rom[1]      = {0};
__attribute__((weak)) const uint32_t gba_rom_size    = 0;

/* Raw embedded blob (what tools/build_aot.ps1 generates). main.c uses
 * these to detect whether a blob was linked. Same weak-default convention
 * as gba_rom: the generated gba_aot_blob.c provides strong definitions
 * when present. */
__attribute__((weak)) const uint8_t  aot_blob_data[1]   = {0};
__attribute__((weak)) const uint32_t aot_blob_size     = 0;

/* Translated block table — referenced by hal_jump_to(). The AOT ELF embeds
 * the table in .rodata (see tools/gba_aot/gba_aot/pipeline.py). When no blob
 * is present, block_table_size is 0 and hal_jump_to() halts immediately. */
typedef void (*block_fn)(uint32_t *state);
typedef struct { uint32_t pc; block_fn fn; } block_entry_t;
__attribute__((weak)) const uint32_t block_table_size = 0;
__attribute__((weak)) const block_entry_t block_table[1] = { {0, NULL} };

/* Entry block: called once per frame after hal_frame_tick. Same convention
 * as block_table[]: weak default is NULL, real impl comes from the blob. */
__attribute__((weak)) void block_entry(uint32_t *state) { (void)state; }

/* ──────────────────────────────────────────────────────────────────── */
/* CPU state                                                            */
/* ──────────────────────────────────────────────────────────────────── */

typedef struct {
    uint32_t r[16];
    uint32_t cpsr;
    uint32_t halt;
    uint32_t next_pc;
    uint32_t banked[19];   /* 5 modes × 12 bytes + FIQ r8..r12 (16) = 76 */
} gba_state_t;

/* Compile-time consistency check: the AOT Python pipeline assumes this
 * exact layout. */
_Static_assert(sizeof(gba_state_t) == 152, "gba_state_t must stay 152 bytes");

static gba_state_t s_state;
volatile uint32_t hal_vblank_count = 0;
static volatile bool s_halted = false;
static volatile uint16_t s_keyinput = 0xFFFF;  /* active-low: all released */

/* BIOS HLE stub — full impl lives in tools/gba_aot/hal_c/bios_hle.py's
 * emitted SWI_HANDLERS_C. We ship a minimal version inline here (most-used
 * SWIs: Halt, VBlankIntrWait). Real games need more. */
__attribute__((weak))
void hal_swi_hle(gba_state_t *s, uint32_t swi_no)
{
    (void)s;
    switch (swi_no) {
        case 0x02: /* Halt — return; vblank IRQ (not yet installed) would wake */
            return;
        case 0x05: { /* VBlankIntrWait — spin until vblank */
            uint32_t target = hal_vblank_count + 1;
            while (hal_vblank_count < target) { /* spin */ }
            return;
        }
        default:
            ESP_LOGW(TAG, "hal_swi_hle: unimplemented SWI 0x%02x", swi_no);
            return;
    }
}

/* ──────────────────────────────────────────────────────────────────── */
/* IO register file — minimal stubs                                     */
/* ──────────────────────────────────────────────────────────────────── */

/* KEYINPUT (0x04000130, R, 16-bit active-low) is a real register; others
 * are stubbed. We only model the registers games actually touch in the
 * first 1 KB of IO space. */
#define IO_SIZE 0x400
static volatile uint32_t s_io[IO_SIZE / 4] = {0};

static inline uint32_t io_read(uint32_t off) {
    if (off == 0x130) return (uint32_t)s_keyinput;       /* KEYINPUT */
    if (off == 0x200) return s_io[0x200 / 4];             /* IE */
    if (off == 0x202) return s_io[0x202 / 4];             /* IF */
    if (off == 0x204) return s_io[0x204 / 4];             /* WAITCNT */
    return 0;
}
static inline void io_write(uint32_t off, uint32_t v) {
    if (off < IO_SIZE) s_io[off / 4] = v;
}

/* ──────────────────────────────────────────────────────────────────── */
/* Load/Store helpers (called from translated RV32 code)               */
/* ──────────────────────────────────────────────────────────────────── */

typedef enum {
    REG_BIOS, REG_IWRAM, REG_EWRAM, REG_IO,
    REG_PALETTE, REG_VRAM, REG_OAM, REG_ROM
} region_t;

static inline region_t decode_region(uint32_t addr, uint32_t *offset) {
    if (addr < 0x00004000u)            { *offset = addr; return REG_BIOS; }
    if (addr >= 0x02000000u && addr < 0x02040000u) {
        *offset = addr - 0x02000000u; return REG_EWRAM;
    }
    if (addr >= 0x03000000u && addr < 0x03008000u) {
        *offset = addr - 0x03000000u; return REG_IWRAM;
    }
    if (addr >= 0x04000000u && addr < 0x04000400u) {
        *offset = addr - 0x04000000u; return REG_IO;
    }
    if (addr >= 0x05000000u && addr < 0x05000400u) {
        *offset = addr - 0x05000000u; return REG_PALETTE;
    }
    if (addr >= 0x06000000u && addr < 0x06018000u) {
        *offset = addr - 0x06000000u; return REG_VRAM;
    }
    if (addr >= 0x07000000u && addr < 0x07000400u) {
        *offset = addr - 0x07000000u; return REG_OAM;
    }
    if (addr >= 0x08000000u) {
        *offset = (addr - 0x08000000u) & 0x01FFFFFFu;
        if (*offset < gba_rom_size) return REG_ROM;
        *offset &= (gba_rom_size ? gba_rom_size - 1 : 0);  /* mirror */
        return REG_ROM;
    }
    *offset = 0;
    return REG_IO;
}

uint32_t hal_lw(gba_state_t *s, uint32_t addr) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:   return *(uint32_t *)(gba_iwram + off);
        case REG_EWRAM:   return *(uint32_t *)(gba_ewram + off);
        case REG_PALETTE: return *(uint32_t *)(gba_palette + off);
        case REG_VRAM:    return *(uint32_t *)(gba_vram + off);
        case REG_OAM:     return *(uint32_t *)(gba_oam + off);
        case REG_ROM:     return gba_rom_size ? *(const uint32_t *)(gba_rom + off) : 0;
        case REG_IO:      return io_read(off);
        case REG_BIOS:    return 0;
    }
    return 0;
}
void hal_sw(gba_state_t *s, uint32_t addr, uint32_t v) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:   *(uint32_t *)(gba_iwram + off) = v; break;
        case REG_EWRAM:   *(uint32_t *)(gba_ewram + off) = v; break;
        case REG_PALETTE: *(uint32_t *)(gba_palette + off) = v; break;
        case REG_VRAM:    *(uint32_t *)(gba_vram + off) = v; break;
        case REG_OAM:     *(uint32_t *)(gba_oam + off) = v; break;
        case REG_IO:      io_write(off, v); break;
        case REG_ROM: case REG_BIOS: break;
    }
}
uint32_t hal_lbu(gba_state_t *s, uint32_t addr) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:   return gba_iwram[off];
        case REG_EWRAM:   return gba_ewram[off];
        case REG_PALETTE: return gba_palette[off];
        case REG_VRAM:    return gba_vram[off];
        case REG_OAM:     return gba_oam[off];
        case REG_ROM:     return gba_rom_size ? gba_rom[off] : 0;
        case REG_IO:      return ((uint8_t *)s_io)[off];
        case REG_BIOS:    return 0;
    }
    return 0;
}
void hal_sb(gba_state_t *s, uint32_t addr, uint32_t v) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:   gba_iwram[off]   = v; break;
        case REG_EWRAM:   gba_ewram[off]   = v; break;
        case REG_PALETTE: gba_palette[off] = v; break;
        case REG_VRAM:    gba_vram[off]    = v; break;
        case REG_OAM:     gba_oam[off]     = v; break;
        case REG_IO:      ((uint8_t *)s_io)[off] = v; break;
        case REG_ROM: case REG_BIOS: break;
    }
}
uint32_t hal_lhu(gba_state_t *s, uint32_t addr) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:   return *(uint16_t *)(gba_iwram + off);
        case REG_EWRAM:   return *(uint16_t *)(gba_ewram + off);
        case REG_PALETTE: return *(uint16_t *)(gba_palette + off);
        case REG_VRAM:    return *(uint16_t *)(gba_vram + off);
        case REG_OAM:     return *(uint16_t *)(gba_oam + off);
        case REG_ROM:     return gba_rom_size ? *(const uint16_t *)(gba_rom + off) : 0;
        case REG_IO:      return ((uint16_t *)s_io)[off >> 1];
        case REG_BIOS:    return 0;
    }
    return 0;
}
void hal_sh(gba_state_t *s, uint32_t addr, uint32_t v) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:   *(uint16_t *)(gba_iwram + off) = v; break;
        case REG_EWRAM:   *(uint16_t *)(gba_ewram + off) = v; break;
        case REG_PALETTE: *(uint16_t *)(gba_palette + off) = v; break;
        case REG_VRAM:    *(uint16_t *)(gba_vram + off) = v; break;
        case REG_OAM:     *(uint16_t *)(gba_oam + off) = v; break;
        case REG_IO:      ((uint16_t *)s_io)[off >> 1] = v; break;
        case REG_ROM: case REG_BIOS: break;
    }
}
int32_t hal_lb(gba_state_t *s, uint32_t addr) { return (int32_t)(int8_t)hal_lbu(s, addr); }
int32_t hal_lh(gba_state_t *s, uint32_t addr) { return (int32_t)(int16_t)hal_lhu(s, addr); }

/* ──────────────────────────────────────────────────────────────────── */
/* Block dispatch                                                       */
/* ──────────────────────────────────────────────────────────────────── */

void hal_jump_to(gba_state_t *s, uint32_t addr) {
    s->next_pc = addr;
    for (uint32_t i = 0; i < block_table_size; i++) {
        if (block_table[i].pc == (addr & ~1u) && block_table[i].fn) {
            block_table[i].fn((uint32_t *)s);
            return;
        }
    }
    /* No matching block — halt the emulator so main.c can show a clean
     * exit instead of spinning. */
    ESP_LOGW(TAG, "hal_jump_to: no block for PC=0x%08x (table_size=%u)",
             addr, (unsigned)block_table_size);
    s->halt = 1;
}

/* ──────────────────────────────────────────────────────────────────── */
/* Frame tick                                                           */
/* ──────────────────────────────────────────────────────────────────── */

void hal_frame_tick(gba_state_t *s) {
    (void)s;
    hal_vblank_count++;
}

/* ──────────────────────────────────────────────────────────────────── */
/* Lifecycle                                                            */
/* ──────────────────────────────────────────────────────────────────── */

static bool s_inited = false;

esp_err_t aot_runtime_init(void)
{
    if (s_inited) return ESP_OK;

    const uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    gba_iwram   = heap_caps_calloc(1, GBA_IWRAM_SIZE,   caps);
    gba_ewram   = heap_caps_calloc(1, GBA_EWRAM_SIZE,   caps);
    gba_vram    = heap_caps_calloc(1, GBA_VRAM_SIZE,    caps);
    gba_oam     = heap_caps_calloc(1, GBA_OAM_SIZE,     caps);
    gba_palette = heap_caps_calloc(1, GBA_PALETTE_SIZE, caps);
    if (!gba_iwram || !gba_ewram || !gba_vram || !gba_oam || !gba_palette) {
        ESP_LOGE(TAG, "PSRAM alloc failed (IWRAM/EWRAM/VRAM/OAM/PAL)");
        return ESP_ERR_NO_MEM;
    }

    /* Clear CPU state. GBA boots in SVC mode with SP = IWRAM[0x7FF8]. */
    memset(&s_state, 0, sizeof(s_state));
    s_state.r[13] = 0x03007FF8;
    s_state.r[14] = 0;
    s_state.cpsr  = 0x00000013;   /* SVC, no flags */
    s_state.halt  = 0;
    s_state.next_pc = 0x08000000; /* default ROM entry; the blob overrides */
    hal_vblank_count = 0;
    s_keyinput = 0xFFFF;
    s_halted = false;

    ESP_LOGI(TAG, "Init OK — IWRAM=%u EWRAM=%u VRAM=%u OAM=%u PAL=%u "
                  "ROM=%u blocks=%u",
             (unsigned)GBA_IWRAM_SIZE, (unsigned)GBA_EWRAM_SIZE,
             (unsigned)GBA_VRAM_SIZE, (unsigned)GBA_OAM_SIZE,
             (unsigned)GBA_PALETTE_SIZE,
             (unsigned)gba_rom_size, (unsigned)block_table_size);

    s_inited = true;
    return ESP_OK;
}

void aot_runtime_shutdown(void)
{
    if (!s_inited) return;
    free(gba_iwram);   gba_iwram   = NULL;
    free(gba_ewram);   gba_ewram   = NULL;
    free(gba_vram);    gba_vram    = NULL;
    free(gba_oam);     gba_oam     = NULL;
    free(gba_palette); gba_palette = NULL;
    s_inited = false;
    ESP_LOGI(TAG, "Shutdown complete");
}

/* ──────────────────────────────────────────────────────────────────── */
/* Per-frame driver                                                     */
/* ──────────────────────────────────────────────────────────────────── */

void aot_runtime_run_one_frame(void)
{
    if (!s_inited) return;
    if (s_state.halt) { s_halted = true; return; }

    /* Tick the vblank counter and run the entry block once per frame. The
     * translated code updates s_state.next_pc; we then dispatch. */
    hal_frame_tick(&s_state);

    /* Only call block_entry when the AOT blob is actually linked in. */
    if (block_table_size > 0 && s_state.halt == 0) {
        block_entry((uint32_t *)&s_state);
        while (!s_state.halt) {
            hal_jump_to(&s_state, s_state.next_pc);
        }
    }

    if (s_state.halt) {
        s_halted = true;
        ESP_LOGW(TAG, "AOT halted at next_pc=0x%08x after %u frames",
                 s_state.next_pc, (unsigned)hal_vblank_count);
    }
}

/* ──────────────────────────────────────────────────────────────────── */
/* Output                                                               */
/* ──────────────────────────────────────────────────────────────────── */

const uint16_t *aot_runtime_get_vram(void)
{
    /* Mode 3/4/5 framebuffer is at VRAM[0]; the first 240x160x2 = 76800
     * bytes are RGB565 pixels. */
    if (!s_inited || !gba_vram) return NULL;
    return (const uint16_t *)gba_vram;
}

/* ──────────────────────────────────────────────────────────────────── */
/* Input                                                                */
/* ──────────────────────────────────────────────────────────────────── */

void aot_runtime_set_keys(uint16_t keys)
{
    /* GBA KEYINPUT is active-low: bit=0 means pressed. Caller passes
     * pressed=1, so we invert. */
    s_keyinput = (uint16_t)(~keys & 0x03FF);
}

/* ──────────────────────────────────────────────────────────────────── */
/* State queries                                                        */
/* ──────────────────────────────────────────────────────────────────── */

bool aot_runtime_is_ready(void)
{
    return gba_rom_size > 0 && block_table_size > 0;
}

bool aot_runtime_is_halted(void)
{
    return s_halted || s_state.halt;
}

uint32_t aot_runtime_get_frame_count(void)
{
    return hal_vblank_count;
}