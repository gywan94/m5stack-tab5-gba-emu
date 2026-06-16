/*
 * gba_runtime — minimal HAL statically linked with the AOT-translated
 * game code. The translated RV32 binary references these symbols
 * (hal_lw, hal_sw, hal_lbu, ...). They implement the GBA memory map
 * using ordinary RAM (no need for fancy cycle-accurate DMA yet).
 *
 * SMC support: hal_sw/hal_sb/hal_sh check whether the destination is in
 * the IWRAM "code region" (where translated code lives). If so, the
 * runtime walks the block_table and invalidates any block whose guest
 * PC range overlaps the dirty region. After invalidation, dispatch
 * falls back to hal_interp_one_insn for the affected addresses.
 */
#include <stdint.h>
#include <string.h>

#include "hal.h"

/* mGBA software renderer — see ppu_lib_v2/PPU_NOTES.md for the
   integration design (mgba_shim.h force-included into the renderer
   .c files via Makefile MGBA_SHIM_FLAGS). The runtime calls into
   GBAVideoSoftwareRenderer via hal_ppu_render() below. */
#include "../ppu_lib_v2/mgba_shim.h"

/* ── GBA memory layout ─────────────────────────────────────────────── */

__attribute__((section(".gba_iwram")))
uint8_t gba_iwram[GBA_IWRAM_SIZE];

__attribute__((section(".gba_ewram")))
uint8_t gba_ewram[GBA_EWRAM_SIZE];

__attribute__((section(".gba_vram")))
uint8_t gba_vram[GBA_VRAM_SIZE];

__attribute__((section(".gba_oam")))
uint8_t gba_oam[GBA_OAM_SIZE];

__attribute__((section(".gba_palette")))
uint8_t gba_palette[GBA_PALETTE_SIZE];

/* PPU output framebuffer: 240 * 160 RGB565 LE pixels. */
__attribute__((section(".gba_framebuf")))
uint8_t gba_framebuf[GBA_FRAME_W * GBA_FRAME_H * 2];

extern const uint8_t gba_rom[];
extern const uint32_t gba_rom_size;

/* IO register file — only the few we actually need. */
static volatile uint32_t gba_io[0x400 / 4];

uint32_t hal_vblank_count = 0;

/* ── Address decode ────────────────────────────────────────────────── */

typedef enum {
    REG_BIOS,
    REG_IWRAM,
    REG_EWRAM,
    REG_IO,
    REG_PALETTE,
    REG_VRAM,
    REG_OAM,
    REG_ROM
} region_t;

static inline region_t decode_region(uint32_t addr, uint32_t *offset) {
    if (addr < 0x00004000u)             { *offset = addr; return REG_BIOS; }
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
        *offset = (*offset) & (gba_rom_size - 1);  /* mirror */
        return REG_ROM;
    }
    *offset = 0;
    return REG_IO;  /* unmapped: treat as IO */
}

/* ── SMC: block table ──────────────────────────────────────────────── */

/* Block table entry. The label is emitted by the ELF writer; the
   function pointer is the AOT-compiled block (or NULL when the block
   has been SMC-invalidated). */
extern void block_entry(uint32_t *state);
typedef void (*block_fn)(uint32_t *);
typedef struct { uint32_t pc; block_fn fn; uint32_t pc_end; } block_entry_t;
extern const block_entry_t block_table[];
extern const uint32_t block_table_size;

/* SMC hook: scan block_table for any entry whose [pc, pc_end) range
   overlaps [lo, hi) and mark the entry invalid by replacing the fn
   pointer with NULL. This is called by the load/store helpers when
   the destination is in IWRAM (a typical "self-modifying code" pattern
   is a game writing THUMB instructions into IWRAM and then jumping
   to them).
*/
static inline void smc_invalidate_range(uint32_t lo, uint32_t hi) {
    for (uint32_t i = 0; i < block_table_size; i++) {
        const block_entry_t *e = &block_table[i];
        if (e->fn == 0) continue;   /* already invalid */
        if (e->pc_end > lo && e->pc < hi) {
            /* Mark invalid. Note: block_table is `const` in the AOT
               output, but at runtime we treat it as writable; the
               linker places it in a writable section. */
            ((block_entry_t *)e)->fn = 0;
        }
    }
}

/* ── Load/Store helpers (called from translated RV32 code) ──────────── */

uint32_t hal_lw(gba_state_t *s, uint32_t addr) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:    return *(uint32_t *)(gba_iwram + off);
        case REG_EWRAM:    return *(uint32_t *)(gba_ewram + off);
        case REG_PALETTE:  return *(uint32_t *)(gba_palette + off);
        case REG_VRAM:     return *(uint32_t *)(gba_vram + off);
        case REG_OAM:      return *(uint32_t *)(gba_oam + off);
        case REG_ROM:      return *(const uint32_t *)(gba_rom + off);
        case REG_IO:       return gba_io[off >> 2];
        case REG_BIOS:     return 0;     /* BIOS HLE'd separately */
    }
    return 0;
}

void hal_sw(gba_state_t *s, uint32_t addr, uint32_t v) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    if (r == REG_IWRAM) {
        /* SMC hook: if the target IWRAM range contains translated
           code, invalidate those blocks. We use a 4-byte write window
           (the actual write size). */
        smc_invalidate_range(addr, addr + 4);
    }
    switch (r) {
        case REG_IWRAM:    *(uint32_t *)(gba_iwram + off) = v; break;
        case REG_EWRAM:    *(uint32_t *)(gba_ewram + off) = v; break;
        case REG_PALETTE:  *(uint32_t *)(gba_palette + off) = v; break;
        case REG_VRAM:     *(uint32_t *)(gba_vram + off) = v; break;
        case REG_OAM:      *(uint32_t *)(gba_oam + off) = v; break;
        case REG_IO:       gba_io[off >> 2] = v; break;
        case REG_ROM:      break;        /* ROM writes are no-ops */
        case REG_BIOS:     break;
    }
}

uint32_t hal_lbu(gba_state_t *s, uint32_t addr) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:    return gba_iwram[off];
        case REG_EWRAM:    return gba_ewram[off];
        case REG_PALETTE:  return gba_palette[off];
        case REG_VRAM:     return gba_vram[off];
        case REG_OAM:      return gba_oam[off];
        case REG_ROM:      return gba_rom[off];
        case REG_IO:       return ((uint8_t *)gba_io)[off];
        case REG_BIOS:     return 0;
    }
    return 0;
}

void hal_sb(gba_state_t *s, uint32_t addr, uint32_t v) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    if (r == REG_IWRAM) {
        smc_invalidate_range(addr, addr + 1);
    }
    switch (r) {
        case REG_IWRAM:    gba_iwram[off]   = v; break;
        case REG_EWRAM:    gba_ewram[off]   = v; break;
        case REG_PALETTE:  gba_palette[off] = v; break;
        case REG_VRAM:     gba_vram[off]    = v; break;
        case REG_OAM:      gba_oam[off]     = v; break;
        case REG_IO:       ((uint8_t *)gba_io)[off] = v; break;
        case REG_ROM: case REG_BIOS: break;
    }
}

uint32_t hal_lhu(gba_state_t *s, uint32_t addr) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    switch (r) {
        case REG_IWRAM:    return *(uint16_t *)(gba_iwram + off);
        case REG_EWRAM:    return *(uint16_t *)(gba_ewram + off);
        case REG_PALETTE:  return *(uint16_t *)(gba_palette + off);
        case REG_VRAM:     return *(uint16_t *)(gba_vram + off);
        case REG_OAM:      return *(uint16_t *)(gba_oam + off);
        case REG_ROM:      return *(const uint16_t *)(gba_rom + off);
        case REG_IO:       return ((uint16_t *)gba_io)[off >> 1];
        case REG_BIOS:     return 0;
    }
    return 0;
}

void hal_sh(gba_state_t *s, uint32_t addr, uint32_t v) {
    (void)s;
    uint32_t off; region_t r = decode_region(addr, &off);
    if (r == REG_IWRAM) {
        smc_invalidate_range(addr, addr + 2);
    }
    switch (r) {
        case REG_IWRAM:    *(uint16_t *)(gba_iwram + off) = v; break;
        case REG_EWRAM:    *(uint16_t *)(gba_ewram + off) = v; break;
        case REG_PALETTE:  *(uint16_t *)(gba_palette + off) = v; break;
        case REG_VRAM:     *(uint16_t *)(gba_vram + off) = v; break;
        case REG_OAM:      *(uint16_t *)(gba_oam + off) = v; break;
        case REG_IO:       ((uint16_t *)gba_io)[off >> 1] = v; break;
        case REG_ROM: case REG_BIOS: break;
    }
}

int32_t hal_lb(gba_state_t *s, uint32_t addr) {
    return (int32_t)(int8_t)hal_lbu(s, addr);
}

int32_t hal_lh(gba_state_t *s, uint32_t addr) {
    return (int32_t)(int16_t)hal_lhu(s, addr);
}

/* ── Register-form shift helper ────────────────────────────────────── */

static inline uint32_t get_reg(gba_state_t *s, uint32_t idx) {
    /* Plain r0..r15. For high registers (8..15) the high ones are not
       banked in USER/SYS mode, so we just return r[idx]. For FIQ,
       r8..r12 are banked — the AOT compiler avoids register-form
       shifts on those in FIQ contexts in practice (game code doesn't
       trigger this). We keep it simple here. */
    if (idx < 16) return s->r[idx];
    return 0;
}

static inline void set_cpsr_c(gba_state_t *s, uint32_t c) {
    s->cpsr = (s->cpsr & ~(1u << 29)) | ((c & 1) << 29);
}

uint32_t hal_apply_shift_rs(gba_state_t *s, uint32_t value,
                            uint32_t shift_kind, uint32_t shift_reg_idx) {
    uint32_t amount = get_reg(s, shift_reg_idx) & 0xFF;
    uint32_t result;
    if (amount == 0) return value;   /* unchanged */
    switch (shift_kind) {
        case 0: /* LSL */
            if (amount >= 32) { set_cpsr_c(s, amount == 32 ? (value >> 31) : 0); return 0; }
            result = value << amount;
            set_cpsr_c(s, (value >> (32 - amount)) & 1);
            return result;
        case 1: /* LSR */
            if (amount >= 32) { set_cpsr_c(s, amount == 32 ? (value & 1) : 0); return 0; }
            result = value >> amount;
            set_cpsr_c(s, (value >> (amount - 1)) & 1);
            return result;
        case 2: /* ASR */
            if (amount >= 32) {
                set_cpsr_c(s, (uint32_t)((int32_t)value >> 31) & 1);
                return (uint32_t)((int32_t)value >> 31) ? 0xFFFFFFFFu : 0;
            }
            result = (uint32_t)((int32_t)value >> amount);
            set_cpsr_c(s, ((uint32_t)((int32_t)value >> (amount - 1))) & 1);
            return result;
        case 3: /* ROR */
            amount &= 31;
            if (amount == 0) {
                /* ROR #0 with a register shift: same as ROR #1
                   (rotate right by 32 = identity, but ARM spec says
                   amount=0 with ROR register is 1) */
                amount = 1;
            }
            result = (value >> amount) | (value << (32 - amount));
            set_cpsr_c(s, (value >> (amount - 1)) & 1);
            return result;
        case 4: /* RRX (shift_imm=1 sentinel) */
            result = (value >> 1) | (((s->cpsr >> 29) & 1) << 31);
            set_cpsr_c(s, value & 1);
            return result;
        default:
            return value;
    }
}

/* ── C/V flag computation ─────────────────────────────────────────── */

/* Op values mirror arm_decode.py::Op (lower 4 bits of the encoding). */
enum {
    OP_AND = 0, OP_EOR, OP_SUB, OP_RSB, OP_ADD, OP_ADC, OP_SBC, OP_RSC,
    OP_TST, OP_TEQ, OP_CMP, OP_CMN, OP_ORR, OP_MOV, OP_BIC, OP_MVN
};

static inline void set_cpsr_v(gba_state_t *s, uint32_t v) {
    s->cpsr = (s->cpsr & ~(1u << 28)) | ((v & 1) << 28);
}

void hal_compute_flags(gba_state_t *s, uint32_t op,
                       uint32_t op1, uint32_t op2, uint32_t result) {
    (void)result;
    switch (op) {
        case OP_ADD: case OP_ADC: case OP_CMN: {
            uint64_t sum = (uint64_t)op1 + (uint64_t)op2;
            set_cpsr_c(s, sum >> 32);
            /* V: signed overflow if op1 and op2 have the same sign and
               the result has a different sign. */
            uint32_t s1 = op1 >> 31, s2 = op2 >> 31, sr = sum >> 31;
            set_cpsr_v(s, (s1 == s2 && sr != s1) ? 1 : 0);
            break;
        }
        case OP_SUB: case OP_SBC: case OP_RSB: case OP_RSC:
        case OP_CMP: {
            /* C for SUB is 1 iff op1 >= op2 (no borrow). */
            set_cpsr_c(s, op1 >= op2 ? 1 : 0);
            /* V: signed overflow if op1 and op2 have different signs
               and the result has op1's sign. */
            uint32_t s1 = op1 >> 31, s2 = op2 >> 31, sr;
            if (op == OP_RSB || op == OP_RSC) {
                /* rsb = op2 - op1 */
                sr = ((uint64_t)op2 - (uint64_t)op1) >> 32 ? 1 : 0;
                /* The actual result sign is (op2 - op1) bit 31. */
                uint32_t d = (uint32_t)(op2 - op1);
                sr = d >> 31;
                set_cpsr_v(s, (s1 != s2 && sr != s2) ? 1 : 0);
            } else {
                uint32_t d = (uint32_t)(op1 - op2);
                sr = d >> 31;
                set_cpsr_v(s, (s1 != s2 && sr != s1) ? 1 : 0);
            }
            break;
        }
        default:
            /* Logical ops don't change C/V. */
            break;
    }
}

/* ── SPSR mapping ──────────────────────────────────────────────────── */

/* Get the spsr slot for the mode encoded in cpsr bits 0..4. */
static inline volatile uint32_t *spsr_slot(gba_state_t *s) {
    uint32_t mode = s->cpsr & 0x1F;
    switch (mode) {
        case 0x11: return &s->banked[1 * 3 + 0];   /* FIQ */
        case 0x13: return &s->banked[3 * 3 + 0];   /* SVC */
        case 0x17: return &s->banked[4 * 3 + 0];   /* ABT */
        case 0x12: return &s->banked[2 * 3 + 0];   /* IRQ */
        case 0x1B: return &s->banked[5 * 3 + 0];   /* UND */
        default:   return NULL;                     /* USR/SYS — no SPSR */
    }
}

uint32_t hal_read_spsr(gba_state_t *s) {
    volatile uint32_t *p = spsr_slot(s);
    if (p == NULL) return s->cpsr;   /* USR/SYS: SPSR reads CPSR */
    return *p;
}

void hal_write_psr(gba_state_t *s, uint32_t value,
                   uint32_t field_mask, uint32_t to_spsr) {
    /* Field mask bits: 3=control, 2=extension, 1=status, 0=flags.
       For USR/SYS, writes to SPSR are UNPREDICTABLE (we ignore). */
    if (to_spsr) {
        volatile uint32_t *p = spsr_slot(s);
        if (p == NULL) return;
        /* Apply only the unmasked fields of `value`. */
        uint32_t cur = *p;
        /* Build a bitmask: 0xF = all fields, 0x8 = control only, etc. */
        uint32_t fmask_bits = 0;
        if (field_mask & 8) fmask_bits |= 0x000000FFu;       /* control */
        if (field_mask & 4) fmask_bits |= 0x0000FF00u;       /* ext     */
        if (field_mask & 2) fmask_bits |= 0x00FF0000u;       /* status  */
        if (field_mask & 1) fmask_bits |= 0xFF000000u;       /* flags   */
        *p = (cur & ~fmask_bits) | (value & fmask_bits);
    } else {
        uint32_t fmask_bits = 0;
        if (field_mask & 8) fmask_bits |= 0x000000FFu;
        if (field_mask & 4) fmask_bits |= 0x0000FF00u;
        if (field_mask & 2) fmask_bits |= 0x00FF0000u;
        if (field_mask & 1) fmask_bits |= 0xFF000000u;
        uint32_t cur = s->cpsr;
        s->cpsr = (cur & ~fmask_bits) | (value & fmask_bits);
    }
}

/* ── Block dispatch ────────────────────────────────────────────────── */

void hal_jump_to(gba_state_t *s, uint32_t addr) {
    s->next_pc = addr;
    for (uint32_t i = 0; i < block_table_size; i++) {
        if (block_table[i].pc == (addr & ~1u) && block_table[i].fn) {
            block_table[i].fn((uint32_t *)s);
            return;
        }
    }
    /* Unreachable or SMC-invalidated block: halt. */
    s->halt = 1;
}

/* Dispatch by PC. If a translated block exists, run it; otherwise fall
   back to the interpreter (SMC path). */
void hal_dispatch_block(gba_state_t *s, uint32_t pc) {
    s->next_pc = pc;
    for (uint32_t i = 0; i < block_table_size; i++) {
        if (block_table[i].pc == (pc & ~1u) && block_table[i].fn) {
            block_table[i].fn((uint32_t *)s);
            return;
        }
    }
    /* No AOT block — interpret until a known AOT block is reached. */
    for (;;) {
        hal_interp_one_insn(s);
        if (s->halt) return;
        /* If the interpreter set next_pc to a known AOT block, hand off. */
        uint32_t next = s->next_pc;
        for (uint32_t i = 0; i < block_table_size; i++) {
            if (block_table[i].pc == (next & ~1u) && block_table[i].fn) {
                /* Continue with the AOT path on the next dispatch. */
                return;
            }
        }
        /* If we landed somewhere that we don't know, just keep
           interpreting. The outer loop will call us again with the
           new next_pc. */
        if (next == pc) {
            /* No progress — bail to halt to avoid livelock. */
            s->halt = 1;
            return;
        }
        pc = next;
    }
}

/* ── Interpreter stub ──────────────────────────────────────────────── */

/* A real implementation would decode and execute one ARM/THUMB
   instruction per the current cpsr.T bit. For first-cut, this is a
   stub: we mark the block as "interp path" and the dispatch loop
   just halts on the next unknown block.

   The full interpreter is out of scope for this task; the AOT-compiled
   games we target never trigger SMC, so the interpreter path is
   reached only when:
     a) a test explicitly invalidates a block, or
     b) some pathological ROM rewrites its own code.
   In both cases halting is acceptable for a first cut.
*/
void hal_interp_one_insn(gba_state_t *s) {
    /* Halt. Real interpreter goes here. */
    s->halt = 1;
    s->next_pc += 4;     /* advance PC by 1 ARM insn to make progress */
}

/* ── SMC helpers (called by the AOT runtime) ───────────────────────── */

void hal_smc_register_block(uint32_t guest_pc_lo, uint32_t guest_pc_hi) {
    /* Walk the block_table and add [lo, hi) to each entry's pc_end.
       The AOT compiler already populates pc_end at static-link time,
       so this is a no-op for the AOT path. We keep the API for
       future use (e.g. dynamic block discovery). */
    (void)guest_pc_lo; (void)guest_pc_hi;
}

void hal_smc_invalidate_block(uint32_t guest_pc) {
    smc_invalidate_range(guest_pc, guest_pc + 4);
}

/* ── Frame tick (called from main loop) ─────────────────────────────── */

/* Scratch mColor buffer for the mGBA renderer. mColor is uint32_t
   (8R/8G/8B with composition flags in the high byte). 75 KB —
   we place it in IWRAM since the PPU runs once per frame and the
   host sim / ESP32 can spare 75 KB of SRAM for the mColor buffer
   (or we can route it to PSRAM via the linker section in Phase 2). */
static mColor gba_mcolor_buf[GBA_FRAME_W * GBA_FRAME_H];

/* One-time renderer setup. The mGBA renderer state is large
   (~30 KB for the scanline cache); we keep it as a static so it's
   zero-initialized once. */
static struct GBAVideoSoftwareRenderer gba_renderer;
static int gba_renderer_inited = 0;

/* Convert an mGBA mColor (8R/8G/8B + composition flags in the high
   byte) to RGB565 LE for gba_framebuf[]. */
static inline uint16_t mcolor_to_rgb565(mColor c) {
    /* mGBA packs 5 bits per channel in the lower 15 bits of mColor
       when the palette is 15bpp. The high byte is composition flags.
       The actual 5bpp RGB is at bits 0..14. */
    uint32_t rgb = c & 0x7FFF;  /* 15-bit GBA color */
    uint16_t r5 = (rgb >> 0) & 0x1F;
    uint16_t g5 = (rgb >> 5) & 0x1F;
    uint16_t b5 = (rgb >> 10) & 0x1F;
    /* Replicate top bit of G to make 6-bit G. R and B stay 5 bits. */
    uint16_t g6 = (g5 << 1) | (g5 >> 4);
    return (uint16_t)((r5 << 11) | (g6 << 5) | b5);
}

/* Render one frame to gba_framebuf (RGB565 LE) by driving the mGBA
   software renderer over the current gba_vram / gba_palette /
   gba_oam / gba_io[] state.

   gba_io[] is a uint32_t array laid out as little-endian uint16_t at
   the GBA's 0x04000000..0x04000400 range, so io[0] = DISPCNT, io[1] =
   GREENSWAP, io[2] = DISPSTAT, io[3] = VCOUNT, io[4..7] = BG0CNT..3,
   etc. The mGBA renderer reads DISPCNT and BGxCNT from its own
   dispcnt field, which we set from gba_io[0]. For higher
   integration we'd call writeVideoRegister() for every IO write
   and the renderer would track everything. For this first cut
   we only set DISPCNT and trust the rest of the renderer's state
   is at its defaults. */
void hal_ppu_render(gba_state_t *s) {
    (void)s;
    if (!gba_renderer_inited) {
        GBAVideoSoftwareRendererCreate(&gba_renderer);
        gba_renderer.d.vram = (uint16_t *)gba_vram;
        gba_renderer.d.palette = (uint16_t *)gba_palette;
        gba_renderer.d.oam = (union GBAOAM *)gba_oam;
        gba_renderer.outputBuffer = gba_mcolor_buf;
        gba_renderer.outputBufferStride = GBA_FRAME_W;
        gba_renderer.d.init((struct GBAVideoRenderer *)&gba_renderer);
        gba_renderer_inited = 1;
    }
    /* Set DISPCNT from the current gba_io[0]. */
    gba_renderer.dispcnt = (uint16_t)gba_io[0];
    /* Mark all scanlines dirty so the renderer doesn't early-return. */
    for (int i = 0; i < 5; i++) gba_renderer.scanlineDirty[i] = 0xFFFFFFFFu;

    /* Drive every scanline. */
    for (int y = 0; y < GBA_FRAME_H; y++) {
        /* See ppu_lib_v2/test_ppu_standalone.c for the BG enable state
           machine explanation. */
        gba_renderer.bg[2].enabled = -2;
        gba_renderer.bg[2].priority = 0;
        gba_renderer.d.drawScanline((struct GBAVideoRenderer *)&gba_renderer, y);
    }
    gba_renderer.d.finishFrame((struct GBAVideoRenderer *)&gba_renderer);

    /* Convert mColor buffer to RGB565 LE for gba_framebuf[]. */
    for (int i = 0; i < GBA_FRAME_W * GBA_FRAME_H; i++) {
        uint16_t rgb = mcolor_to_rgb565(gba_mcolor_buf[i]);
        gba_framebuf[i * 2 + 0] = (uint8_t)(rgb & 0xFF);
        gba_framebuf[i * 2 + 1] = (uint8_t)(rgb >> 8);
    }
}

void hal_frame_tick(gba_state_t *s) {
    (void)s;
    hal_ppu_render(s);
    hal_vblank_count++;
}
