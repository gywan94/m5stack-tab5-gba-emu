/*
 * hal.h — public surface of the GBA runtime HAL.
 */
#pragma once
#include <stdint.h>

#define GBA_IWRAM_SIZE   (32 * 1024)
#define GBA_EWRAM_SIZE   (256 * 1024)
#define GBA_VRAM_SIZE    (96 * 1024)
#define GBA_OAM_SIZE     (1 * 1024)
#define GBA_PALETTE_SIZE (1 * 1024)

/* Layout MUST match translate.py offsets. */
typedef struct {
    uint32_t r[16];     /* offset 0..63 */
    uint32_t cpsr;      /* offset 64 */
    uint32_t halt;      /* offset 68 */
    uint32_t next_pc;   /* offset 72 — used for dispatch */
    /* Banked registers (5 modes × 12 bytes = 60). FIQ also has r8..r12
       banked (20 bytes). Total = 80. We round up to a comfortable size. */
    uint32_t banked[20]; /* offsets 76..155 */
} gba_state_t;

/* Memory regions (extern so the linker can place them). */
extern uint8_t gba_iwram[GBA_IWRAM_SIZE];
extern uint8_t gba_ewram[GBA_EWRAM_SIZE];
extern uint8_t gba_vram[GBA_VRAM_SIZE];
extern uint8_t gba_oam[GBA_OAM_SIZE];
extern uint8_t gba_palette[GBA_PALETTE_SIZE];
extern const uint8_t gba_rom[];
extern const uint32_t gba_rom_size;

/* PPU output framebuffer: 240 * 160 RGB565 pixels (LE), updated by
   hal_ppu_render(). The PPU is driven from the current gba_vram /
   gba_palette / gba_oam / gba_io[] state. The main loop should
   hand the contents of gba_framebuf to the display driver (LCD, SDL
   surface, etc.) once per frame. */
#define GBA_FRAME_W 240
#define GBA_FRAME_H 160
extern uint8_t gba_framebuf[GBA_FRAME_W * GBA_FRAME_H * 2];

/* Load/store helpers. Always called with state first, addr second. */
uint32_t hal_lw (gba_state_t *s, uint32_t addr);
void      hal_sw (gba_state_t *s, uint32_t addr, uint32_t v);
uint32_t hal_lbu(gba_state_t *s, uint32_t addr);
void      hal_sb (gba_state_t *s, uint32_t addr, uint32_t v);
uint32_t hal_lhu(gba_state_t *s, uint32_t addr);
void      hal_sh (gba_state_t *s, uint32_t addr, uint32_t v);
int32_t   hal_lb (gba_state_t *s, uint32_t addr);
int32_t   hal_lh (gba_state_t *s, uint32_t addr);

/* Register-form shift helper.
   shift_kind: 0=LSL, 1=LSR, 2=ASR, 3=ROR (4=RRX, treated as ROR with C in).
   shift_reg:  index into state->r[0..15] (or banked index for high regs).
   Returns the shifted value (and on ROR/RRX, also updates C in state->cpsr).
*/
uint32_t hal_apply_shift_rs(gba_state_t *s, uint32_t value,
                            uint32_t shift_kind, uint32_t shift_reg_idx);

/* C/V flag computation helper. Called after ADD/SUB/RSB/ADC/SBC/RSC/CMP/CMN
   to write the C and V bits of state->cpsr. Other flags (N, Z) are managed
   by the translator. The op is the Op enum value (matches arm_decode.py).
*/
void hal_compute_flags(gba_state_t *s, uint32_t op,
                       uint32_t op1, uint32_t op2, uint32_t result);

/* SPSR read/write. The current mode is encoded in cpsr bits 0..4; we look
   up the right banked slot and return/update it.
*/
uint32_t hal_read_spsr(gba_state_t *s);
void      hal_write_psr(gba_state_t *s, uint32_t value,
                        uint32_t field_mask, uint32_t to_spsr);

/* BIOS HLE dispatcher (called from translated SWI instructions). */
void      hal_swi_hle(gba_state_t *s, uint32_t swi_no);

/* Block dispatch (PC = target → call translated block). */
void      hal_jump_to(gba_state_t *s, uint32_t addr);

/* Block dispatch: looks up a translated block by PC and either calls it
   (AOT path) or calls the interpreter (hal_interp_one_insn) for the
   SMC-fallback path. Updates state->next_pc.
*/
void      hal_dispatch_block(gba_state_t *s, uint32_t pc);

/* Interpreter entry point — used for SMC-fallback path when a block
   has been invalidated. Executes one ARM/THUMB instruction based on
   state.cpsr.T.
*/
void      hal_interp_one_insn(gba_state_t *s);

/* SMC API: called by the AOT compiler to record which guest PCs are
   covered by translated blocks. The runtime uses this on every IWRAM
   write to decide which blocks to invalidate.
*/
void      hal_smc_register_block(uint32_t guest_pc_lo,
                                 uint32_t guest_pc_hi);

/* Mark a block as invalid (called by the runtime when SMC is detected
   for that PC range). The block entry in the table is replaced by a
   "use interpreter" sentinel.
*/
void      hal_smc_invalidate_block(uint32_t guest_pc);

/* Frame tick (increments vblank counter, etc.). */
void      hal_frame_tick(gba_state_t *s);

/* Render one frame into gba_framebuf[]. Called from hal_frame_tick().
   The simplified PPU reads gba_vram / gba_palette / gba_oam / the IO
   regs and writes RGB565 LE pixels. Returns 0 on success. */
void      hal_ppu_render(gba_state_t *s);
