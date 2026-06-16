/*
 * main.c — top-level entry point for the AOT-compiled GBA ELF.
 *
 * Boot sequence:
 *   1. Zero IWRAM/EWRAM/VRAM/OAM/Palette
 *   2. Initialize gba_state_t (r13/r14 = top of IWRAM, cpsr = SVC mode)
 *   3. Run the entry block; loop until halt
 *
 * In a real ESP32-P4 build this would be wrapped by the IDF startup
 * (call_start_cpu0) — but for testing on a host we provide our own
 * minimal _start that calls main().
 */
#include "hal.h"

#include <stdio.h>
#include <stdlib.h>

/* Forward decls produced by the ELF writer. */
extern void block_entry(gba_state_t *s);
extern const uint32_t block_table_size;
extern void hal_swi_hle(gba_state_t *s, uint32_t swi_no);

int main(int argc, char **argv) {
    (void)argc; (void)argv;

    /* Clear all RAM regions */
    for (uint32_t i = 0; i < GBA_IWRAM_SIZE;   i++) gba_iwram[i]   = 0;
    for (uint32_t i = 0; i < GBA_EWRAM_SIZE;   i++) gba_ewram[i]   = 0;
    for (uint32_t i = 0; i < GBA_VRAM_SIZE;    i++) gba_vram[i]    = 0;
    for (uint32_t i = 0; i < GBA_OAM_SIZE;     i++) gba_oam[i]     = 0;
    for (uint32_t i = 0; i < GBA_PALETTE_SIZE; i++) gba_palette[i] = 0;

    /* Initialize CPU state */
    static gba_state_t state = {0};
    /* GBA starts in supervisor mode; SP = top of IWRAM-4, LR = 0 */
    state.r[13] = 0x03007FF8;   /* IWRAM[0x7FF8] */
    state.r[14] = 0;
    state.cpsr  = 0x00000013;   /* SVC mode, no flags */
    state.halt  = 0;

    /* Run the entry block. The translator sets state.next_pc to the
       post-block PC; we then call hal_jump_to to dispatch. */
    block_entry(&state);
    while (!state.halt) {
        hal_frame_tick(&state);
        hal_jump_to(&state, state.next_pc);
    }

    fprintf(stderr, "GBA halted.\n");
    return 0;
}
