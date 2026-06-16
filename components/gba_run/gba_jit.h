/*
 * gba_jit — ARM7TDMI → RISC-V dynamic recompiler for tab5-gba (LONG-TERM R&D).
 *
 * Built incrementally as a SEPARATE execution path that falls back to mGBA's
 * interpreter for anything not yet translated, so the emulator never breaks.
 *
 * Milestone 0 (current): prove the chip can generate + execute code at runtime
 * (executable memory + instruction-cache coherency + calling convention).
 * Everything else (ARM/THUMB decode, translation cache, block dispatch, flags,
 * self-modifying-code detection, mGBA timing integration) builds on this.
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct ARMCore;

/* Milestone 0: allocate executable memory, emit a tiny RISC-V function, sync
 * caches, call it, verify the result. Returns true if runtime codegen works on
 * this board — the precondition for any dynarec. Logs PASS/FAIL over serial. */
bool gba_jit_selftest(void);

/* Make freshly-written code at [buf,buf+len) visible to the instruction fetch.
 * Call after emitting any translated block, before jumping into it. */
void gba_jit_sync_icache(void *buf, size_t len);

/* ── M1: translation cache infrastructure (not yet wired into execution) ── */
bool  gba_jit_init(void);                       /* alloc exec arena + block cache */
void  gba_jit_release(void);                     /* free exec arena + block cache  */
void  gba_jit_reset(void);                      /* flush all translated code      */
void *gba_jit_alloc(size_t bytes);              /* bump-alloc in the exec arena   */
void  gba_jit_register(uint32_t pc, void *code);/* map guest PC → native block    */
void *gba_jit_lookup(uint32_t pc);              /* → native block, or NULL        */

/* ── M2: translated THUMB opcodes. Each emits a self-contained native block
 * taking (struct ARMCore*) that mutates gprs/cpsr exactly as the interpreter
 * would, then returns. Logical ops set N,Z only (C,V preserved); arithmetic
 * ops recompute N,Z,C,V. Return the block, or NULL if the arena is full. ── */
void *gba_jit_emit_mov_imm(int rd, int imm8, int gprs_off, int cpsr_off); /* MOV Rd,#imm8 */
void *gba_jit_emit_and(int rd, int rn);              /* AND Rd,Rn */
void *gba_jit_emit_eor(int rd, int rn);              /* EOR Rd,Rn */
void *gba_jit_emit_orr(int rd, int rn);              /* ORR Rd,Rn */
void *gba_jit_emit_bic(int rd, int rn);              /* BIC Rd,Rn */
void *gba_jit_emit_mvn(int rd, int rn);              /* MVN Rd,Rn */
void *gba_jit_emit_tst(int rd, int rn);              /* TST Rd,Rn (flags only) */
void *gba_jit_emit_add_reg(int rd, int rn, int rm);  /* ADD Rd,Rn,Rm */
void *gba_jit_emit_sub_reg(int rd, int rn, int rm);  /* SUB Rd,Rn,Rm */
void *gba_jit_emit_add_imm(int rd, int imm8);        /* ADD Rd,#imm8 */
void *gba_jit_emit_sub_imm(int rd, int imm8);        /* SUB Rd,#imm8 */
void *gba_jit_emit_cmp_imm(int rd, int imm8);        /* CMP Rd,#imm8 (flags only) */
void *gba_jit_emit_mul(int rd, int rn);              /* MUL Rd,Rn */
void *gba_jit_emit_neg(int rd, int rn);              /* NEG Rd,Rn (= RSB Rd,Rn,#0) */
void *gba_jit_emit_cmn(int rd, int rn);              /* CMN Rd,Rn (flags only) */
/* Immediate shifts: N,Z from result, C from shifted-out bit, V preserved. */
void *gba_jit_emit_lsl_imm(int rd, int rm, int imm5); /* LSL Rd,Rm,#imm5 */
void *gba_jit_emit_lsr_imm(int rd, int rm, int imm5); /* LSR Rd,Rm,#imm5 */
void *gba_jit_emit_asr_imm(int rd, int rm, int imm5); /* ASR Rd,Rm,#imm5 */
void *gba_jit_emit_adc(int rd, int rn);              /* ADC Rd,Rn (carry-in) */
void *gba_jit_emit_sbc(int rd, int rn);              /* SBC Rd,Rn (carry-in) */
/* Register-form shifts (runtime amount = gprs[rn]&0xFF): emit a call to a C helper. */
void *gba_jit_emit_lsl_reg(int rd, int rn);          /* LSL Rd,Rs */
void *gba_jit_emit_lsr_reg(int rd, int rn);          /* LSR Rd,Rs */
void *gba_jit_emit_asr_reg(int rd, int rn);          /* ASR Rd,Rs */
void *gba_jit_emit_ror_reg(int rd, int rn);          /* ROR Rd,Rs */

/* M4: translate up to `max` straight-line register-only THUMB opcodes from
 * `ops` into ONE native block. *out_count = how many were translated before a
 * non-translatable op (branch/memory/hi-reg) stopped it. NULL if none. */
void *gba_jit_translate_block(const uint16_t *ops, int max, int *out_count);

/* M6: real block dispatch. ARMRunLoop calls gba_jit_thumb_dispatch() when
 * g_gba_jit_dispatch is set; it runs a cached/translated block for the current
 * THUMB PC and returns 1 (CPU advanced) or 0 (caller should ThumbStep). When
 * g_gba_jit_validate is set, each block is cross-checked against the same number
 * of interpreter steps and the interpreter result is used. */
extern int g_gba_jit_dispatch;
extern int g_gba_jit_validate;
int gba_jit_thumb_dispatch(struct ARMCore *cpu);
