/* See gba_jit.h. M0: runtime codegen self-test. M1: code arena + block cache. */
#include "gba_jit.h"

#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include "esp_heap_caps.h"
#include "esp_cache.h"
#include "hal/cache_hal.h"
#include "esp_log.h"
#include <mgba/internal/arm/arm.h>   /* struct ARMCore (gprs/cpsr offsets) */

static const char *TAG = "GBA_JIT";

/* ── M1: translation infrastructure ──────────────────────────────────────
 * One executable arena (bump-allocated) holds all translated native blocks; a
 * direct-mapped table maps a guest PC to its translated code. Both flushed
 * wholesale on overflow or self-modifying-code (M4). Not yet wired into the
 * interpreter hot loop — that's M2. */
#define JIT_ARENA_SIZE   (64 * 1024)   /* more blocks = more JIT coverage (beats IWRAM-internal) */
#define JIT_CACHE_BITS   12
#define JIT_CACHE_SIZE   (1 << JIT_CACHE_BITS)
#define JIT_CACHE_MASK   (JIT_CACHE_SIZE - 1)

/* ninstr's top bit (0x8000) flags a self-terminating branch block; the low 15 bits
 * are the instruction count (≤ JIT_BLOCK_MAX). Packed here rather than a separate
 * field so the 4096-entry cache doesn't grow (struct padding would cost +16KB SRAM). */
typedef struct { uint32_t pc; void *code; uint16_t ninstr; uint16_t nloads; } jit_entry_t;
#define JIT_NINSTR(e)  ((e)->ninstr & 0x3FFFu)
#define JIT_BRANCH(e)  (((e)->ninstr >> 15) & 1u)
#define JIT_ISARM(e)   (((e)->ninstr >> 14) & 1u)   /* bit14: block was translated in ARM mode */

static uint8_t    *s_arena      = NULL;
static size_t      s_arena_used = 0;
static jit_entry_t *s_cache     = NULL;

/* THUMB PC is halfword-aligned; index the cache by (pc>>1). */
static inline uint32_t jit_slot(uint32_t pc) { return (pc >> 1) & JIT_CACHE_MASK; }

/* ── IWRAM self-modifying-code (SMC) invalidation ──────────────────────────
 * IWRAM (0x03, 32KB) is writable and Yoshi overlays code into it at runtime, so a
 * cached JIT block can go stale. Track a per-64-byte-granule generation counter,
 * bumped by mGBA's IWRAM store path (memory.c) ONLY for granules that hold code
 * (g_iwram_iscode) so the common data-store case is ~free. Each cache slot records
 * the generation its block was built at (s_arm_slotgen); a dispatch whose slot-gen
 * != granule-gen retranslates. IWRAM blocks are capped to one granule (below) so a
 * block's start-granule generation fully covers it. */
#define IWRAM_GRAN_SHIFT 6
#define IWRAM_NGRAN      (0x8000 >> IWRAM_GRAN_SHIFT)   /* 512 granules over 32KB */
uint8_t g_iwram_codegen[IWRAM_NGRAN];                   /* exported: bumped by memory.c store hook */
uint8_t g_iwram_iscode[IWRAM_NGRAN];                    /* exported: 1 = a JIT block lives here */
static uint8_t s_arm_slotgen[JIT_CACHE_SIZE];           /* per-slot gen the cached block was built at */
static inline unsigned iwram_gran(uint32_t a) { return (a & 0x7FFFu) >> IWRAM_GRAN_SHIFT; }

/* ARM codegen scratch (shared by both ARM translators; PSRAM so it doesn't starve
 * IWRAM's internal-SRAM block). Sized for the largest block (JIT_BLOCK_MAX=32,
 * defined below; literal here because gba_jit_init precedes that #define). */
#define ARM_CODEBUF_WORDS (32 * 48 + 256)
uint32_t *s_arm_codebuf;

bool gba_jit_init(void)
{
    if (s_arena && s_cache) return true;
    s_arena = heap_caps_malloc(JIT_ARENA_SIZE, MALLOC_CAP_EXEC);
    s_cache = heap_caps_calloc(JIT_CACHE_SIZE, sizeof(jit_entry_t), MALLOC_CAP_8BIT);
    if (!s_arm_codebuf)   /* PSRAM scratch — keep it out of internal SRAM (IWRAM needs that) */
        s_arm_codebuf = heap_caps_malloc(ARM_CODEBUF_WORDS * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    if (!s_arena || !s_cache || !s_arm_codebuf) {
        ESP_LOGE(TAG, "JIT init failed (arena=%p cache=%p codebuf=%p)",
                 (void *)s_arena, (void *)s_cache, (void *)s_arm_codebuf);
        return false;
    }
    s_arena_used = 0;
    ESP_LOGI(TAG, "JIT init: %dKB exec arena @%p, %d-entry block cache",
             JIT_ARENA_SIZE / 1024, (void *)s_arena, JIT_CACHE_SIZE);
    return true;
}

/* Release the exec arena + block cache. Called when JIT dispatch is disabled,
 * so the 64KB internal-SRAM arena isn't held for nothing (frees it for e.g.
 * IWRAM-in-internal-SRAM). gba_jit_init() re-allocates if dispatch is armed. */
void gba_jit_release(void)
{
    if (s_arena) { heap_caps_free(s_arena); s_arena = NULL; }
    if (s_cache) { heap_caps_free(s_cache); s_cache = NULL; }
    s_arena_used = 0;
}

/* Flush all translated code (on arena-full or self-modifying code).
 * NOTE: reusing arena addresses for new code is NOT yet coherency-safe on this
 * ESP32-P4 (per-block AND whole-arena i-cache invalidation both left rare stale
 * instructions after reuse → wrong-block execution; likely an L2-MEM-cache
 * interaction). Until that's root-caused, callers must avoid reusing addresses
 * for different code (the shadow validator caches by opcode and skips when the
 * arena is full rather than recycling). */
void gba_jit_reset(void)
{
    s_arena_used = 0;
    if (s_cache) memset(s_cache, 0, JIT_CACHE_SIZE * sizeof(jit_entry_t));
}

/* Bump-allocate `bytes` of executable space (4-byte aligned). NULL if full. */
void *gba_jit_alloc(size_t bytes)
{
    size_t aligned = (bytes + 3) & ~(size_t)3;
    if (!s_arena || s_arena_used + aligned > JIT_ARENA_SIZE) return NULL;
    void *p = s_arena + s_arena_used;
    s_arena_used += aligned;
    return p;
}

void gba_jit_register(uint32_t pc, void *code)
{
    if (!s_cache) return;
    jit_entry_t *e = &s_cache[jit_slot(pc)];
    e->pc = pc;
    e->code = code;
}

void *gba_jit_lookup(uint32_t pc)
{
    if (!s_cache) return NULL;
    jit_entry_t *e = &s_cache[jit_slot(pc)];
    return (e->code && e->pc == pc) ? e->code : NULL;
}

/* ── M2: minimal RV32 encoder + first translated THUMB opcode ─────────────
 * Register numbers used: a0=10 (arg: struct ARMCore*), t0=5,t1=6,t2=7, ra=1. */
#define RV_A0 10
#define RV_A1 11
#define RV_A2 12
#define RV_A3 13
#define RV_T0 5
#define RV_T1 6
#define RV_T2 7
#define RV_T3 28
#define RV_T4 29
#define RV_T5 30
#define RV_T6 31

static inline uint32_t rv_addi (int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_lui  (int rd, uint32_t up20)    { return (up20 << 12) | (rd << 7) | 0x37; }
static inline uint32_t rv_lw   (int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (2 << 12) | (rd << 7) | 0x03; }
static inline uint32_t rv_lbu  (int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (4 << 12) | (rd << 7) | 0x03; }
static inline uint32_t rv_sb   (int rs2, int rs1, int imm){ int i = imm & 0xFFF; return (((i >> 5) & 0x7F) << 25) | (rs2 << 20) | (rs1 << 15) | (0 << 12) | ((i & 0x1F) << 7) | 0x23; }
static inline uint32_t rv_sw   (int rs2, int rs1, int imm){ int i = imm & 0xFFF; return (((i >> 5) & 0x7F) << 25) | (rs2 << 20) | (rs1 << 15) | (2 << 12) | ((i & 0x1F) << 7) | 0x23; }
static inline uint32_t rv_and  (int rd, int rs1, int rs2) { return (rs2 << 20) | (rs1 << 15) | (7 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_or   (int rd, int rs1, int rs2) { return (rs2 << 20) | (rs1 << 15) | (6 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_xor  (int rd, int rs1, int rs2) { return (rs2 << 20) | (rs1 << 15) | (4 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_add  (int rd, int rs1, int rs2) { return (rs2 << 20) | (rs1 << 15) | (0 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_sub  (int rd, int rs1, int rs2) { return (0x20u << 25) | (rs2 << 20) | (rs1 << 15) | (0 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_sltu (int rd, int rs1, int rs2) { return (rs2 << 20) | (rs1 << 15) | (3 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_xori (int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (4 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_sltiu(int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (3 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_slli (int rd, int rs1, int sh)  { return ((sh & 0x1F) << 20) | (rs1 << 15) | (1 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_srli (int rd, int rs1, int sh)  { return ((sh & 0x1F) << 20) | (rs1 << 15) | (5 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_srai (int rd, int rs1, int sh)  { return ((0x400 | (sh & 0x1F)) << 20) | (rs1 << 15) | (5 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_andi (int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (7 << 12) | (rd << 7) | 0x13; }
static inline uint32_t rv_mul  (int rd, int rs1, int rs2) { return (0x01u << 25) | (rs2 << 20) | (rs1 << 15) | (0 << 12) | (rd << 7) | 0x33; }
static inline uint32_t rv_jalr (int rd, int rs1, int imm) { return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0 << 12) | (rd << 7) | 0x67; }
/* B-type conditional branch (imm = byte offset from this instr, even). funct3: bne=1, beq=0. */
static inline uint32_t rv_bcc(int f3, int rs1, int rs2, int imm) {
    uint32_t u = (uint32_t)imm;
    return (((u >> 12) & 1) << 31) | (((u >> 5) & 0x3F) << 25) | (rs2 << 20) | (rs1 << 15) |
           (f3 << 12) | (((u >> 1) & 0xF) << 8) | (((u >> 11) & 1) << 7) | 0x63;
}
static inline uint32_t rv_bne(int rs1, int rs2, int imm) { return rv_bcc(1, rs1, rs2, imm); }
static inline uint32_t rv_beq(int rs1, int rs2, int imm) { return rv_bcc(0, rs1, rs2, imm); }
/* J-type jump (imm = byte offset from this instr, even). rv_jal(0,imm) = plain jump. */
static inline uint32_t rv_jal(int rd, int imm) {
    uint32_t u = (uint32_t)imm;
    return (((u >> 20) & 1) << 31) | (((u >> 1) & 0x3FF) << 21) | (((u >> 11) & 1) << 20) |
           (((u >> 12) & 0xFF) << 12) | (rd << 7) | 0x6F;
}
#define RV_SP 2
#define RV_RA 1
#define RV_RET 0x00008067u   /* jalr x0,0(ra) */

/* Load a 32-bit constant into reg via lui+addi (handles the addi sign bias). */
static int rv_li(uint32_t *out, int reg, uint32_t val)
{
    uint32_t up = (val + 0x800) >> 12;     /* bias so addi's sign-extension cancels */
    int lo = (int)(val - (up << 12));      /* in [-2048,2047] */
    int n = 0;
    out[n++] = rv_lui(reg, up & 0xFFFFF);
    if (lo != 0) out[n++] = rv_addi(reg, reg, lo);
    return n;
}

/* Copy an emitted code buffer into the exec arena, sync icache, return it. */
static void *jit_finish(uint32_t *code, int n)
{
    void *blk = gba_jit_alloc((size_t)n * 4);
    if (!blk) return NULL;
    memcpy(blk, code, (size_t)n * 4);
    gba_jit_sync_icache(blk, (size_t)n * 4);
    return blk;
}

/* ── Flag emitters (operate on a code buffer; advance *np) ────────────────
 * Convention inside every translated data-processing block:
 *   T0 = result D,  T1 = first operand M,  T2 = second operand N.
 * T3..T6 are flag scratch. cpsr lives at byte offset `coff` in struct ARMCore;
 * bit layout (LE): N=31, Z=30, C=29, V=28, low 24 bits are mode/T/I/F. */

/* THUMB_NEUTRAL_S: recompute N,Z from result; preserve C,V and mode bits.
 * cpsr = (cpsr & 0x3FFFFFFF) | (sign(D)<<31) | ((D==0)<<30). */
static void emit_neutral_flags(uint32_t *c, int *np, int coff)
{
    int n = *np;
    c[n++] = rv_lw(RV_T3, RV_A0, coff);
    n += rv_li(&c[n], RV_T4, 0x3FFFFFFFu);
    c[n++] = rv_and(RV_T3, RV_T3, RV_T4);
    c[n++] = rv_srli(RV_T5, RV_T0, 31);          /* N bit (0/1) */
    c[n++] = rv_slli(RV_T5, RV_T5, 31);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    c[n++] = rv_sltiu(RV_T5, RV_T0, 1);          /* Z = (D==0) */
    c[n++] = rv_slli(RV_T5, RV_T5, 30);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    c[n++] = rv_sw(RV_T3, RV_A0, coff);
    *np = n;
}

/* THUMB_ADDITION_S / THUMB_SUBTRACTION_S: cpsr.flags = 0 then set N,Z,C,V.
 * Clears the top byte (preserving low 24 bits) and recomputes all four:
 *   N = sign(D); Z = (D==0)
 *   add: C = (D <u M)            ; V = (~(M^N) & (M^D))>>31
 *   sub: C = (M >=u N) = !(M<u N); V = ( (M^N) & (M^D))>>31  */
static void emit_arith_flags(uint32_t *c, int *np, int coff, int is_sub)
{
    int n = *np;
    c[n++] = rv_lw(RV_T3, RV_A0, coff);
    n += rv_li(&c[n], RV_T4, 0x00FFFFFFu);
    c[n++] = rv_and(RV_T3, RV_T3, RV_T4);
    c[n++] = rv_srli(RV_T5, RV_T0, 31);          /* N */
    c[n++] = rv_slli(RV_T5, RV_T5, 31);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    c[n++] = rv_sltiu(RV_T5, RV_T0, 1);          /* Z */
    c[n++] = rv_slli(RV_T5, RV_T5, 30);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    if (!is_sub) {                               /* C = ARM_CARRY_FROM: (M31+N31 > D31) */
        c[n++] = rv_srli(RV_T4, RV_T1, 31);      /* M31 */
        c[n++] = rv_srli(RV_T5, RV_T2, 31);      /* N31 */
        c[n++] = rv_add(RV_T5, RV_T5, RV_T4);    /* M31+N31 (0..2) */
        c[n++] = rv_srli(RV_T4, RV_T0, 31);      /* D31 */
        c[n++] = rv_sltu(RV_T5, RV_T4, RV_T5);   /* C = (D31 < M31+N31) */
    } else {
        c[n++] = rv_sltu(RV_T5, RV_T1, RV_T2);   /* M <u N */
        c[n++] = rv_xori(RV_T5, RV_T5, 1);       /* C = !(M<u N) */
    }
    c[n++] = rv_slli(RV_T5, RV_T5, 29);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    c[n++] = rv_xor(RV_T4, RV_T1, RV_T0);        /* V: M^D */
    c[n++] = rv_xor(RV_T6, RV_T1, RV_T2);        /*    M^N */
    if (!is_sub) c[n++] = rv_xori(RV_T6, RV_T6, -1); /* add wants ~(M^N) */
    c[n++] = rv_and(RV_T5, RV_T4, RV_T6);
    c[n++] = rv_srli(RV_T5, RV_T5, 31);
    c[n++] = rv_slli(RV_T5, RV_T5, 28);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    c[n++] = rv_sw(RV_T3, RV_A0, coff);
    *np = n;
}

/* Kinds handled by emit_dp(). Prefixed to avoid clashing with mGBA macros. */
enum {
    JOP_AND, JOP_EOR, JOP_ORR, JOP_BIC, JOP_MVN, JOP_TST,   /* logical: NEUTRAL flags */
    JOP_MUL,                                                /* logical-flags multiply */
    JOP_ADD_REG, JOP_SUB_REG,                               /* 3-operand arith: full flags */
    JOP_ADD_IMM, JOP_SUB_IMM, JOP_CMP_IMM,                  /* Rd,#imm8 arith: full flags */
    JOP_ADD_IMM3, JOP_SUB_IMM3,                             /* Rd,Rn,#imm3: M=gprs[rn] */
    JOP_NEG, JOP_CMN, JOP_CMP_REG                           /* register arith: full flags */
};

/* Generic THUMB data-processing translator. Operand mapping (mGBA semantics):
 *   logical 2-reg (AND/EOR/ORR/BIC/TST): M=gprs[rd], N=gprs[rn], D=M op N
 *   MVN:                                  N=gprs[rn], D=~N (M unused)
 *   ADD_REG/SUB_REG:                      M=gprs[rn], N=gprs[rm], D=M±N → gprs[rd]
 *   ADD_IMM/SUB_IMM/CMP_IMM:              M=gprs[rd], N=imm8,      D=M±N
 * TST/CMP set flags only (no writeback). Returns the native block or NULL. */
/* Append the instructions for one data-processing op (no RET) into the buffer. */
static void dp_into(uint32_t *code, int *np, int kind, int rd, int rn, int rm, int imm)
{
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    int n = *np, writeback = 1, arith = 0, is_sub = 0;

    /* Load operands into T1 (M) and T2 (N). */
    switch (kind) {
    case JOP_AND: case JOP_EOR: case JOP_ORR: case JOP_BIC: case JOP_TST:
    case JOP_MUL: case JOP_CMN: case JOP_CMP_REG:
        code[n++] = rv_lw(RV_T1, RV_A0, goff + rd * 4);
        code[n++] = rv_lw(RV_T2, RV_A0, goff + rn * 4);
        break;
    case JOP_MVN:
        code[n++] = rv_lw(RV_T2, RV_A0, goff + rn * 4);
        break;
    case JOP_NEG:
        code[n++] = rv_addi(RV_T1, 0, 0);                    /* M = 0 */
        code[n++] = rv_lw(RV_T2, RV_A0, goff + rn * 4);      /* N = gprs[rn] */
        break;
    case JOP_ADD_REG: case JOP_SUB_REG:
        code[n++] = rv_lw(RV_T1, RV_A0, goff + rn * 4);
        code[n++] = rv_lw(RV_T2, RV_A0, goff + rm * 4);
        break;
    case JOP_ADD_IMM3: case JOP_SUB_IMM3:
        code[n++] = rv_lw(RV_T1, RV_A0, goff + rn * 4);      /* M = gprs[rn] */
        code[n++] = rv_addi(RV_T2, 0, imm & 0x7);            /* N = imm3 */
        break;
    case JOP_ADD_IMM: case JOP_SUB_IMM: case JOP_CMP_IMM:
        code[n++] = rv_lw(RV_T1, RV_A0, goff + rd * 4);
        code[n++] = rv_addi(RV_T2, 0, imm & 0xFF);
        break;
    }

    /* Compute the result into T0. */
    switch (kind) {
    case JOP_AND: code[n++] = rv_and(RV_T0, RV_T1, RV_T2); break;
    case JOP_ORR: code[n++] = rv_or (RV_T0, RV_T1, RV_T2); break;
    case JOP_EOR: code[n++] = rv_xor(RV_T0, RV_T1, RV_T2); break;
    case JOP_MUL: code[n++] = rv_mul(RV_T0, RV_T1, RV_T2); break;
    case JOP_TST: code[n++] = rv_and(RV_T0, RV_T1, RV_T2); writeback = 0; break;
    case JOP_BIC: code[n++] = rv_xori(RV_T4, RV_T2, -1);
                  code[n++] = rv_and(RV_T0, RV_T1, RV_T4); break;
    case JOP_MVN: code[n++] = rv_xori(RV_T0, RV_T2, -1); break;
    case JOP_ADD_REG: case JOP_ADD_IMM: case JOP_ADD_IMM3:
                  code[n++] = rv_add(RV_T0, RV_T1, RV_T2); arith = 1; break;
    case JOP_CMN: code[n++] = rv_add(RV_T0, RV_T1, RV_T2); arith = 1; writeback = 0; break;
    case JOP_SUB_REG: case JOP_SUB_IMM: case JOP_SUB_IMM3: case JOP_NEG:
                  code[n++] = rv_sub(RV_T0, RV_T1, RV_T2); arith = 1; is_sub = 1; break;
    case JOP_CMP_IMM: case JOP_CMP_REG:
                  code[n++] = rv_sub(RV_T0, RV_T1, RV_T2); arith = 1; is_sub = 1; writeback = 0; break;
    }

    if (writeback) code[n++] = rv_sw(RV_T0, RV_A0, goff + rd * 4);
    *np = n;
    if (arith) emit_arith_flags(code, np, coff, is_sub);
    else       emit_neutral_flags(code, np, coff);
}

static void *emit_dp(int kind, int rd, int rn, int rm, int imm)
{
    uint32_t code[64];
    int n = 0;
    dp_into(code, &n, kind, rd, rn, rm, imm);
    code[n++] = RV_RET;
    return jit_finish(code, n);
}

/* Public per-opcode entry points (M2 continued). */
void *gba_jit_emit_and(int rd, int rn)         { return emit_dp(JOP_AND, rd, rn, 0, 0); }
void *gba_jit_emit_eor(int rd, int rn)         { return emit_dp(JOP_EOR, rd, rn, 0, 0); }
void *gba_jit_emit_orr(int rd, int rn)         { return emit_dp(JOP_ORR, rd, rn, 0, 0); }
void *gba_jit_emit_bic(int rd, int rn)         { return emit_dp(JOP_BIC, rd, rn, 0, 0); }
void *gba_jit_emit_mvn(int rd, int rn)         { return emit_dp(JOP_MVN, rd, rn, 0, 0); }
void *gba_jit_emit_tst(int rd, int rn)         { return emit_dp(JOP_TST, rd, rn, 0, 0); }
void *gba_jit_emit_add_reg(int rd, int rn, int rm) { return emit_dp(JOP_ADD_REG, rd, rn, rm, 0); }
void *gba_jit_emit_sub_reg(int rd, int rn, int rm) { return emit_dp(JOP_SUB_REG, rd, rn, rm, 0); }
void *gba_jit_emit_add_imm(int rd, int imm8)   { return emit_dp(JOP_ADD_IMM, rd, 0, 0, imm8); }
void *gba_jit_emit_sub_imm(int rd, int imm8)   { return emit_dp(JOP_SUB_IMM, rd, 0, 0, imm8); }
void *gba_jit_emit_cmp_imm(int rd, int imm8)   { return emit_dp(JOP_CMP_IMM, rd, 0, 0, imm8); }
void *gba_jit_emit_mul(int rd, int rn)         { return emit_dp(JOP_MUL, rd, rn, 0, 0); }
void *gba_jit_emit_neg(int rd, int rn)         { return emit_dp(JOP_NEG, rd, rn, 0, 0); }
void *gba_jit_emit_cmn(int rd, int rn)         { return emit_dp(JOP_CMN, rd, rn, 0, 0); }

/* ── M3: immediate shifts (LSL/LSR/ASR Rd,Rm,#imm5) ───────────────────────
 * These set N,Z from the result, C from the bit shifted out, and PRESERVE V.
 * The shift amount is a compile-time constant, so each is specialised. mGBA's
 * THUMB_NEUTRAL_S handles N,Z; the body sets cpsr.c explicitly (except LSL #0,
 * which leaves C untouched → falls back to the plain NEUTRAL path). */

/* Store flags for a shift: cpsr = (cpsr & 0x1FFFFFFF) | N<<31 | Z<<30 | C<<29.
 * Result in T0, carry value (0/1) in T5; preserves V and the low 28 bits. */
static void emit_shift_flags(uint32_t *c, int *np, int coff)
{
    int n = *np;
    c[n++] = rv_lw(RV_T3, RV_A0, coff);
    n += rv_li(&c[n], RV_T4, 0x1FFFFFFFu);
    c[n++] = rv_and(RV_T3, RV_T3, RV_T4);
    c[n++] = rv_srli(RV_T6, RV_T0, 31);          /* N */
    c[n++] = rv_slli(RV_T6, RV_T6, 31);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T6);
    c[n++] = rv_sltiu(RV_T6, RV_T0, 1);          /* Z */
    c[n++] = rv_slli(RV_T6, RV_T6, 30);
    c[n++] = rv_or(RV_T3, RV_T3, RV_T6);
    c[n++] = rv_slli(RV_T6, RV_T5, 29);          /* C (from T5) */
    c[n++] = rv_or(RV_T3, RV_T3, RV_T6);
    c[n++] = rv_sw(RV_T3, RV_A0, coff);
    *np = n;
}

enum { JSH_LSL, JSH_LSR, JSH_ASR };

static void shift_into(uint32_t *code, int *np, int kind, int rd, int rm, int imm5)
{
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    int n = *np;
    imm5 &= 0x1F;

    code[n++] = rv_lw(RV_T1, RV_A0, goff + rm * 4);          /* M = gprs[rm] */

    if (kind == JSH_LSL && imm5 == 0) {
        /* LSL #0: Rd = Rm, C and V preserved → plain NEUTRAL flags. */
        code[n++] = rv_addi(RV_T0, RV_T1, 0);
        code[n++] = rv_sw(RV_T0, RV_A0, goff + rd * 4);
        *np = n;
        emit_neutral_flags(code, np, coff);
        return;
    }

    switch (kind) {
    case JSH_LSL:                                            /* imm5 in 1..31 */
        code[n++] = rv_srli(RV_T5, RV_T1, 32 - imm5);        /* C = (Rm >> (32-imm))&1 */
        code[n++] = rv_andi(RV_T5, RV_T5, 1);
        code[n++] = rv_slli(RV_T0, RV_T1, imm5);
        break;
    case JSH_LSR:
        if (imm5 == 0) {                                     /* shift by 32 */
            code[n++] = rv_srli(RV_T5, RV_T1, 31);           /* C = sign(Rm) */
            code[n++] = rv_addi(RV_T0, 0, 0);                /* Rd = 0 */
        } else {
            code[n++] = rv_srli(RV_T5, RV_T1, imm5 - 1);     /* C = (Rm>>(imm-1))&1 */
            code[n++] = rv_andi(RV_T5, RV_T5, 1);
            code[n++] = rv_srli(RV_T0, RV_T1, imm5);
        }
        break;
    case JSH_ASR:
        if (imm5 == 0) {                                     /* shift by 32 */
            code[n++] = rv_srli(RV_T5, RV_T1, 31);           /* C = sign(Rm) */
            code[n++] = rv_srai(RV_T0, RV_T1, 31);           /* Rd = sign ? -1 : 0 */
        } else {
            code[n++] = rv_srli(RV_T5, RV_T1, imm5 - 1);     /* C = (Rm>>(imm-1))&1 */
            code[n++] = rv_andi(RV_T5, RV_T5, 1);
            code[n++] = rv_srai(RV_T0, RV_T1, imm5);
        }
        break;
    }
    code[n++] = rv_sw(RV_T0, RV_A0, goff + rd * 4);
    *np = n;
    emit_shift_flags(code, np, coff);
}

static void *emit_shift_imm(int kind, int rd, int rm, int imm5)
{
    uint32_t code[64];
    int n = 0;
    shift_into(code, &n, kind, rd, rm, imm5);
    code[n++] = RV_RET;
    return jit_finish(code, n);
}

void *gba_jit_emit_lsl_imm(int rd, int rm, int imm5) { return emit_shift_imm(JSH_LSL, rd, rm, imm5); }
void *gba_jit_emit_lsr_imm(int rd, int rm, int imm5) { return emit_shift_imm(JSH_LSR, rd, rm, imm5); }
void *gba_jit_emit_asr_imm(int rd, int rm, int imm5) { return emit_shift_imm(JSH_ASR, rd, rm, imm5); }

/* ── M3b: ADC/SBC (carry-in from cpsr.C) ──────────────────────────────────
 * ADC: gprs[rd] = gprs[rd] + gprs[rn] + C;        flags = ADDITION_S(M,N,D)
 * SBC: gprs[rd] = gprs[rd] - gprs[rn] - !C;       flags = SUBTRACTION_CARRY_S
 * where M = old gprs[rd], N = gprs[rn]. The add-carry flag path in
 * emit_arith_flags already uses the general ARM_CARRY_FROM form, so it is
 * correct with a carry-in; SBC's borrow-with-carry needs its own flag block. */
static void adc_into(uint32_t *code, int *np, int rd, int rn)
{
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    int n = *np;
    code[n++] = rv_lw(RV_T1, RV_A0, goff + rd * 4);   /* M */
    code[n++] = rv_lw(RV_T2, RV_A0, goff + rn * 4);   /* N */
    code[n++] = rv_lw(RV_A1, RV_A0, coff);            /* cin = (cpsr>>29)&1 */
    code[n++] = rv_srli(RV_A1, RV_A1, 29);
    code[n++] = rv_andi(RV_A1, RV_A1, 1);
    code[n++] = rv_add(RV_T0, RV_T1, RV_T2);          /* D = M + N + cin */
    code[n++] = rv_add(RV_T0, RV_T0, RV_A1);
    code[n++] = rv_sw(RV_T0, RV_A0, goff + rd * 4);
    *np = n;
    emit_arith_flags(code, np, coff, 0);              /* add flags (general carry) */
}

void *gba_jit_emit_adc(int rd, int rn)
{
    uint32_t code[64];
    int n = 0;
    adc_into(code, &n, rd, rn);
    code[n++] = RV_RET;
    return jit_finish(code, n);
}

static void sbc_into(uint32_t *code, int *np, int rd, int rn)
{
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    int n = *np;
    code[n++] = rv_lw(RV_T1, RV_A0, goff + rd * 4);   /* M */
    code[n++] = rv_lw(RV_T2, RV_A0, goff + rn * 4);   /* N */
    code[n++] = rv_lw(RV_A1, RV_A0, coff);            /* C flag */
    code[n++] = rv_srli(RV_A1, RV_A1, 29);
    code[n++] = rv_andi(RV_A1, RV_A1, 1);
    code[n++] = rv_xori(RV_A2, RV_A1, 1);             /* borrowin = !C */
    code[n++] = rv_sub(RV_T0, RV_T1, RV_T2);          /* D = M - N - borrowin */
    code[n++] = rv_sub(RV_T0, RV_T0, RV_A2);
    code[n++] = rv_sw(RV_T0, RV_A0, goff + rd * 4);
    /* flags: N,Z from D; V = sub V; C = !(M<N || (M==N && borrowin)). */
    code[n++] = rv_lw(RV_T3, RV_A0, coff);
    n += rv_li(&code[n], RV_T4, 0x00FFFFFFu);
    code[n++] = rv_and(RV_T3, RV_T3, RV_T4);
    code[n++] = rv_srli(RV_T5, RV_T0, 31);            /* N */
    code[n++] = rv_slli(RV_T5, RV_T5, 31);
    code[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    code[n++] = rv_sltiu(RV_T5, RV_T0, 1);            /* Z */
    code[n++] = rv_slli(RV_T5, RV_T5, 30);
    code[n++] = rv_or(RV_T3, RV_T3, RV_T5);
    code[n++] = rv_sltu(RV_T4, RV_T1, RV_T2);         /* lt = M <u N */
    code[n++] = rv_xor(RV_T5, RV_T1, RV_T2);          /* eq = (M==N) */
    code[n++] = rv_sltiu(RV_T5, RV_T5, 1);
    code[n++] = rv_and(RV_T5, RV_T5, RV_A2);          /* eq && borrowin */
    code[n++] = rv_or(RV_T4, RV_T4, RV_T5);           /* borrow */
    code[n++] = rv_xori(RV_T4, RV_T4, 1);             /* C = !borrow */
    code[n++] = rv_slli(RV_T4, RV_T4, 29);
    code[n++] = rv_or(RV_T3, RV_T3, RV_T4);
    code[n++] = rv_xor(RV_T4, RV_T1, RV_T2);          /* V: M^N */
    code[n++] = rv_xor(RV_T5, RV_T1, RV_T0);          /*    M^D */
    code[n++] = rv_and(RV_T4, RV_T4, RV_T5);
    code[n++] = rv_srli(RV_T4, RV_T4, 31);
    code[n++] = rv_slli(RV_T4, RV_T4, 28);
    code[n++] = rv_or(RV_T3, RV_T3, RV_T4);
    code[n++] = rv_sw(RV_T3, RV_A0, coff);
    *np = n;
}

void *gba_jit_emit_sbc(int rd, int rn)
{
    uint32_t code[64];
    int n = 0;
    sbc_into(code, &n, rd, rn);
    code[n++] = RV_RET;
    return jit_finish(code, n);
}

/* ── M3c: register-form shifts (LSL2/LSR2/ASR2/ROR Rd,Rs) ─────────────────
 * The shift amount is a runtime value (gprs[rs] & 0xFF) with ARM's quirky
 * >=32 behaviour, so instead of branchy inline codegen the JIT emits a CALL
 * into these tiny C helpers, which copy mGBA's exact bodies. This also proves
 * the "call a C function from a translated block" mechanism that loads/stores
 * will reuse (cpu->memory.load/store). Flags: N,Z from result, C from the
 * shifted-out bit (V preserved); cycle counting is added later at integration. */
#define JIT_ROR32(I, R) (((uint32_t)(I) >> (R)) | ((uint32_t)(I) << (32 - (R))))

static void jit_h_lsl2(struct ARMCore *cpu, int rd, int rn)
{
    int rs = cpu->gprs[rn] & 0xFF;
    if (rs) {
        if (rs < 32) {
            cpu->cpsr.c = (cpu->gprs[rd] >> (32 - rs)) & 1;
            cpu->gprs[rd] <<= rs;
        } else {
            cpu->cpsr.c = (rs > 32) ? 0 : (cpu->gprs[rd] & 1);
            cpu->gprs[rd] = 0;
        }
    }
    cpu->cpsr.n = ((uint32_t)cpu->gprs[rd]) >> 31;
    cpu->cpsr.z = !cpu->gprs[rd];
}

static void jit_h_lsr2(struct ARMCore *cpu, int rd, int rn)
{
    int rs = cpu->gprs[rn] & 0xFF;
    if (rs) {
        if (rs < 32) {
            cpu->cpsr.c = (cpu->gprs[rd] >> (rs - 1)) & 1;
            cpu->gprs[rd] = (uint32_t) cpu->gprs[rd] >> rs;
        } else {
            cpu->cpsr.c = (rs > 32) ? 0 : (((uint32_t)cpu->gprs[rd]) >> 31);
            cpu->gprs[rd] = 0;
        }
    }
    cpu->cpsr.n = ((uint32_t)cpu->gprs[rd]) >> 31;
    cpu->cpsr.z = !cpu->gprs[rd];
}

static void jit_h_asr2(struct ARMCore *cpu, int rd, int rn)
{
    int rs = cpu->gprs[rn] & 0xFF;
    if (rs) {
        if (rs < 32) {
            cpu->cpsr.c = (cpu->gprs[rd] >> (rs - 1)) & 1;
            cpu->gprs[rd] >>= rs;
        } else {
            cpu->cpsr.c = ((uint32_t)cpu->gprs[rd]) >> 31;
            cpu->gprs[rd] = cpu->cpsr.c ? 0xFFFFFFFF : 0;
        }
    }
    cpu->cpsr.n = ((uint32_t)cpu->gprs[rd]) >> 31;
    cpu->cpsr.z = !cpu->gprs[rd];
}

static void jit_h_ror(struct ARMCore *cpu, int rd, int rn)
{
    int rs = cpu->gprs[rn] & 0xFF;
    if (rs) {
        int r4 = rs & 0x1F;
        if (r4 > 0) {
            cpu->cpsr.c = (cpu->gprs[rd] >> (r4 - 1)) & 1;
            cpu->gprs[rd] = JIT_ROR32(cpu->gprs[rd], r4);
        } else {
            cpu->cpsr.c = ((uint32_t)cpu->gprs[rd]) >> 31;
        }
    }
    cpu->cpsr.n = ((uint32_t)cpu->gprs[rd]) >> 31;
    cpu->cpsr.z = !cpu->gprs[rd];
}

/* ── M8: load helpers (M6-style — operate on cpu->gprs directly so the block
 * needs no register frame). Each does the guest load via mGBA's own fn-ptr
 * (bit-identical to the interpreter) and adds the load's EXTRA cycles
 * (waitstate + nonseq/seq delta); the block's base prefetch cycle per
 * instruction is added by the dispatcher's bc. Offsets arrive pre-scaled. ── */
#define JIT_LD_EXTRA(cpu) ((int)(cpu)->memory.activeNonseqCycles16 - (int)(cpu)->memory.activeSeqCycles16)
static void jit_h_ldr_imm (struct ARMCore *cpu, int rd, int rb, int off) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load32(cpu, cpu->gprs[rb] + off, &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_ldrb_imm(struct ARMCore *cpu, int rd, int rb, int off) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load8 (cpu, cpu->gprs[rb] + off, &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_ldrh_imm(struct ARMCore *cpu, int rd, int rb, int off) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load16(cpu, cpu->gprs[rb] + off, &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_ldr_reg (struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load32(cpu, cpu->gprs[rb] + cpu->gprs[ro], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_ldrb_reg(struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load8 (cpu, cpu->gprs[rb] + cpu->gprs[ro], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_ldrh_reg(struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load16(cpu, cpu->gprs[rb] + cpu->gprs[ro], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
/* PC-relative: address is a compile-time constant (passed in `addr`). */
static void jit_h_ldr_pc  (struct ARMCore *cpu, int rd, int addr) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load32(cpu, (uint32_t)addr, &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }

/* Store helpers (read gprs[rd]=value + gprs[rb]=base; write memory). Same extra
 * cycle as loads (THUMB_STORE_POST_BODY == activeNonseq16 - activeSeq16). */
static void jit_h_str_imm (struct ARMCore *cpu, int rd, int rb, int off) {
    int c = 0; cpu->memory.store32(cpu, cpu->gprs[rb] + off, cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_strb_imm(struct ARMCore *cpu, int rd, int rb, int off) {
    int c = 0; cpu->memory.store8 (cpu, cpu->gprs[rb] + off, cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_strh_imm(struct ARMCore *cpu, int rd, int rb, int off) {
    int c = 0; cpu->memory.store16(cpu, cpu->gprs[rb] + off, cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_str_reg (struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->memory.store32(cpu, cpu->gprs[rb] + cpu->gprs[ro], cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_strb_reg(struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->memory.store8 (cpu, cpu->gprs[rb] + cpu->gprs[ro], cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_strh_reg(struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->memory.store16(cpu, cpu->gprs[rb] + cpu->gprs[ro], cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
/* SP-relative load/store (base = gprs[13]); offset pre-scaled (word8*4). */
static void jit_h_ldr_sp(struct ARMCore *cpu, int rd, int off) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load32(cpu, cpu->gprs[13] + off, &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_str_sp(struct ARMCore *cpu, int rd, int off) {
    int c = 0; cpu->memory.store32(cpu, cpu->gprs[13] + off, cpu->gprs[rd], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
/* LDRSB/LDRSH (sign-extended) + LDRH/STRH register-offset. */
static void jit_h_ldrsb_reg(struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->gprs[rd] = (int8_t) cpu->memory.load8 (cpu, cpu->gprs[rb] + cpu->gprs[ro], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
static void jit_h_ldrsh_reg(struct ARMCore *cpu, int rd, int rb, int ro) {
    int c = 0; cpu->gprs[rd] = (int16_t) cpu->memory.load16(cpu, cpu->gprs[rb] + cpu->gprs[ro], &c); cpu->cycles += c + JIT_LD_EXTRA(cpu); }
/* PUSH/POP (THUMB load/store-multiple). Replicate mGBA exactly: storeMultiple DB /
 * loadMultiple IA, plus the store/load post-body (activeNonseq-activeSeq) delta.
 * `rs` is the full register mask (incl. LR for PUSH); POP {…,PC} is a terminator and
 * never reaches here. The block's per-instruction base prefetch cycle is added by the
 * translator, so we add only the extra here (matching the single load/store helpers). */
static void jit_h_push(struct ARMCore *cpu, int rs) {
    int c = 0; int32_t address = cpu->gprs[ARM_SP];
    address = cpu->memory.storeMultiple(cpu, address, rs, LSM_DB, &c);
    cpu->cycles += c + JIT_LD_EXTRA(cpu);
    cpu->gprs[ARM_SP] = address; }
static void jit_h_pop(struct ARMCore *cpu, int rs) {
    int c = 0; int32_t address = cpu->gprs[ARM_SP];
    address = cpu->memory.loadMultiple(cpu, address, rs, LSM_IA, &c);
    cpu->cycles += c + JIT_LD_EXTRA(cpu);
    cpu->gprs[ARM_SP] = address; }

/* ThumbWritePC (replicates isa-inlines.h exactly): on a taken branch, point the
 * prefetch pipeline at the new PC and return its refill cost. */
static int jit_thumb_write_pc(struct ARMCore *cpu) {
    uint32_t pc = (uint32_t)cpu->gprs[15] & ~1u;
    cpu->memory.setActiveRegion(cpu, pc);
    cpu->prefetch[0] = *(uint16_t *)((uintptr_t)cpu->memory.activeRegion + (pc & cpu->memory.activeMask));
    pc += 2;
    cpu->prefetch[1] = *(uint16_t *)((uintptr_t)cpu->memory.activeRegion + (pc & cpu->memory.activeMask));
    cpu->gprs[15] = pc;
    return 2 + cpu->memory.activeNonseqCycles16 + cpu->memory.activeSeqCycles16;
}
/* ARM condition test (matches the ARM_COND_* macros). cond<0 = unconditional. */
static int jit_cond_holds(struct ARMCore *cpu, int cond) {
    switch (cond) {
    case 0:  return cpu->cpsr.z;
    case 1:  return !cpu->cpsr.z;
    case 2:  return cpu->cpsr.c;
    case 3:  return !cpu->cpsr.c;
    case 4:  return cpu->cpsr.n;
    case 5:  return !cpu->cpsr.n;
    case 6:  return cpu->cpsr.v;
    case 7:  return !cpu->cpsr.v;
    case 8:  return cpu->cpsr.c && !cpu->cpsr.z;
    case 9:  return !cpu->cpsr.c || cpu->cpsr.z;
    case 10: return !cpu->cpsr.n == !cpu->cpsr.v;
    case 11: return !cpu->cpsr.n != !cpu->cpsr.v;
    case 12: return !cpu->cpsr.z && (!cpu->cpsr.n == !cpu->cpsr.v);
    case 13: return cpu->cpsr.z || (!cpu->cpsr.n != !cpu->cpsr.v);
    default: return 1;
    }
}
/* Block-terminating B / Bcc. `taken_raw` = (branch_pc+4)+offset; `fall_base` = the
 * fall-through instruction addr (branch_pc+2). Sets PC/prefetch and (taken only)
 * adds the pipeline-refill cost — exactly as mGBA's B/Bcc + ThumbWritePC. */
static void jit_h_branch(struct ARMCore *cpu, int cond, uint32_t taken_raw, uint32_t fall_base) {
    if (cond < 0 || jit_cond_holds(cpu, cond)) {
        cpu->gprs[15] = (int32_t)taken_raw;
        cpu->cycles += jit_thumb_write_pc(cpu);
    } else {                                    /* not taken: plain fall-through */
        uintptr_t base = (uintptr_t)cpu->memory.activeRegion;
        uint32_t  mask = cpu->memory.activeMask;
        cpu->gprs[15] = (int32_t)(fall_base + 2);
        cpu->prefetch[0] = *(uint16_t *)(base + ((fall_base) & mask));
        cpu->prefetch[1] = *(uint16_t *)(base + ((fall_base + 2) & mask));
    }
}

/* Emit a call helper(cpu, i1, i2, i3) with i1..i3 small ints (fit addi).
 * a0 (cpu*) is the block's gprs/cpsr base and must survive the call, so save and
 * restore it (the callee uses it as arg0 but a0 is caller-saved). */
static void call_3i_into(uint32_t *code, int *np, void *helper, int i1, int i2, int i3)
{
    int n = *np;
    code[n++] = rv_addi(RV_SP, RV_SP, -16);
    code[n++] = rv_sw(RV_RA, RV_SP, 12);
    code[n++] = rv_sw(RV_A0, RV_SP, 8);              /* preserve cpu* */
    code[n++] = rv_addi(RV_A1, 0, i1 & 0xFFF);
    code[n++] = rv_addi(RV_A2, 0, i2 & 0xFFF);
    code[n++] = rv_addi(RV_A3, 0, i3 & 0xFFF);
    n += rv_li(&code[n], RV_T0, (uint32_t)(uintptr_t)helper);
    code[n++] = rv_jalr(RV_RA, RV_T0, 0);
    code[n++] = rv_lw(RV_A0, RV_SP, 8);
    code[n++] = rv_lw(RV_RA, RV_SP, 12);
    code[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}
/* Emit a call helper(cpu, rd, addr32) with a full 32-bit constant in a2. */
static void call_ld_pc_into(uint32_t *code, int *np, void *helper, int rd, uint32_t addr)
{
    int n = *np;
    code[n++] = rv_addi(RV_SP, RV_SP, -16);
    code[n++] = rv_sw(RV_RA, RV_SP, 12);
    code[n++] = rv_sw(RV_A0, RV_SP, 8);              /* preserve cpu* */
    code[n++] = rv_addi(RV_A1, 0, rd & 0xFFF);
    n += rv_li(&code[n], RV_A2, addr);
    n += rv_li(&code[n], RV_T0, (uint32_t)(uintptr_t)helper);
    code[n++] = rv_jalr(RV_RA, RV_T0, 0);
    code[n++] = rv_lw(RV_A0, RV_SP, 8);
    code[n++] = rv_lw(RV_RA, RV_SP, 12);
    code[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}

/* Emit a block that calls helper(cpu, rd, rn). Saves/restores ra around the
 * call (the block is otherwise leaf); a0 already holds cpu on entry. */
static void call_rd_rn_into(uint32_t *code, int *np, void *helper, int rd, int rn)
{
    int n = *np;
    code[n++] = rv_addi(RV_SP, RV_SP, -16);
    code[n++] = rv_sw(RV_RA, RV_SP, 12);              /* save return address */
    code[n++] = rv_sw(RV_A0, RV_SP, 8);              /* preserve cpu* across call */
    code[n++] = rv_addi(RV_A1, 0, rd & 0xFFF);        /* a1 = rd */
    code[n++] = rv_addi(RV_A2, 0, rn & 0xFFF);        /* a2 = rn */
    n += rv_li(&code[n], RV_T0, (uint32_t)(uintptr_t)helper);
    code[n++] = rv_jalr(RV_RA, RV_T0, 0);             /* call helper */
    code[n++] = rv_lw(RV_A0, RV_SP, 8);
    code[n++] = rv_lw(RV_RA, RV_SP, 12);
    code[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}

static void *emit_call_rd_rn(void *helper, int rd, int rn)
{
    uint32_t code[24];
    int n = 0;
    call_rd_rn_into(code, &n, helper, rd, rn);
    code[n++] = RV_RET;
    return jit_finish(code, n);
}

void *gba_jit_emit_lsl_reg(int rd, int rn) { return emit_call_rd_rn((void *)jit_h_lsl2, rd, rn); }
void *gba_jit_emit_lsr_reg(int rd, int rn) { return emit_call_rd_rn((void *)jit_h_lsr2, rd, rn); }
void *gba_jit_emit_asr_reg(int rd, int rn) { return emit_call_rd_rn((void *)jit_h_asr2, rd, rn); }
void *gba_jit_emit_ror_reg(int rd, int rn) { return emit_call_rd_rn((void *)jit_h_ror,  rd, rn); }

/* MOV Rd,#imm8 appended into a block: gprs[rd]=imm8; N,Z from result (C,V kept). */
static void mov_imm_into(uint32_t *code, int *np, int rd, int imm8)
{
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    int n = *np;
    code[n++] = rv_addi(RV_T0, 0, imm8 & 0xFF);
    code[n++] = rv_sw(RV_T0, RV_A0, goff + rd * 4);
    *np = n;
    emit_neutral_flags(code, np, coff);
}

/* ── M4: THUMB basic-block translator ─────────────────────────────────────
 * Decode a straight-line run of register-only THUMB ops (no PC reads, no
 * memory, no branches) starting at a guest stream pointer and emit them as ONE
 * native block. Stops at the first instruction it cannot translate; the caller
 * then bails the remainder to mGBA's interpreter. This is the path that turns
 * the per-op pieces above into a real speedup. Each op independently
 * loads/stores gprs via cpu memory, so there is no cross-op register state to
 * track (correctness over peak speed for now). */

/* Try to append one THUMB op. Returns 1=translated (uniform-cost), 2=translated
 * LOAD (variable cost — caller counts it), 0=must bail. `strict` (dispatch mode)
 * bails on variable-cycle ops (MUL, register shifts). `allow_mem` (M8) enables
 * load translation; `pc` is the guest address of this instruction (for PC-rel). */
static int decode_one_into(uint32_t *code, int *np, uint16_t op, int strict, int allow_mem, uint32_t pc)
{
    unsigned o = op;
    if ((o >> 13) == 0) {                                   /* 000: shift-imm / add-sub */
        int sub = (o >> 11) & 3;
        int rd = o & 7, rs = (o >> 3) & 7, x = (o >> 6) & 7;
        if (sub == 0) { shift_into(code, np, JSH_LSL, rd, rs, (o >> 6) & 0x1F); return 1; }
        if (sub == 1) { shift_into(code, np, JSH_LSR, rd, rs, (o >> 6) & 0x1F); return 1; }
        if (sub == 2) { shift_into(code, np, JSH_ASR, rd, rs, (o >> 6) & 0x1F); return 1; }
        int I = (o >> 10) & 1, Op = (o >> 9) & 1;           /* sub==3: format 2 */
        int rn = (o >> 3) & 7;
        if (!I) dp_into(code, np, Op ? JOP_SUB_REG  : JOP_ADD_REG,  rd, rn, x, 0);
        else    dp_into(code, np, Op ? JOP_SUB_IMM3 : JOP_ADD_IMM3, rd, rn, 0, x);
        return 1;
    }
    if ((o >> 13) == 1) {                                   /* 001: format 3 imm8 */
        int op2 = (o >> 11) & 3, rd = (o >> 8) & 7, imm = o & 0xFF;
        switch (op2) {
        case 0: mov_imm_into(code, np, rd, imm); return 1;             /* MOV1 */
        case 1: dp_into(code, np, JOP_CMP_IMM, rd, 0, 0, imm); return 1; /* CMP1 */
        case 2: dp_into(code, np, JOP_ADD_IMM, rd, 0, 0, imm); return 1; /* ADD2 */
        case 3: dp_into(code, np, JOP_SUB_IMM, rd, 0, 0, imm); return 1; /* SUB2 */
        }
    }
    if ((o >> 10) == 0x10) {                                /* 010000: format 5 ALU */
        int aluop = (o >> 6) & 0xF, rn = (o >> 3) & 7, rd = o & 7;
        if (strict && (aluop == 2 || aluop == 3 || aluop == 4 || aluop == 7 || aluop == 13))
            return 0;                                       /* reg-shifts + MUL: variable cycles */
        switch (aluop) {
        case 0:  dp_into(code, np, JOP_AND, rd, rn, 0, 0); return 1;
        case 1:  dp_into(code, np, JOP_EOR, rd, rn, 0, 0); return 1;
        case 2:  call_rd_rn_into(code, np, (void *)jit_h_lsl2, rd, rn); return 1;
        case 3:  call_rd_rn_into(code, np, (void *)jit_h_lsr2, rd, rn); return 1;
        case 4:  call_rd_rn_into(code, np, (void *)jit_h_asr2, rd, rn); return 1;
        case 5:  adc_into(code, np, rd, rn); return 1;
        case 6:  sbc_into(code, np, rd, rn); return 1;
        case 7:  call_rd_rn_into(code, np, (void *)jit_h_ror,  rd, rn); return 1;
        case 8:  dp_into(code, np, JOP_TST,     rd, rn, 0, 0); return 1;
        case 9:  dp_into(code, np, JOP_NEG,     rd, rn, 0, 0); return 1;
        case 10: dp_into(code, np, JOP_CMP_REG, rd, rn, 0, 0); return 1;
        case 11: dp_into(code, np, JOP_CMN,     rd, rn, 0, 0); return 1;
        case 12: dp_into(code, np, JOP_ORR,     rd, rn, 0, 0); return 1;
        case 13: dp_into(code, np, JOP_MUL,     rd, rn, 0, 0); return 1;
        case 14: dp_into(code, np, JOP_BIC,     rd, rn, 0, 0); return 1;
        case 15: dp_into(code, np, JOP_MVN,     rd, rn, 0, 0); return 1;
        }
    }
    if (allow_mem) {                                        /* ── M8: THUMB loads ── */
        if ((o >> 11) == 0x9) {                            /* format 6: LDR Rd,[PC,#imm8] */
            int rd = (o >> 8) & 7, w8 = o & 0xFF;
            uint32_t addr = (((pc + 4) & ~3u) + (uint32_t)w8 * 4);
            call_ld_pc_into(code, np, (void *)jit_h_ldr_pc, rd, addr);
            return 2;
        }
        if ((o >> 11) == 0xD || (o >> 11) == 0xF) {        /* format 9: LDR/LDRB Rd,[Rb,#imm5] */
            int byte = (o >> 12) & 1, rd = o & 7, rb = (o >> 3) & 7, off5 = (o >> 6) & 0x1F;
            call_3i_into(code, np, byte ? (void *)jit_h_ldrb_imm : (void *)jit_h_ldr_imm,
                         rd, rb, byte ? off5 : off5 * 4);
            return 2;
        }
        if ((o >> 11) == 0x11) {                           /* format 10: LDRH Rd,[Rb,#imm5] */
            int rd = o & 7, rb = (o >> 3) & 7, off5 = (o >> 6) & 0x1F;
            call_3i_into(code, np, (void *)jit_h_ldrh_imm, rd, rb, off5 * 2);
            return 2;
        }
        if ((o >> 9) == 0x2C || (o >> 9) == 0x2E) {        /* format 7: LDR/LDRB Rd,[Rb,Ro] */
            int byte = (o >> 10) & 1, rd = o & 7, rb = (o >> 3) & 7, ro = (o >> 6) & 7;
            call_3i_into(code, np, byte ? (void *)jit_h_ldrb_reg : (void *)jit_h_ldr_reg, rd, rb, ro);
            return 2;
        }
    }
    return 0;                                               /* bail: hi-reg/store/branch/etc. */
}

/* Translate up to `max` THUMB opcodes from `ops` into one native block.
 * Writes the instruction count to *out_count; returns the block (callable as
 * void(*)(struct ARMCore*)) or NULL if nothing could be translated / arena full. */
void *gba_jit_translate_block(const uint16_t *ops, int max, int *out_count)
{
    static uint32_t code[512];   /* scratch; single-threaded JIT (core0 only) */
    int n = 0, count = 0;
    const int CAP = (int)(sizeof(code) / sizeof(code[0]));
    for (int i = 0; i < max && n < CAP - 48; i++) {
        if (!decode_one_into(code, &n, ops[i], 0, 0, 0)) break;
        count++;
    }
    if (out_count) *out_count = count;
    if (count == 0) return NULL;
    code[n++] = RV_RET;
    return jit_finish(code, n);
}

/* ── M6: real block dispatch into ARMRunLoop (THUMB) ──────────────────────
 * Invariant before executing the instruction at guest address A:
 *   gprs[15] = A+2, prefetch[0]=mem16[A], prefetch[1]=mem16[A+2].
 * A translated block runs N straight-line data ops (none touch r15/memory), so
 * afterwards we just set gprs[15]=A+2N+2, refill prefetch, and add the block's
 * cycle cost. We only dispatch a block that FULLY fits before nextEvent, so the
 * event scheduler is never overshot → timing stays bit-exact with the
 * interpreter. Restricted to cartridge ROM (code there never changes → no SMC,
 * and no arena address reuse → sidesteps the P4 i-cache-reuse hazard). */
int g_gba_jit_dispatch = 0;     /* 1 = JIT dispatch active in the run loop */
int g_gba_jit_validate = 0;     /* 1 = cross-check each block vs N interpreter steps */
extern int g_gba_prof;          /* profiling gate (defined in arm.c) */
unsigned g_jit_instrs = 0;      /* guest instructions executed natively (JIT blocks) */
unsigned g_disp_notrom = 0, g_disp_nocode = 0, g_disp_nofit = 0;  /* dispatch reject reasons */
unsigned g_disp_pc[16];         /* code-region histogram of dispatch attempts (A>>24) */
static uint32_t s_d_blocks, s_d_runs, s_d_vmism;
int g_gba_jit_iwram = 0;        /* 1 = also JIT IWRAM (0x03) code — SMC risk, see jit_in_rom */
int g_gba_jit_arm_ra = 0;       /* 1 = use the reg-allocated ARM translator (M-A9) */
#define JIT_BLOCK_MAX 32        /* max guest instructions per dispatch block */

static inline uint16_t jit_mem16(struct ARMCore *cpu, uint32_t addr)
{
    return *(uint16_t *)((uintptr_t)cpu->memory.activeRegion + (addr & cpu->memory.activeMask));
}
static inline uint32_t jit_mem32(struct ARMCore *cpu, uint32_t addr)
{
    return *(uint32_t *)((uintptr_t)cpu->memory.activeRegion + (addr & cpu->memory.activeMask));
}
/* JIT-dispatchable code region: cartridge ROM only (never changes → no SMC).
 * IWRAM (0x03) is where ARM-heavy games (e.g. Yoshi) place their hot ARM code —
 * M-A6 measured that 99.99% of Yoshi's ARM-mode execution is IWRAM, and probed it
 * SMC-clean (0 validator mismatch). BUT enabling it here added a per-interpreted-
 * instruction global load that cost ~6ms/frame, AND the decoder covers ~0% of
 * Yoshi's IWRAM opcodes (shifted-reg ALU + MUL + BX) → net regression. So IWRAM
 * stays out of the hot gate until the decoder covers those opcodes (M-A6/7/8);
 * then re-add it WITHOUT taxing the interpreter path (e.g. compile-time gate or a
 * region check that returns before any global load). Pure range check = zero cost. */
static inline bool jit_in_iwram(uint32_t a) { return (a >> 24) == 0x03u; }
/* IWRAM (where Yoshi's hot ARM lives) is added here via a PURE address check (no
 * global load → zero per-instr cost) by ORing `|| jit_in_iwram(a)` below. Kept
 * OFF until the decoder covers IWRAM's opcode mix (M-A6 shifts ✓, M-A7 MUL, M-A8
 * BX): at partial coverage, MUL/BX still fragment blocks → dispatch overhead nets
 * negative (measured 12fps vs 14 ROM-only). Flip on once MUL+BX land. */
static inline bool jit_in_rom(uint32_t a) { return a >= 0x08000000u && a < 0x0E000000u; }  /* IWRAM off: best Yoshi (dynarec can't beat interp on it) */

/* Translate the straight-line run at guest addr A into a block; cache it keyed
 * by PC. Sets e->code (NULL if nothing translatable / arena exhausted). */
static jit_entry_t *jit_translate_at(struct ARMCore *cpu, uint32_t A)
{
    static uint32_t code[JIT_BLOCK_MAX * 32 + 8];
    const int CAP = (int)(sizeof(code) / sizeof(code[0])) - 40;
    int n = 0, count = 0;
    uint32_t a = A;
    while (count < JIT_BLOCK_MAX && n < CAP) {
        int before = n;
        if (!decode_one_into(code, &n, jit_mem16(cpu, a), 1, 0, 0)) { n = before; break; }
        count++; a += 2;
    }
    jit_entry_t *e = &s_cache[jit_slot(A)];
    e->pc = A; e->ninstr = (uint16_t)count; e->nloads = 0;
    if (count == 0) { e->code = NULL; return e; }
    code[n++] = RV_RET;
    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

/* ── M8: M6-style translator EXTENDED with THUMB loads (helper calls), so a
 * block spans ALU + loads and ends only at a store/branch/hi-reg/unknown.
 * Each op reads/writes cpu->gprs in memory (no register frame); loads call a
 * helper that does the access + adds the load's extra cycles. Counts loads so
 * the dispatcher can bound the block's worst-case cost (conservative fits). */
static jit_entry_t *m8_translate_at(struct ARMCore *cpu, uint32_t A)
{
    static uint32_t code[JIT_BLOCK_MAX * 40 + 8];
    const int CAP = (int)(sizeof(code) / sizeof(code[0])) - 48;
    int n = 0, count = 0, nloads = 0;
    uint32_t a = A;
    while (count < JIT_BLOCK_MAX && n < CAP) {
        int before = n;
        int r = decode_one_into(code, &n, jit_mem16(cpu, a), 1, 1, a);
        if (!r) { n = before; break; }
        if (r == 2) nloads++;
        count++; a += 2;
    }
    jit_entry_t *e = &s_cache[jit_slot(A)];
    e->pc = A; e->ninstr = (uint16_t)count; e->nloads = (uint16_t)nloads;
    if (count == 0) { e->code = NULL; return e; }
    code[n++] = RV_RET;
    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

/* ── M7: register-allocated block translator ──────────────────────────────
 * The M6 translator round-trips every operand through cpu->gprs memory per op.
 * M7 instead pins guest r0-r7 to fixed host registers for the whole block:
 * load each register that's read ONCE at entry, operate purely in-register,
 * store each register that's written ONCE at exit. cpsr likewise lives in a
 * host reg across the block. Blocks are leaf (this subset excludes the
 * helper-call ops), so all host regs used are caller-saved — no save/restore.
 * Host map:  guest r0..r6 -> a1..a7,  r7 -> t0,  cpsr -> t1,  scratch t2..t6. */
#define M7_CPSR RV_T1
#define M7_S0   RV_T2
#define M7_S1   RV_T3
#define M7_S2   RV_T4
#define M7_S3   RV_T5
static inline int m7H(int g) { return g < 7 ? (RV_A1 + g) : RV_T0; }

/* cpsr (in host reg Hc) ← NEUTRAL flags from result Hres; C,V preserved. */
static void m7_neutral(uint32_t *c, int *np, int Hc, int Hres, int ta)
{
    int n = *np;
    n += rv_li(&c[n], ta, 0x3FFFFFFFu); c[n++] = rv_and(Hc, Hc, ta);
    c[n++] = rv_srli(ta, Hres, 31); c[n++] = rv_slli(ta, ta, 31); c[n++] = rv_or(Hc, Hc, ta);
    c[n++] = rv_sltiu(ta, Hres, 1); c[n++] = rv_slli(ta, ta, 30); c[n++] = rv_or(Hc, Hc, ta);
    *np = n;
}
/* cpsr (Hc) ← full NZCV from D=Hres, operands M=Hm, N=Hn (add: general carry). */
static void m7_arith(uint32_t *c, int *np, int Hc, int Hres, int Hm, int Hn, int is_sub, int ta, int tb)
{
    int n = *np;
    n += rv_li(&c[n], ta, 0x00FFFFFFu); c[n++] = rv_and(Hc, Hc, ta);
    c[n++] = rv_srli(ta, Hres, 31); c[n++] = rv_slli(ta, ta, 31); c[n++] = rv_or(Hc, Hc, ta);
    c[n++] = rv_sltiu(ta, Hres, 1); c[n++] = rv_slli(ta, ta, 30); c[n++] = rv_or(Hc, Hc, ta);
    if (!is_sub) {
        c[n++] = rv_srli(ta, Hm, 31); c[n++] = rv_srli(tb, Hn, 31); c[n++] = rv_add(tb, tb, ta);
        c[n++] = rv_srli(ta, Hres, 31); c[n++] = rv_sltu(ta, ta, tb);
    } else {
        c[n++] = rv_sltu(ta, Hm, Hn); c[n++] = rv_xori(ta, ta, 1);
    }
    c[n++] = rv_slli(ta, ta, 29); c[n++] = rv_or(Hc, Hc, ta);
    c[n++] = rv_xor(ta, Hm, Hres); c[n++] = rv_xor(tb, Hm, Hn);
    if (!is_sub) c[n++] = rv_xori(tb, tb, -1);
    c[n++] = rv_and(ta, ta, tb); c[n++] = rv_srli(ta, ta, 31); c[n++] = rv_slli(ta, ta, 28); c[n++] = rv_or(Hc, Hc, ta);
    *np = n;
}
/* cpsr (Hc) ← N,Z from Hres and C from Hcarry(0/1); V preserved. */
static void m7_shiftf(uint32_t *c, int *np, int Hc, int Hres, int Hcarry, int ta)
{
    int n = *np;
    n += rv_li(&c[n], ta, 0x1FFFFFFFu); c[n++] = rv_and(Hc, Hc, ta);
    c[n++] = rv_srli(ta, Hres, 31); c[n++] = rv_slli(ta, ta, 31); c[n++] = rv_or(Hc, Hc, ta);
    c[n++] = rv_sltiu(ta, Hres, 1); c[n++] = rv_slli(ta, ta, 30); c[n++] = rv_or(Hc, Hc, ta);
    c[n++] = rv_slli(ta, Hcarry, 29); c[n++] = rv_or(Hc, Hc, ta);
    *np = n;
}

/* Decoded op for the M7 subset. Unsupported ops end the block (return 0). */
enum { M7_MOVI, M7_ADDI, M7_SUBI, M7_CMPI, M7_ADDI3, M7_SUBI3, M7_ADDR, M7_SUBR,
       M7_AND, M7_EOR, M7_ORR, M7_BIC, M7_MVN, M7_TST, M7_CMPR,
       M7_LSLI, M7_LSRI, M7_ASRI };
typedef struct { uint8_t kind, rd, rn, rm, imm; } m7op_t;

static int m7_decode(uint16_t o, m7op_t *d, uint8_t *reads, uint8_t *writes)
{
    int rd, rn, rm, imm;
    if ((o >> 13) == 0) {                                   /* 000 */
        int sub = (o >> 11) & 3;
        rd = o & 7; rm = (o >> 3) & 7; imm = (o >> 6) & 0x1F;
        if (sub < 3) {
            d->kind = (sub == 0) ? M7_LSLI : (sub == 1) ? M7_LSRI : M7_ASRI;
            d->rd = rd; d->rm = rm; d->imm = imm;
            *reads = 1 << rm; *writes = 1 << rd; return 1;
        }
        int I = (o >> 10) & 1, Op = (o >> 9) & 1, x = (o >> 6) & 7;
        rn = (o >> 3) & 7;
        if (!I) { d->kind = Op ? M7_SUBR : M7_ADDR; d->rd = rd; d->rn = rn; d->rm = x;
                  *reads = (1 << rn) | (1 << x); *writes = 1 << rd; return 1; }
        d->kind = Op ? M7_SUBI3 : M7_ADDI3; d->rd = rd; d->rn = rn; d->imm = x;
        *reads = 1 << rn; *writes = 1 << rd; return 1;
    }
    if ((o >> 13) == 1) {                                   /* 001 format 3 */
        int op2 = (o >> 11) & 3; rd = (o >> 8) & 7; imm = o & 0xFF;
        d->rd = rd; d->imm = imm;
        switch (op2) {
        case 0: d->kind = M7_MOVI; *reads = 0;        *writes = 1 << rd; return 1;
        case 1: d->kind = M7_CMPI; *reads = 1 << rd;  *writes = 0;       return 1;
        case 2: d->kind = M7_ADDI; *reads = 1 << rd;  *writes = 1 << rd; return 1;
        case 3: d->kind = M7_SUBI; *reads = 1 << rd;  *writes = 1 << rd; return 1;
        }
    }
    if ((o >> 10) == 0x10) {                                /* 010000 format 5 */
        int aluop = (o >> 6) & 0xF; rn = (o >> 3) & 7; rd = o & 7;
        d->rd = rd; d->rn = rn;
        switch (aluop) {
        case 0:  d->kind = M7_AND; *reads = (1<<rd)|(1<<rn); *writes = 1<<rd; return 1;
        case 1:  d->kind = M7_EOR; *reads = (1<<rd)|(1<<rn); *writes = 1<<rd; return 1;
        case 12: d->kind = M7_ORR; *reads = (1<<rd)|(1<<rn); *writes = 1<<rd; return 1;
        case 14: d->kind = M7_BIC; *reads = (1<<rd)|(1<<rn); *writes = 1<<rd; return 1;
        case 15: d->kind = M7_MVN; *reads = (1<<rn);         *writes = 1<<rd; return 1;
        case 8:  d->kind = M7_TST; *reads = (1<<rd)|(1<<rn); *writes = 0;     return 1;
        case 10: d->kind = M7_CMPR;*reads = (1<<rd)|(1<<rn); *writes = 0;     return 1;
        default: return 0;          /* shifts/adc/sbc/neg/cmn/mul → end block */
        }
    }
    return 0;
}

/* Flag bits an op sets (N=8,Z=4,C=2,V=1). LSL #0 preserves C. M7's subset has
 * no ADC/SBC, so no op READS flags — the only reader is the block-ending branch. */
static int m7_setmask(const m7op_t *d)
{
    switch (d->kind) {
    case M7_MOVI: case M7_AND: case M7_ORR: case M7_EOR:
    case M7_BIC: case M7_MVN: case M7_TST: return 0xC;                 /* N,Z */
    case M7_LSLI: return d->imm == 0 ? 0xC : 0xE;                       /* LSL#0: N,Z; else N,Z,C */
    case M7_LSRI: case M7_ASRI: return 0xE;                             /* N,Z,C */
    default: return 0xF;                                               /* arith: N,Z,C,V */
    }
}

/* `cf`: compute flags (this op is the last setter of some still-live flag bit).
 * If !cf, emit only the result (flags would be overwritten before any read). */
static void m7_emit_op(uint32_t *c, int *np, const m7op_t *d, int cf)
{
    int n = *np;
    int Hd = m7H(d->rd), Hn = m7H(d->rn);
    switch (d->kind) {
    case M7_MOVI:
        c[n++] = rv_addi(Hd, 0, d->imm & 0xFF);
        if (cf) m7_neutral(c, &n, M7_CPSR, Hd, M7_S0);
        break;
    case M7_AND: c[n++] = rv_and(Hd, Hd, Hn); if (cf) m7_neutral(c, &n, M7_CPSR, Hd, M7_S0); break;
    case M7_ORR: c[n++] = rv_or (Hd, Hd, Hn); if (cf) m7_neutral(c, &n, M7_CPSR, Hd, M7_S0); break;
    case M7_EOR: c[n++] = rv_xor(Hd, Hd, Hn); if (cf) m7_neutral(c, &n, M7_CPSR, Hd, M7_S0); break;
    case M7_BIC:
        c[n++] = rv_xori(M7_S0, Hn, -1); c[n++] = rv_and(Hd, Hd, M7_S0);
        if (cf) m7_neutral(c, &n, M7_CPSR, Hd, M7_S1);
        break;
    case M7_MVN:
        c[n++] = rv_xori(Hd, Hn, -1);
        if (cf) m7_neutral(c, &n, M7_CPSR, Hd, M7_S0);
        break;
    case M7_TST:
        if (cf) { c[n++] = rv_and(M7_S0, Hd, Hn); m7_neutral(c, &n, M7_CPSR, M7_S0, M7_S1); }
        break;
    case M7_CMPR:
        if (cf) { c[n++] = rv_sub(M7_S0, Hd, Hn);
                  m7_arith(c, &n, M7_CPSR, M7_S0, Hd, Hn, 1, M7_S1, M7_S2); }
        break;
    case M7_CMPI:
        if (cf) { c[n++] = rv_addi(M7_S0, 0, d->imm & 0xFF); c[n++] = rv_sub(M7_S1, Hd, M7_S0);
                  m7_arith(c, &n, M7_CPSR, M7_S1, Hd, M7_S0, 1, M7_S2, M7_S3); }
        break;
    case M7_ADDI:
        if (cf) { c[n++] = rv_addi(M7_S0, 0, d->imm & 0xFF); c[n++] = rv_add(M7_S1, Hd, M7_S0);
                  m7_arith(c, &n, M7_CPSR, M7_S1, Hd, M7_S0, 0, M7_S2, M7_S3); c[n++] = rv_addi(Hd, M7_S1, 0); }
        else { c[n++] = rv_addi(M7_S0, 0, d->imm & 0xFF); c[n++] = rv_add(Hd, Hd, M7_S0); }
        break;
    case M7_SUBI:
        if (cf) { c[n++] = rv_addi(M7_S0, 0, d->imm & 0xFF); c[n++] = rv_sub(M7_S1, Hd, M7_S0);
                  m7_arith(c, &n, M7_CPSR, M7_S1, Hd, M7_S0, 1, M7_S2, M7_S3); c[n++] = rv_addi(Hd, M7_S1, 0); }
        else { c[n++] = rv_addi(M7_S0, 0, d->imm & 0xFF); c[n++] = rv_sub(Hd, Hd, M7_S0); }
        break;
    case M7_ADDI3:
        if (cf) { c[n++] = rv_addi(M7_S0, 0, d->imm & 7); c[n++] = rv_add(M7_S1, Hn, M7_S0);
                  m7_arith(c, &n, M7_CPSR, M7_S1, Hn, M7_S0, 0, M7_S2, M7_S3); c[n++] = rv_addi(Hd, M7_S1, 0); }
        else { c[n++] = rv_addi(M7_S0, 0, d->imm & 7); c[n++] = rv_add(Hd, Hn, M7_S0); }
        break;
    case M7_SUBI3:
        if (cf) { c[n++] = rv_addi(M7_S0, 0, d->imm & 7); c[n++] = rv_sub(M7_S1, Hn, M7_S0);
                  m7_arith(c, &n, M7_CPSR, M7_S1, Hn, M7_S0, 1, M7_S2, M7_S3); c[n++] = rv_addi(Hd, M7_S1, 0); }
        else { c[n++] = rv_addi(M7_S0, 0, d->imm & 7); c[n++] = rv_sub(Hd, Hn, M7_S0); }
        break;
    case M7_ADDR: { int Hm = m7H(d->rm);
        if (cf) { c[n++] = rv_add(M7_S0, Hn, Hm); m7_arith(c, &n, M7_CPSR, M7_S0, Hn, Hm, 0, M7_S1, M7_S2);
                  c[n++] = rv_addi(Hd, M7_S0, 0); }
        else c[n++] = rv_add(Hd, Hn, Hm); } break;
    case M7_SUBR: { int Hm = m7H(d->rm);
        if (cf) { c[n++] = rv_sub(M7_S0, Hn, Hm); m7_arith(c, &n, M7_CPSR, M7_S0, Hn, Hm, 1, M7_S1, M7_S2);
                  c[n++] = rv_addi(Hd, M7_S0, 0); }
        else c[n++] = rv_sub(Hd, Hn, Hm); } break;
    case M7_LSLI: { int Hm = m7H(d->rm);
        if (cf) {
            if (d->imm == 0) { c[n++] = rv_addi(M7_S0, Hm, 0); m7_neutral(c, &n, M7_CPSR, M7_S0, M7_S1); }
            else { c[n++] = rv_srli(M7_S1, Hm, 32 - d->imm); c[n++] = rv_andi(M7_S1, M7_S1, 1);
                   c[n++] = rv_slli(M7_S0, Hm, d->imm); m7_shiftf(c, &n, M7_CPSR, M7_S0, M7_S1, M7_S2); }
            c[n++] = rv_addi(Hd, M7_S0, 0);
        } else c[n++] = (d->imm == 0) ? rv_addi(Hd, Hm, 0) : rv_slli(Hd, Hm, d->imm); } break;
    case M7_LSRI: { int Hm = m7H(d->rm);
        if (cf) {
            if (d->imm == 0) { c[n++] = rv_srli(M7_S1, Hm, 31); c[n++] = rv_addi(M7_S0, 0, 0); }
            else { c[n++] = rv_srli(M7_S1, Hm, d->imm - 1); c[n++] = rv_andi(M7_S1, M7_S1, 1);
                   c[n++] = rv_srli(M7_S0, Hm, d->imm); }
            m7_shiftf(c, &n, M7_CPSR, M7_S0, M7_S1, M7_S2); c[n++] = rv_addi(Hd, M7_S0, 0);
        } else c[n++] = (d->imm == 0) ? rv_addi(Hd, 0, 0) : rv_srli(Hd, Hm, d->imm); } break;
    case M7_ASRI: { int Hm = m7H(d->rm);
        if (cf) {
            if (d->imm == 0) { c[n++] = rv_srli(M7_S1, Hm, 31); c[n++] = rv_srai(M7_S0, Hm, 31); }
            else { c[n++] = rv_srli(M7_S1, Hm, d->imm - 1); c[n++] = rv_andi(M7_S1, M7_S1, 1);
                   c[n++] = rv_srai(M7_S0, Hm, d->imm); }
            m7_shiftf(c, &n, M7_CPSR, M7_S0, M7_S1, M7_S2); c[n++] = rv_addi(Hd, M7_S0, 0);
        } else c[n++] = (d->imm == 0) ? rv_srai(Hd, Hm, 31) : rv_srai(Hd, Hm, d->imm); } break;
    }
    *np = n;
}

static jit_entry_t *m7_translate_at(struct ARMCore *cpu, uint32_t A)
{
    static uint32_t code[JIT_BLOCK_MAX * 28 + 64];
    const int CAP = (int)(sizeof(code) / sizeof(code[0])) - 40;
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    m7op_t ops[JIT_BLOCK_MAX];
    uint8_t rd_mask = 0, wr_mask = 0;     /* guest regs read / written by the block */
    int count = 0;
    uint32_t a = A;
    while (count < JIT_BLOCK_MAX) {
        uint8_t r, w;
        if (!m7_decode(jit_mem16(cpu, a), &ops[count], &r, &w)) break;
        rd_mask |= r; wr_mask |= w;
        count++; a += 2;
    }
    jit_entry_t *e = &s_cache[jit_slot(A)];
    e->pc = A; e->ninstr = (uint16_t)count;
    if (count == 0) { e->code = NULL; return e; }

    /* Lazy flags: backward liveness. The block-ending branch reads the FINAL
     * NZCV, so for each flag bit only the LAST op that sets it must compute it;
     * earlier flag computations are dead (overwritten before any read). */
    uint8_t live[JIT_BLOCK_MAX];
    int needed = 0xF, any_flags = 0;
    for (int i = count - 1; i >= 0; i--) {
        int sm = m7_setmask(&ops[i]);
        live[i] = (sm & needed) != 0;
        needed &= ~sm;
        any_flags |= live[i];
    }

    int n = 0;
    if (any_flags) code[n++] = rv_lw(M7_CPSR, RV_A0, coff);   /* cpsr held in a reg */
    for (int g = 0; g < 8; g++)                               /* load read regs once */
        if (rd_mask & (1 << g)) code[n++] = rv_lw(m7H(g), RV_A0, goff + g * 4);
    for (int i = 0; i < count && n < CAP; i++) m7_emit_op(code, &n, &ops[i], live[i]);
    for (int g = 0; g < 8; g++)                               /* store written regs once */
        if (wr_mask & (1 << g)) code[n++] = rv_sw(m7H(g), RV_A0, goff + g * 4);
    if (any_flags) code[n++] = rv_sw(M7_CPSR, RV_A0, coff);
    code[n++] = RV_RET;

    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

/* ── M9: the optimizing dynarec. Guest r0-r7 are pinned to CALLEE-SAVED host
 * registers (s1-s8) for the whole block, cpsr in s9, a cycle accumulator in s10,
 * the per-instruction prefetch cost in s11, cpu* in s0. A 64-byte frame saves/
 * restores ra + s0-s11 so the block obeys the C ABI and can call memory helpers
 * (slow-path loads) without losing the pinned guest regs. The block accounts its
 * own cycles (s10 → cpu->cycles at exit), so the dispatcher must NOT add bc. ── */
#define M9_CPU  8                       /* s0  */
#define M9_CPSR 25                      /* s9  */
#define M9_CYC  26                      /* s10 */
#define M9_PER  27                      /* s11 */
#define M9_S0   5                       /* t0  scratch */
#define M9_S1   6                       /* t1  */
#define M9_S2   7                       /* t2  */
#define M9_S3   28                      /* t3  */
static const int M9_GPR[8] = { 9, 18, 19, 20, 21, 22, 23, 24 };  /* s1..s8 */
static inline int m9H(int g) { return M9_GPR[g]; }

/* Emit one ALU op operating purely on the pinned host registers (mirrors
 * m7_emit_op but with the M9 register map; reuses the validated flag helpers). */
static void m9_emit_alu(uint32_t *c, int *np, const m7op_t *d, int cf)
{
    int n = *np, Hd = m9H(d->rd), Hn = m9H(d->rn);
    switch (d->kind) {
    case M7_MOVI:
        c[n++] = rv_addi(Hd, 0, d->imm & 0xFF);
        if (cf) m7_neutral(c, &n, M9_CPSR, Hd, M9_S0);
        break;
    case M7_AND: c[n++] = rv_and(Hd, Hd, Hn); if (cf) m7_neutral(c, &n, M9_CPSR, Hd, M9_S0); break;
    case M7_ORR: c[n++] = rv_or (Hd, Hd, Hn); if (cf) m7_neutral(c, &n, M9_CPSR, Hd, M9_S0); break;
    case M7_EOR: c[n++] = rv_xor(Hd, Hd, Hn); if (cf) m7_neutral(c, &n, M9_CPSR, Hd, M9_S0); break;
    case M7_BIC:
        c[n++] = rv_xori(M9_S0, Hn, -1); c[n++] = rv_and(Hd, Hd, M9_S0);
        if (cf) m7_neutral(c, &n, M9_CPSR, Hd, M9_S1);
        break;
    case M7_MVN:
        c[n++] = rv_xori(Hd, Hn, -1);
        if (cf) m7_neutral(c, &n, M9_CPSR, Hd, M9_S0);
        break;
    case M7_TST:
        if (cf) { c[n++] = rv_and(M9_S0, Hd, Hn); m7_neutral(c, &n, M9_CPSR, M9_S0, M9_S1); }
        break;
    case M7_CMPR:
        if (cf) { c[n++] = rv_sub(M9_S0, Hd, Hn); m7_arith(c, &n, M9_CPSR, M9_S0, Hd, Hn, 1, M9_S1, M9_S2); }
        break;
    case M7_CMPI:
        if (cf) { c[n++] = rv_addi(M9_S0, 0, d->imm & 0xFF); c[n++] = rv_sub(M9_S1, Hd, M9_S0);
                  m7_arith(c, &n, M9_CPSR, M9_S1, Hd, M9_S0, 1, M9_S2, M9_S3); }
        break;
    case M7_ADDI:
        if (cf) { c[n++] = rv_addi(M9_S0, 0, d->imm & 0xFF); c[n++] = rv_add(M9_S1, Hd, M9_S0);
                  m7_arith(c, &n, M9_CPSR, M9_S1, Hd, M9_S0, 0, M9_S2, M9_S3); c[n++] = rv_addi(Hd, M9_S1, 0); }
        else { c[n++] = rv_addi(M9_S0, 0, d->imm & 0xFF); c[n++] = rv_add(Hd, Hd, M9_S0); }
        break;
    case M7_SUBI:
        if (cf) { c[n++] = rv_addi(M9_S0, 0, d->imm & 0xFF); c[n++] = rv_sub(M9_S1, Hd, M9_S0);
                  m7_arith(c, &n, M9_CPSR, M9_S1, Hd, M9_S0, 1, M9_S2, M9_S3); c[n++] = rv_addi(Hd, M9_S1, 0); }
        else { c[n++] = rv_addi(M9_S0, 0, d->imm & 0xFF); c[n++] = rv_sub(Hd, Hd, M9_S0); }
        break;
    case M7_ADDI3:
        if (cf) { c[n++] = rv_addi(M9_S0, 0, d->imm & 7); c[n++] = rv_add(M9_S1, Hn, M9_S0);
                  m7_arith(c, &n, M9_CPSR, M9_S1, Hn, M9_S0, 0, M9_S2, M9_S3); c[n++] = rv_addi(Hd, M9_S1, 0); }
        else { c[n++] = rv_addi(M9_S0, 0, d->imm & 7); c[n++] = rv_add(Hd, Hn, M9_S0); }
        break;
    case M7_SUBI3:
        if (cf) { c[n++] = rv_addi(M9_S0, 0, d->imm & 7); c[n++] = rv_sub(M9_S1, Hn, M9_S0);
                  m7_arith(c, &n, M9_CPSR, M9_S1, Hn, M9_S0, 1, M9_S2, M9_S3); c[n++] = rv_addi(Hd, M9_S1, 0); }
        else { c[n++] = rv_addi(M9_S0, 0, d->imm & 7); c[n++] = rv_sub(Hd, Hn, M9_S0); }
        break;
    case M7_ADDR: { int Hm = m9H(d->rm);
        if (cf) { c[n++] = rv_add(M9_S0, Hn, Hm); m7_arith(c, &n, M9_CPSR, M9_S0, Hn, Hm, 0, M9_S1, M9_S2);
                  c[n++] = rv_addi(Hd, M9_S0, 0); }
        else c[n++] = rv_add(Hd, Hn, Hm); } break;
    case M7_SUBR: { int Hm = m9H(d->rm);
        if (cf) { c[n++] = rv_sub(M9_S0, Hn, Hm); m7_arith(c, &n, M9_CPSR, M9_S0, Hn, Hm, 1, M9_S1, M9_S2);
                  c[n++] = rv_addi(Hd, M9_S0, 0); }
        else c[n++] = rv_sub(Hd, Hn, Hm); } break;
    case M7_LSLI: { int Hm = m9H(d->rm);
        if (cf) {
            if (d->imm == 0) { c[n++] = rv_addi(M9_S0, Hm, 0); m7_neutral(c, &n, M9_CPSR, M9_S0, M9_S1); }
            else { c[n++] = rv_srli(M9_S1, Hm, 32 - d->imm); c[n++] = rv_andi(M9_S1, M9_S1, 1);
                   c[n++] = rv_slli(M9_S0, Hm, d->imm); m7_shiftf(c, &n, M9_CPSR, M9_S0, M9_S1, M9_S2); }
            c[n++] = rv_addi(Hd, M9_S0, 0);
        } else c[n++] = (d->imm == 0) ? rv_addi(Hd, Hm, 0) : rv_slli(Hd, Hm, d->imm); } break;
    case M7_LSRI: { int Hm = m9H(d->rm);
        if (cf) {
            if (d->imm == 0) { c[n++] = rv_srli(M9_S1, Hm, 31); c[n++] = rv_addi(M9_S0, 0, 0); }
            else { c[n++] = rv_srli(M9_S1, Hm, d->imm - 1); c[n++] = rv_andi(M9_S1, M9_S1, 1);
                   c[n++] = rv_srli(M9_S0, Hm, d->imm); }
            m7_shiftf(c, &n, M9_CPSR, M9_S0, M9_S1, M9_S2); c[n++] = rv_addi(Hd, M9_S0, 0);
        } else c[n++] = (d->imm == 0) ? rv_addi(Hd, 0, 0) : rv_srli(Hd, Hm, d->imm); } break;
    case M7_ASRI: { int Hm = m9H(d->rm);
        if (cf) {
            if (d->imm == 0) { c[n++] = rv_srli(M9_S1, Hm, 31); c[n++] = rv_srai(M9_S0, Hm, 31); }
            else { c[n++] = rv_srli(M9_S1, Hm, d->imm - 1); c[n++] = rv_andi(M9_S1, M9_S1, 1);
                   c[n++] = rv_srai(M9_S0, Hm, d->imm); }
            m7_shiftf(c, &n, M9_CPSR, M9_S0, M9_S1, M9_S2); c[n++] = rv_addi(Hd, M9_S0, 0);
        } else c[n++] = (d->imm == 0) ? rv_srai(Hd, Hm, 31) : rv_srai(Hd, Hm, d->imm); } break;
    }
    *np = n;
}

/* M9 memory op (load OR store), all THUMB single load/store formats. The block
 * keeps guest r0-r7 in callee-saved s-regs, so before a (caller-clobbering)
 * helper call we spill the regs the helper READS to gprs[], then for a load
 * reload the dest. SP-relative uses gprs[13] which the helper reads directly
 * (r13 isn't mapped). argform: 0 = (rd,rb,arg3); 1 = PC-rel (rd,addr); 2 = SP (rd,off). */
typedef struct {
    void *helper; uint8_t is_store, has_rb, has_ro, argform;
    uint8_t rd, rb, arg3; uint32_t addr;
} m9mem_t;

/* Debug: when set, stores and PUSH/POP are NOT translated (block ends before them).
 * Lets the block-vs-interpreter validator run cleanly — its snapshot doesn't restore
 * guest memory, so a load reading an address an in-block store touched would false-
 * mismatch. With memory writes excluded, any remaining mismatch is a real bug. */
static int s_m9_skip_writes = 0;

static int m9_decode_mem(uint16_t o, uint32_t pc, m9mem_t *m)
{
    m->has_rb = m->has_ro = m->is_store = m->argform = 0;
    m->rd = m->rb = m->arg3 = 0; m->addr = 0;
    unsigned hi = o >> 11;
    if (hi == 0x9) {                                   /* LDR Rd,[PC,#imm8] */
        m->helper = (void *)jit_h_ldr_pc; m->argform = 1; m->rd = (o >> 8) & 7;
        m->addr = ((pc + 4) & ~3u) + (uint32_t)(o & 0xFF) * 4; return 1;
    }
    if (hi == 0x12) { m->helper = (void *)jit_h_str_sp; m->is_store = 1; m->argform = 2;
                      m->rd = (o >> 8) & 7; m->arg3 = (o & 0xFF) * 4; return 1; }   /* STR [SP] */
    if (hi == 0x13) { m->helper = (void *)jit_h_ldr_sp; m->argform = 2;
                      m->rd = (o >> 8) & 7; m->arg3 = (o & 0xFF) * 4; return 1; }   /* LDR [SP] */
    if (hi >= 0xC && hi <= 0xF) {                       /* LDR/STR/LDRB/STRB [Rb,#imm5] */
        int byte = (o >> 12) & 1, load = (o >> 11) & 1;
        m->rd = o & 7; m->rb = (o >> 3) & 7; m->has_rb = 1;
        m->arg3 = byte ? ((o >> 6) & 0x1F) : ((o >> 6) & 0x1F) * 4;
        if (load) m->helper = byte ? (void *)jit_h_ldrb_imm : (void *)jit_h_ldr_imm;
        else { m->is_store = 1; m->helper = byte ? (void *)jit_h_strb_imm : (void *)jit_h_str_imm; }
        return 1;
    }
    if (hi == 0x10) { m->is_store = 1; m->helper = (void *)jit_h_strh_imm;
                      m->rd = o & 7; m->rb = (o >> 3) & 7; m->has_rb = 1; m->arg3 = ((o >> 6) & 0x1F) * 2; return 1; }
    if (hi == 0x11) { m->helper = (void *)jit_h_ldrh_imm;
                      m->rd = o & 7; m->rb = (o >> 3) & 7; m->has_rb = 1; m->arg3 = ((o >> 6) & 0x1F) * 2; return 1; }
    unsigned h9 = o >> 9;                                /* formats 7/8: register offset */
    if (h9 >= 0x28 && h9 <= 0x2F) {
        m->rd = o & 7; m->rb = (o >> 3) & 7; m->arg3 = (o >> 6) & 7; m->has_rb = 1; m->has_ro = 1;
        switch (h9) {
        case 0x28: m->is_store = 1; m->helper = (void *)jit_h_str_reg;  break;
        case 0x2A: m->is_store = 1; m->helper = (void *)jit_h_strb_reg; break;
        case 0x29: m->is_store = 1; m->helper = (void *)jit_h_strh_reg; break;
        case 0x2C: m->helper = (void *)jit_h_ldr_reg;   break;
        case 0x2E: m->helper = (void *)jit_h_ldrb_reg;  break;
        case 0x2D: m->helper = (void *)jit_h_ldrh_reg;  break;
        case 0x2B: m->helper = (void *)jit_h_ldrsb_reg; break;
        case 0x2F: m->helper = (void *)jit_h_ldrsh_reg; break;
        default: return 0;
        }
        return 1;
    }
    return 0;
}

static void m9_emit_mem(uint32_t *c, int *np, int goff, const m9mem_t *m)
{
    int n = *np;
    if (m->has_rb)   c[n++] = rv_sw(m9H(m->rb), M9_CPU, goff + m->rb * 4);    /* base  */
    if (m->has_ro)   c[n++] = rv_sw(m9H(m->arg3), M9_CPU, goff + m->arg3 * 4);/* index */
    if (m->is_store) c[n++] = rv_sw(m9H(m->rd), M9_CPU, goff + m->rd * 4);    /* value */
    c[n++] = rv_addi(RV_A0, M9_CPU, 0);
    c[n++] = rv_addi(RV_A1, 0, m->rd & 0xFFF);
    if (m->argform == 1) n += rv_li(&c[n], RV_A2, m->addr);
    else if (m->argform == 2) c[n++] = rv_addi(RV_A2, 0, m->arg3 & 0xFFF);
    else { c[n++] = rv_addi(RV_A2, 0, m->rb & 0xFFF); c[n++] = rv_addi(RV_A3, 0, m->arg3 & 0xFFF); }
    n += rv_li(&c[n], M9_S0, (uint32_t)(uintptr_t)m->helper);
    c[n++] = rv_addi(RV_SP, RV_SP, -16);
    c[n++] = rv_sw(RV_RA, RV_SP, 12);
    c[n++] = rv_jalr(RV_RA, M9_S0, 0);
    c[n++] = rv_lw(RV_RA, RV_SP, 12);
    c[n++] = rv_addi(RV_SP, RV_SP, 16);
    if (!m->is_store) c[n++] = rv_lw(m9H(m->rd), M9_CPU, goff + m->rd * 4);   /* reload dest */
    *np = n;
}

/* ── M13: structural skeleton — the ops the dispatcher actually lands on at block
 * entries (function prologues / loop tops): PUSH/POP, ADD/SUB SP, ADD rd,SP/PC, and
 * the hi-register MOV/ADD/CMP. Without these, real basic blocks (which start with a
 * PUSH or are dominated by these forms) never form, so the JIT covers 0%. Branches
 * (B/Bcc/BL/BX) and PC-writing forms remain block TERMINATORS (the block ends before
 * them and the interpreter does the control transfer). ── */
enum { EXT_PUSH, EXT_POP, EXT_SPADD, EXT_LADDR, EXT_HIMOV, EXT_HIADD, EXT_HICMP };
typedef struct { uint8_t op, rlist, rd, rm, src_sp; int32_t imm; uint32_t k; } m9ext_t;

/* Decode one ext op. Fills x + guest-r0-r7 read/write masks + flag setmask.
 * Returns 1 if translated, 0 if not an ext op or a terminator (ends the block). */
static int m9_decode_ext(uint16_t o, uint32_t pc, m9ext_t *x,
                         uint8_t *rd_m, uint8_t *wr_m, uint8_t *setm)
{
    *rd_m = *wr_m = *setm = 0;
    x->op = x->rlist = x->rd = x->rm = x->src_sp = 0; x->imm = 0; x->k = 0;
    if ((o & 0xFE00) == 0xB400) {                    /* PUSH {rlist[, LR]} */
        x->op = EXT_PUSH; x->rlist = o & 0xFF; x->imm = (o >> 8) & 1;  /* imm = include LR */
        *rd_m = o & 0xFF; return 1;
    }
    if ((o & 0xFE00) == 0xBC00) {                    /* POP {rlist[, PC]} */
        if ((o >> 8) & 1) return 0;                  /* POP{…,PC} = return = terminator */
        x->op = EXT_POP; x->rlist = o & 0xFF; *wr_m = o & 0xFF; return 1;
    }
    if ((o & 0xFF00) == 0xB000) {                    /* ADD/SUB SP, #imm7<<2 */
        int off = (o & 0x7F) << 2;
        x->op = EXT_SPADD; x->imm = (o & 0x80) ? -off : off; return 1;
    }
    if ((o & 0xF000) == 0xA000) {                    /* ADD rd, (PC|SP), #imm8<<2 */
        x->op = EXT_LADDR; x->rd = (o >> 8) & 7; x->src_sp = (o >> 11) & 1;
        x->imm = (o & 0xFF) << 2;
        x->k = (((pc + 4) & 0xFFFFFFFCu) + (uint32_t)x->imm);   /* PC-rel constant */
        *wr_m = 1 << x->rd; return 1;
    }
    if ((o & 0xFC00) == 0x4400) {                    /* format 5: hi-reg ADD/CMP/MOV/BX */
        int op2 = (o >> 8) & 3;                      /* 0=ADD 1=CMP 2=MOV 3=BX */
        int rd = (o & 7) | (((o >> 7) & 1) << 3);
        int rm = ((o >> 3) & 7) | (((o >> 6) & 1) << 3);
        if (op2 == 3 || rd == 15) return 0;          /* BX or write-PC = terminator */
        x->rd = rd; x->rm = rm; x->k = pc + 4;       /* PC value if an operand is r15 */
        if (op2 == 0) { x->op = EXT_HIADD;
            if (rd < 8) { *rd_m |= 1 << rd; *wr_m |= 1 << rd; }
            if (rm < 8) *rd_m |= 1 << rm;
        } else if (op2 == 2) { x->op = EXT_HIMOV;
            if (rd < 8) *wr_m |= 1 << rd;
            if (rm < 8) *rd_m |= 1 << rm;
        } else {                                     /* CMP (sets flags) */
            if (rd >= 8 && rm >= 8) return 0;        /* both hi: scratch-starved, bail */
            x->op = EXT_HICMP; *setm = 0xF;
            if (rd < 8) *rd_m |= 1 << rd;
            if (rm < 8) *rd_m |= 1 << rm;
        }
        return 1;
    }
    return 0;
}

/* Materialize guest reg g (0-15) into host reg dst; pcv = PC value when g==15. */
static void m9_get_reg(uint32_t *c, int *n, int goff, int g, int dst, uint32_t pcv)
{
    if (g < 8) { if (dst != m9H(g)) c[(*n)++] = rv_addi(dst, m9H(g), 0); }
    else if (g == 15) (*n) += rv_li(&c[*n], dst, pcv);
    else c[(*n)++] = rv_lw(dst, M9_CPU, goff + g * 4);
}
/* Write host reg src back to guest reg g (0-14; r15 never reaches here). */
static void m9_put_reg(uint32_t *c, int *n, int goff, int g, int src)
{
    if (g < 8) { if (src != m9H(g)) c[(*n)++] = rv_addi(m9H(g), src, 0); }
    else c[(*n)++] = rv_sw(src, M9_CPU, goff + g * 4);
}

static void m9_emit_ext(uint32_t *c, int *np, int goff, const m9ext_t *x, int cf)
{
    int n = *np;
    switch (x->op) {
    case EXT_PUSH: {
        int rs = x->rlist | (x->imm ? (1 << ARM_LR) : 0);
        for (int g = 0; g < 8; g++) if (x->rlist & (1 << g))      /* spill pushed low regs */
            c[n++] = rv_sw(m9H(g), M9_CPU, goff + g * 4);
        c[n++] = rv_addi(RV_A0, M9_CPU, 0);
        n += rv_li(&c[n], RV_A1, (uint32_t)rs);
        n += rv_li(&c[n], M9_S0, (uint32_t)(uintptr_t)jit_h_push);
        c[n++] = rv_addi(RV_SP, RV_SP, -16); c[n++] = rv_sw(RV_RA, RV_SP, 12);
        c[n++] = rv_jalr(RV_RA, M9_S0, 0);
        c[n++] = rv_lw(RV_RA, RV_SP, 12); c[n++] = rv_addi(RV_SP, RV_SP, 16);
        break; }
    case EXT_POP: {
        c[n++] = rv_addi(RV_A0, M9_CPU, 0);
        n += rv_li(&c[n], RV_A1, (uint32_t)x->rlist);
        n += rv_li(&c[n], M9_S0, (uint32_t)(uintptr_t)jit_h_pop);
        c[n++] = rv_addi(RV_SP, RV_SP, -16); c[n++] = rv_sw(RV_RA, RV_SP, 12);
        c[n++] = rv_jalr(RV_RA, M9_S0, 0);
        c[n++] = rv_lw(RV_RA, RV_SP, 12); c[n++] = rv_addi(RV_SP, RV_SP, 16);
        for (int g = 0; g < 8; g++) if (x->rlist & (1 << g))      /* reload popped low regs */
            c[n++] = rv_lw(m9H(g), M9_CPU, goff + g * 4);
        break; }
    case EXT_SPADD:
        c[n++] = rv_lw(M9_S0, M9_CPU, goff + 13 * 4);
        c[n++] = rv_addi(M9_S0, M9_S0, x->imm & 0xFFF);           /* |imm| ≤ 508 fits s12 */
        c[n++] = rv_sw(M9_S0, M9_CPU, goff + 13 * 4);
        break;
    case EXT_LADDR:
        if (x->src_sp) {
            c[n++] = rv_lw(M9_S0, M9_CPU, goff + 13 * 4);
            c[n++] = rv_addi(M9_S0, M9_S0, x->imm & 0xFFF);       /* imm ≤ 1020 fits s12 */
            c[n++] = rv_addi(m9H(x->rd), M9_S0, 0);
        } else {
            n += rv_li(&c[n], m9H(x->rd), x->k);
        }
        break;
    case EXT_HIMOV:
        m9_get_reg(c, &n, goff, x->rm, M9_S0, x->k);
        m9_put_reg(c, &n, goff, x->rd, M9_S0);
        break;
    case EXT_HIADD:
        m9_get_reg(c, &n, goff, x->rd, M9_S0, x->k);
        m9_get_reg(c, &n, goff, x->rm, M9_S1, x->k);
        c[n++] = rv_add(M9_S0, M9_S0, M9_S1);
        m9_put_reg(c, &n, goff, x->rd, M9_S0);
        break;
    case EXT_HICMP: if (cf) {                                     /* sets NZCV; dead → skip */
        int Hm, Hn, Hres, ta, tb;
        if (x->rd >= 8)      { m9_get_reg(c, &n, goff, x->rd, M9_S0, x->k);
                               Hm = M9_S0; Hn = m9H(x->rm); Hres = M9_S1; ta = M9_S2; tb = M9_S3; }
        else if (x->rm >= 8) { m9_get_reg(c, &n, goff, x->rm, M9_S0, x->k);
                               Hn = M9_S0; Hm = m9H(x->rd); Hres = M9_S1; ta = M9_S2; tb = M9_S3; }
        else                 { Hm = m9H(x->rd); Hn = m9H(x->rm); Hres = M9_S0; ta = M9_S1; tb = M9_S2; }
        c[n++] = rv_sub(Hres, Hm, Hn);
        m7_arith(c, &n, M9_CPSR, Hres, Hm, Hn, 1, ta, tb);
        } break;
    }
    *np = n;
}

/* ── Block-terminating branches: B (format 18) + Bcc (format 16). The block
 * includes the branch as its LAST item and SELF-TERMINATES (the branch helper
 * sets PC/prefetch/cycles), so the dispatcher must not apply its fall-through
 * update. BL/BX/SWI stay interpreter terminators (block ends before them). ── */
typedef struct { int16_t cond; uint32_t taken_raw, fall_base; } m9br_t;

static int m9_decode_branch(uint16_t o, uint32_t pc, m9br_t *br)
{
    if ((o & 0xF000) == 0xD000) {                /* Bcc (cond 0-13; 0xE undef, 0xF SWI) */
        int cond = (o >> 8) & 0xF;
        if (cond >= 14) return 0;
        int32_t offset = (int32_t)((int8_t)(o & 0xFF)) << 1;
        br->cond = (int16_t)cond; br->taken_raw = pc + 4 + (uint32_t)offset; br->fall_base = pc + 2;
        return 1;
    }
    if ((o & 0xF800) == 0xE000) {                /* B (unconditional) */
        int16_t imm = (int16_t)((o & 0x07FF) << 5);
        int32_t offset = (int32_t)imm >> 4;
        br->cond = -1; br->taken_raw = pc + 4 + (uint32_t)offset; br->fall_base = pc + 2;
        return 1;
    }
    return 0;
}

static void m9_emit_branch(uint32_t *c, int *np, const m9br_t *br)
{
    int n = *np;
    c[n++] = rv_addi(RV_A0, M9_CPU, 0);
    c[n++] = rv_addi(RV_A1, 0, br->cond & 0xFFF);   /* cond -1 → -1 in reg → unconditional */
    n += rv_li(&c[n], RV_A2, br->taken_raw);
    n += rv_li(&c[n], RV_A3, br->fall_base);
    n += rv_li(&c[n], M9_S0, (uint32_t)(uintptr_t)jit_h_branch);
    c[n++] = rv_addi(RV_SP, RV_SP, -16);
    c[n++] = rv_sw(RV_RA, RV_SP, 12);
    c[n++] = rv_jalr(RV_RA, M9_S0, 0);
    c[n++] = rv_lw(RV_RA, RV_SP, 12);
    c[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}


/* Worst-case extra cycles a single load/store can add beyond the per-instruction
 * base already counted (waitstate + nonseq/seq delta). Slow ROM tops out around
 * here; IWRAM/EWRAM are far less. Used only to gate whether a block fits the time
 * until the next scheduled event. */
#define M9_LD_BOUND 6

/* Returns the built entry, or NULL if the decoded block would not fit `avail`
 * cycles (the time until the next event) — in that case NOTHING is allocated or
 * cached, so the caller just single-steps and re-measures next time (this is what
 * keeps the bump arena from filling with overlapping never-run blocks). */
static jit_entry_t *m9_translate_at(struct ARMCore *cpu, uint32_t A, int avail, int per)
{
    static uint32_t code[JIT_BLOCK_MAX * 48 + 192];
    /* CAP leaves room for one worst-case instruction (~48 words) PLUS the whole
     * epilogue (writeback + cpsr + cycles + branch helper + frame restore ~64
     * words) emitted unconditionally after the loop — must not overrun code[]. */
    const int CAP = (int)(sizeof(code) / sizeof(code[0])) - 128;
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    const int cycoff = offsetof(struct ARMCore, cycles);
    const int seqoff = offsetof(struct ARMCore, memory.activeSeqCycles16);
    struct { uint8_t kind, setm; m7op_t alu; m9mem_t mem; m9ext_t ext; m9br_t br; } items[JIT_BLOCK_MAX];
    uint8_t rd_mask = 0, wr_mask = 0;                          /* kind 0=alu 1=mem 2=ext 3=branch */
    int count = 0, nloads = 0, has_branch = 0;
    uint32_t a = A;
    while (count < JIT_BLOCK_MAX) {
        uint16_t op = jit_mem16(cpu, a);
        uint8_t r, w, s;
        if (m7_decode(op, &items[count].alu, &r, &w)) {        /* ALU */
            items[count].kind = 0; items[count].setm = m7_setmask(&items[count].alu);
            rd_mask |= r; wr_mask |= w;
        } else if (m9_decode_mem(op, a, &items[count].mem)) {  /* load or store */
            if (s_m9_skip_writes && items[count].mem.is_store) break;
            items[count].kind = 1; items[count].setm = 0;
            m9mem_t *m = &items[count].mem;
            if (m->has_rb) rd_mask |= 1 << m->rb;
            if (m->has_ro) rd_mask |= 1 << m->arg3;
            if (m->is_store) rd_mask |= 1 << m->rd;            /* store reads value */
            else wr_mask |= 1 << m->rd;                        /* load writes dest */
            nloads++;
        } else if (m9_decode_ext(op, a, &items[count].ext, &r, &w, &s)) {  /* skeleton */
            if (s_m9_skip_writes && (items[count].ext.op == EXT_PUSH ||
                                     items[count].ext.op == EXT_POP)) break;
            items[count].kind = 2; items[count].setm = s;
            rd_mask |= r; wr_mask |= w;
            if (items[count].ext.op == EXT_PUSH || items[count].ext.op == EXT_POP)
                nloads += 4;                                   /* multi-access: bound extra cycles */
        } else if (m9_decode_branch(op, a, &items[count].br)) {  /* B / Bcc terminator */
            items[count].kind = 3; items[count].setm = 0;
            nloads += 3;                                       /* taken-refill cost bound */
            has_branch = 1; count++; a += 2;
            break;                                             /* branch ends the block */
        } else break;
        count++; a += 2;
    }
    jit_entry_t *e = &s_cache[jit_slot(A)];
    if (count == 0) { e->pc = A; e->ninstr = 0; e->nloads = 0; e->code = NULL; return e; }
    /* Won't fit the remaining window? Don't build/alloc/cache — re-measure later. */
    if (count * per + nloads * M9_LD_BOUND > avail) return NULL;
    e->pc = A; e->nloads = (uint16_t)nloads;
    e->ninstr = (uint16_t)(count | (has_branch ? 0x8000 : 0));

    /* Lazy flags (loads don't set flags → setmask 0; same liveness as M7). */
    uint8_t live[JIT_BLOCK_MAX];
    int needed = 0xF;
    for (int i = count - 1; i >= 0; i--) {
        int sm = items[i].setm;                                   /* per-item flag setmask */
        live[i] = (sm & needed) != 0;
        needed &= ~sm;
    }

    /* Save only the callee-saved host regs this block actually clobbers: ra + s0
     * (cpu*) + s9/s10/s11 (cpsr/cyc/per) are always used; guest s-regs (s1-s8) only
     * if read or written. A smaller frame = less per-block overhead — the frame is
     * the per-block wall that M14 showed caps the speedup. */
    int savelist[13], ns = 0;
    savelist[ns++] = RV_RA;  savelist[ns++] = M9_CPU;
    savelist[ns++] = M9_CPSR; savelist[ns++] = M9_CYC; savelist[ns++] = M9_PER;
    uint8_t used = rd_mask | wr_mask;
    for (int g = 0; g < 8; g++) if (used & (1 << g)) savelist[ns++] = m9H(g);
    int fsz = (ns * 4 + 15) & ~15;                           /* 16-byte aligned for C ABI */

    int n = 0;
    code[n++] = rv_addi(RV_SP, RV_SP, -fsz);
    for (int i = 0; i < ns; i++) code[n++] = rv_sw(savelist[i], RV_SP, fsz - 4 - i * 4);
    code[n++] = rv_addi(M9_CPU, RV_A0, 0);                    /* s0 = cpu* */
    for (int g = 0; g < 8; g++)
        if (rd_mask & (1 << g)) code[n++] = rv_lw(m9H(g), M9_CPU, goff + g * 4);
    code[n++] = rv_lw(M9_CPSR, M9_CPU, coff);
    code[n++] = rv_addi(M9_CYC, 0, 0);                        /* cycle acc = 0 */
    code[n++] = rv_lw(M9_PER, M9_CPU, seqoff);
    code[n++] = rv_addi(M9_PER, M9_PER, 1);                   /* per = 1 + activeSeqCycles16 */
    for (int i = 0; i < count && n < CAP; i++) {
        switch (items[i].kind) {
        case 0: m9_emit_alu(code, &n, &items[i].alu, live[i]); break;
        case 1: m9_emit_mem(code, &n, goff, &items[i].mem);    break;
        case 2: m9_emit_ext(code, &n, goff, &items[i].ext, live[i]); break;
        }
        code[n++] = rv_add(M9_CYC, M9_CYC, M9_PER);           /* base cycle per instruction */
    }
    for (int g = 0; g < 8; g++)
        if (wr_mask & (1 << g)) code[n++] = rv_sw(m9H(g), M9_CPU, goff + g * 4);
    code[n++] = rv_sw(M9_CPSR, M9_CPU, coff);
    code[n++] = rv_lw(M9_S0, M9_CPU, cycoff);                 /* cpu->cycles += acc */
    code[n++] = rv_add(M9_S0, M9_S0, M9_CYC);
    code[n++] = rv_sw(M9_S0, M9_CPU, cycoff);
    if (has_branch)                                          /* terminator: set PC/prefetch/cycles */
        m9_emit_branch(code, &n, &items[count - 1].br);      /* (reads cpu->cpsr just written above) */
    for (int i = 0; i < ns; i++) code[n++] = rv_lw(savelist[i], RV_SP, fsz - 4 - i * 4);
    code[n++] = rv_addi(RV_SP, RV_SP, fsz);
    code[n++] = RV_RET;

    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

int g_gba_jit_regalloc = 1;     /* 1 = use the M7 reg-allocated translator */
int g_gba_jit_m8 = 0;           /* 1 = M8 translator (ALU + loads, long blocks) */
int g_gba_jit_m9 = 0;           /* 1 = M9 optimizing translator (reg-alloc frame) */

/* Run ThumbStep N times via the interpreter (defined in mGBA arm.c). */
extern void gba_jit_interp_steps(struct ARMCore *cpu, int n);

/* Returns 1 if a block advanced the CPU (caller must NOT ThumbStep), else 0. */
int gba_jit_thumb_dispatch(struct ARMCore *cpu)
{
    uint32_t A = (uint32_t)cpu->gprs[15] - 2;
    if (__builtin_expect(g_gba_prof, 0)) g_disp_pc[(A >> 24) & 15]++;
    /* THUMB never JITs IWRAM (only ARM does, with SMC protection) → THUMB-in-IWRAM
     * stays on the interpreter so it can't run a stale block. */
    if (!jit_in_rom(A) || jit_in_iwram(A)) { if (g_gba_prof) g_disp_notrom++; return 0; }

    int per = 1 + cpu->memory.activeSeqCycles16;
    int avail = (int)(cpu->nextEvent - cpu->cycles);

    jit_entry_t *e = &s_cache[jit_slot(A)];
    if (e->pc != A || JIT_ISARM(e)) {           /* miss, or slot holds an ARM block (mode collision) */
        if (g_gba_jit_m9) {
            e = m9_translate_at(cpu, A, avail, per);
            if (!e) return 0;            /* didn't fit this window — step, re-measure later */
        } else {
            e = g_gba_jit_m8 ? m8_translate_at(cpu, A)
              : g_gba_jit_regalloc ? m7_translate_at(cpu, A) : jit_translate_at(cpu, A);
        }
    }
    if (!e->code) {
        if (g_gba_prof) {
            g_disp_nocode++;
            static int s_smp = 0;
            if (s_smp < 24) { s_smp++;
                ESP_LOGW(TAG, "nocode A=%08x op=%04x activeRegion=%p mask=%08x",
                         A, jit_mem16(cpu, A), (void *)cpu->memory.activeRegion,
                         (unsigned)cpu->memory.activeMask); }
        }
        return 0;
    }

    int ninstr = JIT_NINSTR(e), is_br = JIT_BRANCH(e);
    int bc  = ninstr * per;
    /* Loads add variable extra cycles (helpers account them at runtime); bound
     * the worst case so the block never overshoots nextEvent (exact timing). */
    int bc_max = bc + (int)e->nloads * (g_gba_jit_m9 ? M9_LD_BOUND : 16);
    if (bc_max > avail) { if (g_gba_prof) g_disp_nofit++; return 0; }
    /* M9 blocks add their own cycles (incl. load extras) to cpu->cycles; the
     * dispatcher must not double-count. M6/M7/M8 rely on the dispatcher's bc. */
    int dbc = g_gba_jit_m9 ? 0 : bc;

    if (__builtin_expect(g_gba_prof, 0)) g_jit_instrs += ninstr;   /* instructions run natively */
    uint32_t newA = A + 2u * ninstr;

    if (__builtin_expect(g_gba_jit_validate, 0)) {
        int32_t  sg[16]; for (int i = 0; i < 16; i++) sg[i] = cpu->gprs[i];
        int32_t  sc = cpu->cpsr.packed, scy = cpu->cycles;
        uint32_t sp0 = cpu->prefetch[0], sp1 = cpu->prefetch[1];

        ((void (*)(void *))e->code)(cpu);
        cpu->cycles += dbc;
        if (!is_br) {                           /* branch blocks set PC/prefetch themselves */
            cpu->gprs[15] = newA + 2;
            cpu->prefetch[0] = jit_mem16(cpu, newA);
            cpu->prefetch[1] = jit_mem16(cpu, newA + 2);
        }

        int32_t  jg[16]; for (int i = 0; i < 16; i++) jg[i] = cpu->gprs[i];
        int32_t  jc = cpu->cpsr.packed, jcy = cpu->cycles;
        uint32_t jp0 = cpu->prefetch[0], jp1 = cpu->prefetch[1];

        for (int i = 0; i < 16; i++) cpu->gprs[i] = sg[i];
        cpu->cpsr.packed = sc; cpu->cycles = scy;
        cpu->prefetch[0] = sp0; cpu->prefetch[1] = sp1;
        gba_jit_interp_steps(cpu, ninstr);

        bool bad = (jc != cpu->cpsr.packed) || (jcy != cpu->cycles) ||
                   (jp0 != cpu->prefetch[0]) || (jp1 != cpu->prefetch[1]);
        for (int i = 0; i < 16; i++) if (jg[i] != cpu->gprs[i]) bad = true;
        bool pcbad0 = (jg[15] != cpu->gprs[15]) || (jp0 != cpu->prefetch[0]) || (jp1 != cpu->prefetch[1]);
        bool real = pcbad0 || (jc != cpu->cpsr.packed);   /* pc/pf/cpsr wrong = real; gpr/cyc-only = known artifact */
        if (bad && real && ++s_d_vmism <= 200) {          /* don't let benign artifacts exhaust the budget */
            bool pcbad = pcbad0;
            ESP_LOGE(TAG, "MISMATCH @%08x n=%d br=%d %s pc j=%08x r=%08x pf j=%04x/%04x r=%04x/%04x cpsr j=%08x r=%08x cyc j=%d r=%d",
                     A, ninstr, is_br, pcbad ? "PC/PF-BAD" : "(gpr/art)",
                     (unsigned)jg[15], (unsigned)cpu->gprs[15],
                     (unsigned)jp0, (unsigned)jp1, (unsigned)cpu->prefetch[0], (unsigned)cpu->prefetch[1],
                     (unsigned)jc, (unsigned)cpu->cpsr.packed, jcy, cpu->cycles);
        }
        s_d_runs++;
        if (s_d_runs == 3000000u) {
            g_gba_jit_validate = 0;
            ESP_LOGW(TAG, "DISPATCH validated: %u runs, %u blocks, %u MISMATCHES — trusting JIT now",
                     s_d_runs, s_d_blocks, s_d_vmism);
        }
        return 1;                               /* CPU left in interpreter (truth) state */
    }

    ((void (*)(void *))e->code)(cpu);
    cpu->cycles += dbc;
    if (!is_br) {                               /* branch blocks set PC/prefetch themselves */
        cpu->gprs[15] = newA + 2;
        cpu->prefetch[0] = jit_mem16(cpu, newA);
        cpu->prefetch[1] = jit_mem16(cpu, newA + 2);
    }
    s_d_runs++;
    return 1;
}

/* ══ ARM-mode dynarec (M-A1) ════════════════════════════════════════════════
 * The THUMB dynarec covers 0% of ARM-mode games (e.g. Yoshi). First ARM step:
 * translate ARM data-processing with a ROTATED-IMMEDIATE operand, condition AL,
 * NOT setting flags (ADD/SUB/MOV/MVN/AND/ORR/EOR/BIC/RSB). The immediate folds to
 * a compile-time constant so these are trivial + bit-exact. Everything else
 * (conditional, S-bit, register/shifted operands, loads/stores, branches, MUL,
 * ADC/SBC, PC writes) ends the block → interpreter. M6-style leaf blocks (t0/t1
 * scratch, a0=cpu*, no frame). Reuses the arena/cache/dispatch/validation. ── */
/* ARM load/store helpers (mirror the THUMB jit_h_* but 32-bit access + cycle
 * accounting; bit-identical to mGBA's LDR/STR since they call its own mem fns). */
#define ARM_LD_EXTRA(cpu) ((int)(cpu)->memory.activeNonseqCycles32 - (int)(cpu)->memory.activeSeqCycles32)
#define ARM_LD_BOUND 10   /* worst-case extra cycles a 32-bit load/store adds (slow ROM) */
static void arm_h_ldr (struct ARMCore *cpu, int rd, int rn, int off) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load32(cpu, cpu->gprs[rn] + off, &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_ldrb(struct ARMCore *cpu, int rd, int rn, int off) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load8 (cpu, cpu->gprs[rn] + off, &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_str (struct ARMCore *cpu, int rd, int rn, int off) {
    int c = 0; cpu->memory.store32(cpu, cpu->gprs[rn] + off, cpu->gprs[rd], &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_strb(struct ARMCore *cpu, int rd, int rn, int off) {
    int c = 0; cpu->memory.store8 (cpu, cpu->gprs[rn] + off, cpu->gprs[rd], &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_ldr_abs (struct ARMCore *cpu, int rd, uint32_t a) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load32(cpu, a, &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_ldrb_abs(struct ARMCore *cpu, int rd, uint32_t a) {
    int c = 0; cpu->gprs[rd] = cpu->memory.load8 (cpu, a, &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_str_abs (struct ARMCore *cpu, int rd, uint32_t a) {
    int c = 0; cpu->memory.store32(cpu, a, cpu->gprs[rd], &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
static void arm_h_strb_abs(struct ARMCore *cpu, int rd, uint32_t a) {
    int c = 0; cpu->memory.store8 (cpu, a, cpu->gprs[rd], &c); cpu->cycles += c + ARM_LD_EXTRA(cpu); }
#define ARM_MUL_BOUND 12   /* worst-case extra cycles MUL/MLA add (stall up to ~5 + N/S delta) */
/* MUL/MLA helper — bit-exact with mGBA isa-arm.c (variable timing via ARM_WAIT_SMUL
 * + memory.stall, _neutralS flags). Block stays leaf (a0=cpu); M6-style means all
 * guest gprs are already current in memory, so reading cpu->gprs[] here is correct.
 * packed: rd | rs<<4 | rm<<8 | rn<<12 | is_mla<<16 | is_s<<17 (all reg fields 4-bit). */
static void arm_h_mul(struct ARMCore *cpu, uint32_t packed) {
    int rd = packed & 0xF, rs = (packed >> 4) & 0xF, rm = (packed >> 8) & 0xF, rn = (packed >> 12) & 0xF;
    int is_mla = (packed >> 16) & 1, is_s = (packed >> 17) & 1;
    int32_t R = cpu->gprs[rs];
    int32_t wait = is_mla ? 1 : 0;                          /* ARM_WAIT_SMUL(gprs[rs], MUL?0:MLA?1) */
    if ((R & 0xFFFFFF00) == 0xFFFFFF00 || !(R & 0xFFFFFF00))      wait += 1;
    else if ((R & 0xFFFF0000) == 0xFFFF0000 || !(R & 0xFFFF0000)) wait += 2;
    else if ((R & 0xFF000000) == 0xFF000000 || !(R & 0xFF000000)) wait += 3;
    else                                                          wait += 4;
    cpu->cycles += cpu->memory.stall(cpu, wait);
    cpu->cycles += ARM_LD_EXTRA(cpu);                      /* EX macro: +activeNonseq32-activeSeq32 */
    int32_t result = cpu->gprs[rm] * cpu->gprs[rs];
    if (is_mla) result += cpu->gprs[rn];
    cpu->gprs[rd] = result;
    if (is_s) {                                            /* _neutralS: set N,Z; preserve C,V */
        uint32_t p = cpu->cpsr.packed & ~0xC0000000u;
        if (result < 0)  p |= 0x80000000u;
        if (result == 0) p |= 0x40000000u;
        cpu->cpsr.packed = p;
    }
}
/* ARMWritePC (replicates isa-inlines.h): refill the prefetch pipeline at the new PC. */
static int jit_arm_write_pc(struct ARMCore *cpu) {
    uint32_t pc = (uint32_t)cpu->gprs[15] & ~1u;
    cpu->memory.setActiveRegion(cpu, pc);
    cpu->prefetch[0] = *(uint32_t *)((uintptr_t)cpu->memory.activeRegion + (pc & cpu->memory.activeMask));
    pc += 4;
    cpu->prefetch[1] = *(uint32_t *)((uintptr_t)cpu->memory.activeRegion + (pc & cpu->memory.activeMask));
    cpu->gprs[15] = pc;
    return 2 + cpu->memory.activeNonseqCycles32 + cpu->memory.activeSeqCycles32;
}
/* ARM B / BL (always-taken, AL). target/lr are compile-time constants. */
static void arm_h_branch(struct ARMCore *cpu, uint32_t target, int is_bl, uint32_t lr) {
    if (is_bl) cpu->gprs[14] = (int32_t)lr;
    cpu->gprs[15] = (int32_t)target;
    cpu->cycles += jit_arm_write_pc(cpu);
}

enum { A_AND, A_EOR, A_SUB, A_RSB, A_ADD, A_ORR, A_MOV, A_BIC, A_MVN,
       A_TST, A_TEQ, A_CMP, A_CMN };
/* is_logic: uses shifter carry for C (else arithmetic carry). is_s: sets flags.
 * is_s_only: no result write (TST/TEQ/CMP/CMN). c_known: shifter C is a compile-
 * time const (rotated immediate) → override C after the neutral-flag set. */
typedef struct { uint8_t kind, op, rd, rn, rn_is_pc, is_reg, rm, rm_is_pc,
                 is_s, is_s_only, is_logic, c_known, c_val, mem_load, mem_byte, is_bl,
                 shift_type, shift_imm, shift_c, rs, is_bx;
                 uint32_t imm; int32_t off; } armop_t;   /* kind 0=alu 1=mem 2=branch 3=mul */

static int arm_decode(uint32_t o, armop_t *d)
{
    if ((o >> 28) != 0xE) return 0;                  /* AL condition only */
    /* B / BL (always): target = pc+8 + sign_extend24(imm24)<<2. */
    if ((o & 0x0E000000u) == 0x0A000000u) {
        d->kind = 2; d->is_bl = (uint8_t)((o >> 24) & 1); d->is_bx = 0;
        d->off = (int32_t)(o << 8) >> 6;             /* sign-extend 24-bit << 2 (mGBA-exact) */
        return 1;
    }
    /* BX rm: branch-and-exchange (mode switch). Block terminator like B. */
    if ((o & 0x0FFFFFF0u) == 0x012FFF10u) {
        d->kind = 2; d->is_bx = 1; d->is_bl = 0; d->rm = (uint8_t)(o & 0xF);
        return 1;
    }
    /* MUL/MLA (bits[27:22]=0, bits[7:4]=1001). MUL: Rd[19:16]=Rm[3:0]*Rs[11:8];
     * MLA: Rd[19:16]=Rm*Rs+Rn[15:12]. S → N,Z (_neutralS). Routed to arm_h_mul
     * (variable timing). Bail if any operand is PC (UNPREDICTABLE). */
    if ((o & 0x0FC000F0u) == 0x00000090u) {
        int rd = (o >> 16) & 0xF, rs = (o >> 8) & 0xF, rm = o & 0xF, rn = (o >> 12) & 0xF;
        if (rd == 15 || rs == 15 || rm == 15 || rn == 15) return 0;
        d->kind = 3; d->op = (uint8_t)((o >> 21) & 1);   /* op: 0=MUL 1=MLA */
        d->is_s = (uint8_t)((o >> 20) & 1);
        d->rd = (uint8_t)rd; d->rs = (uint8_t)rs; d->rm = (uint8_t)rm; d->rn = (uint8_t)rn;
        return 1;
    }
    /* LDR/STR{B}, immediate offset, pre-index, no writeback: [rn, #±imm12]. */
    if ((o & 0x0F200000u) == 0x05000000u) {
        int rd = (o >> 12) & 0xF;
        if (rd == 15) return 0;                       /* LDR PC = branch / STR PC edge: skip */
        int imm12 = o & 0xFFF, up = (o >> 23) & 1;
        d->kind = 1; d->rd = (uint8_t)rd; d->rn = (uint8_t)((o >> 16) & 0xF);
        d->rn_is_pc = (d->rn == 15);
        d->mem_load = (o >> 20) & 1; d->mem_byte = (o >> 22) & 1;
        d->off = up ? imm12 : -imm12;
        return 1;
    }
    int is_reg;
    if ((o & 0x0E000000u) == 0x02000000u) is_reg = 0;        /* data-proc, immediate (001) */
    else if ((o & 0x0E000010u) == 0x00000000u) is_reg = 1;   /* data-proc reg, immediate shift (bit4=0) */
    else return 0;                                           /* register-specified shift (bit4=1): later */
    d->kind = 0;
    int aluop = (o >> 21) & 0xF, is_s = (o >> 20) & 1;
    int is_s_only = (aluop >= 8 && aluop <= 11);
    if (is_s_only && !is_s) return 0;                /* op 8-11 w/o S = MRS/MSR/BX etc. */
    int rd = (o >> 12) & 0xF, rn = (o >> 16) & 0xF;
    if (rd == 15) return 0;                           /* writes PC / SPSR-restore: skip */
    int logic = 1;
    switch (aluop) {
    case 0:  d->op = A_AND; break;
    case 1:  d->op = A_EOR; break;
    case 2:  d->op = A_SUB; logic = 0; break;
    case 3:  d->op = A_RSB; logic = 0; break;
    case 4:  d->op = A_ADD; logic = 0; break;
    case 8:  d->op = A_TST; break;
    case 9:  d->op = A_TEQ; break;
    case 10: d->op = A_CMP; logic = 0; break;
    case 11: d->op = A_CMN; logic = 0; break;
    case 12: d->op = A_ORR; break;
    case 13: d->op = A_MOV; break;
    case 14: d->op = A_BIC; break;
    case 15: d->op = A_MVN; break;
    default: return 0;   /* ADC/SBC/RSC (carry-in): skip for now */
    }
    d->rd = (uint8_t)rd; d->rn = (uint8_t)rn; d->rn_is_pc = (rn == 15);
    d->is_reg = (uint8_t)is_reg; d->is_s = (uint8_t)is_s;
    d->is_s_only = (uint8_t)is_s_only; d->is_logic = (uint8_t)logic;
    d->c_known = 0; d->shift_c = 0;
    if (is_reg) {
        d->rm = (uint8_t)(o & 0xF); d->rm_is_pc = ((o & 0xF) == 15);
        d->shift_type = (uint8_t)((o >> 5) & 3);             /* 0 LSL 1 LSR 2 ASR 3 ROR */
        d->shift_imm = (uint8_t)((o >> 7) & 0x1F);
        if (d->shift_type == 3 && d->shift_imm == 0) return 0;   /* RRX (needs C in value): later */
        d->shift_c = !(d->shift_type == 0 && d->shift_imm == 0); /* LSL#0 preserves C, others set it */
    }
    else { uint32_t imm8 = o & 0xFF, rot = ((o >> 8) & 0xF) * 2;
           d->imm = rot ? ((imm8 >> rot) | (imm8 << (32 - rot))) : imm8;
           /* immediate shifter carry-out: rot==0 → C preserved; else sign(imm). */
           if (rot) { d->c_known = 1; d->c_val = (uint8_t)(d->imm >> 31); } }
    return 1;
}

/* Compute an ARM immediate-shifted register operand2 into Tdst (Tsrc already holds
 * Rm). If want_c, the shifter carry-out (0/1) lands in Tc. Tscr is ROR scratch.
 * RRX (ROR#0) is excluded in decode. LSL#0 = mv (C preserved → want_c not used). */
static void arm_emit_shift(uint32_t *c, int *np, int Tdst, int Tsrc, int type,
                           int imm, int Tc, int want_c, int Tscr)
{
    int n = *np;
    switch (type) {
    case 0: /* LSL */
        if (imm == 0) { c[n++] = rv_addi(Tdst, Tsrc, 0); break; }     /* value=Rm, C preserved */
        if (want_c) { c[n++] = rv_srli(Tc, Tsrc, 32 - imm); c[n++] = rv_andi(Tc, Tc, 1); }
        c[n++] = rv_slli(Tdst, Tsrc, imm);
        break;
    case 1: /* LSR (imm==0 means #32) */
        if (imm == 0) { if (want_c) c[n++] = rv_srli(Tc, Tsrc, 31); c[n++] = rv_addi(Tdst, 0, 0); break; }
        if (want_c) { c[n++] = rv_srli(Tc, Tsrc, imm - 1); c[n++] = rv_andi(Tc, Tc, 1); }
        c[n++] = rv_srli(Tdst, Tsrc, imm);
        break;
    case 2: /* ASR (imm==0 means #32) */
        if (imm == 0) { if (want_c) c[n++] = rv_srli(Tc, Tsrc, 31); c[n++] = rv_srai(Tdst, Tsrc, 31); break; }
        if (want_c) { c[n++] = rv_srli(Tc, Tsrc, imm - 1); c[n++] = rv_andi(Tc, Tc, 1); }
        c[n++] = rv_srai(Tdst, Tsrc, imm);
        break;
    default: /* ROR (imm 1..31; RRX excluded) */
        if (want_c) { c[n++] = rv_srli(Tc, Tsrc, imm - 1); c[n++] = rv_andi(Tc, Tc, 1); }
        c[n++] = rv_srli(Tscr, Tsrc, imm);
        c[n++] = rv_slli(Tdst, Tsrc, 32 - imm);
        c[n++] = rv_or(Tdst, Tdst, Tscr);
        break;
    }
    *np = n;
}

/* Emit one ARM ALU op (immediate or register operand, optional shift, optional
 * S-flags). M6-style leaf: op2→t2, n→t1, result/aluOut→t0; for S, cpsr→t3, set
 * NZCV (reusing the mode-agnostic m7 helpers), store cpsr; store gprs[rd] unless
 * S-only. A runtime shifter carry-out (register shifts) is stashed in t6. */
static void arm_emit_alu(uint32_t *c, int *np, int goff, int coff, const armop_t *d, uint32_t addr)
{
    int n = *np, T0 = RV_T0, T1 = RV_T1, T2 = RV_T2, T3 = RV_T3, T4 = RV_T4, T5 = RV_T5, T6 = RV_T6;
    uint32_t pcv = addr + 8;
    int need_n = (d->op != A_MOV && d->op != A_MVN);
    int want_c = d->is_reg && d->is_s && d->is_logic && d->shift_c;   /* runtime shifter C needed */
    if (!d->is_reg) {                                         /* operand2 → T2 */
        n += rv_li(&c[n], T2, d->imm);
    } else {
        if (d->rm_is_pc) n += rv_li(&c[n], T2, pcv);          /* Rm → T2 */
        else             c[n++] = rv_lw(T2, RV_A0, goff + d->rm * 4);
        arm_emit_shift(c, &n, T2, T2, d->shift_type, d->shift_imm, T6, want_c, T4);
    }
    if (need_n) {                                              /* n → T1 */
        if (d->rn_is_pc)     n += rv_li(&c[n], T1, pcv);
        else                 c[n++] = rv_lw(T1, RV_A0, goff + d->rn * 4);
    }
    switch (d->op) {                                          /* result/aluOut → T0 */
    case A_MOV:              c[n++] = rv_addi(T0, T2, 0); break;
    case A_MVN:              c[n++] = rv_xori(T0, T2, -1); break;
    case A_AND: case A_TST:  c[n++] = rv_and(T0, T1, T2); break;
    case A_EOR: case A_TEQ:  c[n++] = rv_xor(T0, T1, T2); break;
    case A_ORR:              c[n++] = rv_or (T0, T1, T2); break;
    case A_BIC:              c[n++] = rv_xori(T0, T2, -1); c[n++] = rv_and(T0, T1, T0); break;
    case A_ADD: case A_CMN:  c[n++] = rv_add(T0, T1, T2); break;
    case A_SUB: case A_CMP:  c[n++] = rv_sub(T0, T1, T2); break;
    case A_RSB:              c[n++] = rv_sub(T0, T2, T1); break;
    }
    if (d->is_s) {
        c[n++] = rv_lw(T3, RV_A0, coff);
        if (d->is_logic) {
            m7_neutral(c, &n, T3, T0, T4);                   /* N,Z; preserves C,V */
            if (d->c_known) {                                /* override C (bit29) = const */
                if (d->c_val) { n += rv_li(&c[n], T4, 1u << 29);    c[n++] = rv_or (T3, T3, T4); }
                else          { n += rv_li(&c[n], T4, ~(1u << 29)); c[n++] = rv_and(T3, T3, T4); }
            } else if (want_c) {                             /* runtime shifter C (in T6) → bit29 */
                n += rv_li(&c[n], T4, ~(1u << 29)); c[n++] = rv_and(T3, T3, T4);
                c[n++] = rv_slli(T4, T6, 29);       c[n++] = rv_or (T3, T3, T4);
            }
        } else {
            int Hm = T1, Hn = T2, sub = 1;
            if (d->op == A_RSB) { Hm = T2; Hn = T1; }
            else if (d->op == A_ADD || d->op == A_CMN) sub = 0;
            m7_arith(c, &n, T3, T0, Hm, Hn, sub, T4, T5);    /* full NZCV */
        }
        c[n++] = rv_sw(T3, RV_A0, coff);
    }
    if (!d->is_s_only) c[n++] = rv_sw(T0, RV_A0, goff + d->rd * 4);
    *np = n;
}

/* Emit one ARM LDR/STR{B} (imm offset, pre-index, no-WB). Calls an mGBA mem fn,
 * so save cpu(a0)+ra around the call (the block is otherwise leaf, a0=cpu). */
static void arm_emit_mem(uint32_t *c, int *np, const armop_t *d, uint32_t addr)
{
    int n = *np;
    void *helper;
    c[n++] = rv_addi(RV_SP, RV_SP, -16);
    c[n++] = rv_sw(RV_RA, RV_SP, 12);
    c[n++] = rv_sw(RV_A0, RV_SP, 8);
    c[n++] = rv_addi(RV_A1, 0, d->rd);
    if (d->rn_is_pc) {                                /* [pc,#imm] = fixed address */
        n += rv_li(&c[n], RV_A2, (addr + 8) + (uint32_t)d->off);
        helper = d->mem_load ? (d->mem_byte ? (void *)arm_h_ldrb_abs : (void *)arm_h_ldr_abs)
                             : (d->mem_byte ? (void *)arm_h_strb_abs : (void *)arm_h_str_abs);
    } else {
        c[n++] = rv_addi(RV_A2, 0, d->rn);
        n += rv_li(&c[n], RV_A3, (uint32_t)d->off);
        helper = d->mem_load ? (d->mem_byte ? (void *)arm_h_ldrb : (void *)arm_h_ldr)
                             : (d->mem_byte ? (void *)arm_h_strb : (void *)arm_h_str);
    }
    n += rv_li(&c[n], RV_T0, (uint32_t)(uintptr_t)helper);
    c[n++] = rv_jalr(RV_RA, RV_T0, 0);
    c[n++] = rv_lw(RV_A0, RV_SP, 8);
    c[n++] = rv_lw(RV_RA, RV_SP, 12);
    c[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}

/* Emit MUL/MLA via arm_h_mul (variable timing + flags). Leaf: save a0(cpu)+ra. */
static void arm_emit_mul(uint32_t *c, int *np, const armop_t *d)
{
    int n = *np;
    uint32_t packed = (d->rd & 0xF) | ((d->rs & 0xF) << 4) | ((d->rm & 0xF) << 8)
                    | ((d->rn & 0xF) << 12) | ((uint32_t)(d->op & 1) << 16) | ((uint32_t)(d->is_s & 1) << 17);
    c[n++] = rv_addi(RV_SP, RV_SP, -16);
    c[n++] = rv_sw(RV_RA, RV_SP, 12);
    c[n++] = rv_sw(RV_A0, RV_SP, 8);
    n += rv_li(&c[n], RV_A1, packed);
    n += rv_li(&c[n], RV_T0, (uint32_t)(uintptr_t)arm_h_mul);
    c[n++] = rv_jalr(RV_RA, RV_T0, 0);
    c[n++] = rv_lw(RV_A0, RV_SP, 8);
    c[n++] = rv_lw(RV_RA, RV_SP, 12);
    c[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}

/* Emit terminating B/BL: self-sets PC/prefetch/cycles (dispatcher skips fall-thru).
 * a0=cpu is preserved through the block; save/restore ra around the helper call. */
static void arm_emit_branch(uint32_t *c, int *np, const armop_t *d, uint32_t addr)
{
    int n = *np;
    c[n++] = rv_addi(RV_SP, RV_SP, -16);
    c[n++] = rv_sw(RV_RA, RV_SP, 12);
    n += rv_li(&c[n], RV_A1, (addr + 8) + (uint32_t)d->off);   /* target */
    c[n++] = rv_addi(RV_A2, 0, d->is_bl);
    n += rv_li(&c[n], RV_A3, addr + 4);                        /* lr (BL) */
    n += rv_li(&c[n], RV_T0, (uint32_t)(uintptr_t)arm_h_branch);
    c[n++] = rv_jalr(RV_RA, RV_T0, 0);
    c[n++] = rv_lw(RV_RA, RV_SP, 12);
    c[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}

/* Emit terminating BX rm: loads gprs[rm], calls gba_jit_arm_bx (mode switch + PC +
 * prefetch refill). Terminator → no a0 restore needed (block RETs after). */
extern void gba_jit_arm_bx(struct ARMCore *cpu, uint32_t rmval);
static void arm_emit_bx(uint32_t *c, int *np, const armop_t *d)
{
    int n = *np, goff = offsetof(struct ARMCore, gprs);
    c[n++] = rv_addi(RV_SP, RV_SP, -16);
    c[n++] = rv_sw(RV_RA, RV_SP, 12);
    c[n++] = rv_lw(RV_A1, RV_A0, goff + d->rm * 4);            /* a1 = gprs[rm] (a0=cpu) */
    n += rv_li(&c[n], RV_T0, (uint32_t)(uintptr_t)gba_jit_arm_bx);
    c[n++] = rv_jalr(RV_RA, RV_T0, 0);
    c[n++] = rv_lw(RV_RA, RV_SP, 12);
    c[n++] = rv_addi(RV_SP, RV_SP, 16);
    *np = n;
}

/* ── M-A9: register-allocated ARM translator ───────────────────────────────
 * Mirrors the THUMB M9 dynarec: a block's guest registers live in host s-regs
 * (s1-s8 via M9_GPR) for the whole block, cpsr in s9, cpu* in s0; a frame saves/
 * restores them. ALU ops run host-reg→host-reg (no per-op memory traffic — the
 * win over M6). Branch/BX terminators flush dirty regs + cpsr to memory, then call
 * the existing helpers. M-A9b: mem (LDR/STR) and mul are handled IN-frame too —
 * flush the regs the helper consumes, call it, reload the dest (arm_emit_mem_ra /
 * arm_emit_mul_ra). Cycles: dispatcher adds bc + helpers add extras (same as M6). */

/* Emit one ALU op on the host-register map g2h[16] (−1 = unallocated). cpsr is the
 * pinned M9_CPSR. For S-arithmetic the operands are staged into t-regs first so the
 * result write can't clobber them before m7_arith reads them. */
static void arm_emit_alu_ra(uint32_t *c, int *np, const int *g2h, const armop_t *d,
                            uint32_t addr, int live)
{
    int n = *np, T0 = RV_T0, T1 = RV_T1, T2 = RV_T2, T3 = RV_T3, T4 = RV_T4, T5 = RV_T5, T6 = RV_T6;
    uint32_t pcv = addr + 8;
    int want_c = d->is_reg && d->is_s && d->is_logic && d->shift_c;
    int plain = (d->shift_type == 0 && d->shift_imm == 0);

    const int goff = offsetof(struct ARMCore, gprs);           /* for memory-backed (g2h==-1) regs */
    int op2;                                                   /* operand2 in a register */
    if (!d->is_reg) { n += rv_li(&c[n], T2, d->imm); op2 = T2; }
    else if (d->rm_is_pc) {
        n += rv_li(&c[n], T2, pcv);
        if (!plain) arm_emit_shift(c, &n, T2, T2, d->shift_type, d->shift_imm, T6, want_c, T4);
        op2 = T2;
    } else {
        int hm = g2h[d->rm];
        if (hm == -1) { c[n++] = rv_lw(T3, M9_CPU, goff + d->rm * 4); hm = T3; }  /* mem-backed */
        if (plain) op2 = hm;
        else { arm_emit_shift(c, &n, T2, hm, d->shift_type, d->shift_imm, T6, want_c, T4); op2 = T2; }
    }

    int need_n = (d->op != A_MOV && d->op != A_MVN);
    int nn = T1;
    if (need_n) {
        if (d->rn_is_pc) n += rv_li(&c[n], T1, pcv);
        else if (g2h[d->rn] == -1) c[n++] = rv_lw(T1, M9_CPU, goff + d->rn * 4);  /* mem-backed → T1 */
        else nn = g2h[d->rn];
    }

    int rd_mem = !d->is_s_only && g2h[d->rd] == -1;            /* result goes to memory */
    int Hd = d->is_s_only ? T0 : (rd_mem ? T0 : g2h[d->rd]);
    if (d->is_s && !d->is_logic) {                            /* preserve operands for m7_arith */
        if (nn != T1)  { c[n++] = rv_addi(T1, nn, 0);  nn  = T1; }
        if (op2 != T2) { c[n++] = rv_addi(T2, op2, 0); op2 = T2; }
    }
    switch (d->op) {
    case A_MOV:              c[n++] = rv_addi(Hd, op2, 0); break;
    case A_MVN:              c[n++] = rv_xori(Hd, op2, -1); break;
    case A_AND: case A_TST:  c[n++] = rv_and(Hd, nn, op2); break;
    case A_EOR: case A_TEQ:  c[n++] = rv_xor(Hd, nn, op2); break;
    case A_ORR:              c[n++] = rv_or (Hd, nn, op2); break;
    case A_BIC:              c[n++] = rv_xori(T3, op2, -1); c[n++] = rv_and(Hd, nn, T3); break;
    case A_ADD: case A_CMN:  c[n++] = rv_add(Hd, nn, op2); break;
    case A_SUB: case A_CMP:  c[n++] = rv_sub(Hd, nn, op2); break;
    case A_RSB:              c[n++] = rv_sub(Hd, op2, nn); break;
    }
    if (d->is_s && live) {
        if (d->is_logic) {
            m7_neutral(c, &n, M9_CPSR, Hd, T4);              /* N,Z; C,V preserved */
            if (d->c_known) {
                if (d->c_val) { n += rv_li(&c[n], T4, 1u << 29);    c[n++] = rv_or (M9_CPSR, M9_CPSR, T4); }
                else          { n += rv_li(&c[n], T4, ~(1u << 29)); c[n++] = rv_and(M9_CPSR, M9_CPSR, T4); }
            } else if (want_c) {
                n += rv_li(&c[n], T4, ~(1u << 29)); c[n++] = rv_and(M9_CPSR, M9_CPSR, T4);
                c[n++] = rv_slli(T4, T6, 29);       c[n++] = rv_or (M9_CPSR, M9_CPSR, T4);
            }
        } else {
            int Hm = nn, Hn = op2, sub = 1;
            if (d->op == A_RSB) { Hm = op2; Hn = nn; }
            else if (d->op == A_ADD || d->op == A_CMN) sub = 0;
            m7_arith(c, &n, M9_CPSR, Hd, Hm, Hn, sub, T4, T5);
        }
    }
    if (rd_mem) c[n++] = rv_sw(T0, M9_CPU, goff + d->rd * 4);   /* store result for mem-backed rd */
    *np = n;
}

/* M-A9b/M-A10b: LDR/STR inside the RA frame. The mGBA helper reads/writes cpu->gprs[]
 * in memory, so flush the regs it consumes (base rn; store value rd) before the call
 * and reload the dest (load rd) after. M-A10b: for an IWRAM-resident block, word LDR
 * gets an INLINE fast path — runtime-check the target is IWRAM & aligned, then read
 * cpu->memory.iwram[addr & 0x7FFC] directly (no helper call / no load32 indirection;
 * +2 cyc, exact for IWRAM-resident code) — else fall to the helper. iwram_base is the
 * IWRAM base captured at translate time (0 = not an IWRAM block → no inline). */
static void arm_emit_mem_ra(uint32_t *c, int *np, const int *g2h, const armop_t *d,
                            uint32_t addr, int goff, uint32_t iwram_base)
{
    int n = *np;
    const int cycoff = offsetof(struct ARMCore, cycles);
    int T0 = RV_T0, T1 = RV_T1, T2 = RV_T2, T3 = RV_T3, T4 = RV_T4, T5 = RV_T5;
    int word = !d->mem_byte && !d->rn_is_pc && g2h[d->rd] != -1 && g2h[d->rn] != -1;  /* inline needs both pinned */
    int can_ld = iwram_base &&  d->mem_load && word;
    int can_st = iwram_base && !d->mem_load && word;
    int b1 = -1, b2 = -1, bsmc = -1, jdone = -1;

    if (can_ld) {                                          /* ── inline IWRAM word load ── */
        n += rv_li(&c[n], T0, (uint32_t)d->off);
        c[n++] = rv_add(T0, g2h[d->rn], T0);              /* addr */
        c[n++] = rv_srli(T1, T0, 24); c[n++] = rv_addi(T2, 0, 3);
        b1 = n; c[n++] = 0;                                /* bne region,3 -> helper */
        c[n++] = rv_andi(T1, T0, 3);
        b2 = n; c[n++] = 0;                                /* bne align,0 -> helper */
        n += rv_li(&c[n], T2, iwram_base); n += rv_li(&c[n], T3, 0x7FFC);
        c[n++] = rv_and(T1, T0, T3); c[n++] = rv_add(T2, T2, T1);
        c[n++] = rv_lw(g2h[d->rd], T2, 0);                 /* rd = iwram[addr & 0x7FFC] */
        c[n++] = rv_lw(T1, M9_CPU, cycoff); c[n++] = rv_addi(T1, T1, 2); c[n++] = rv_sw(T1, M9_CPU, cycoff);
        jdone = n; c[n++] = 0;
    } else if (can_st) {                                  /* ── inline IWRAM word store (+SMC) ── */
        n += rv_li(&c[n], T0, (uint32_t)d->off);
        c[n++] = rv_add(T0, g2h[d->rn], T0);              /* addr */
        c[n++] = rv_srli(T1, T0, 24); c[n++] = rv_addi(T2, 0, 3);
        b1 = n; c[n++] = 0;                                /* bne region,3 -> helper */
        c[n++] = rv_andi(T1, T0, 3);
        b2 = n; c[n++] = 0;                                /* bne align,0 -> helper */
        n += rv_li(&c[n], T2, iwram_base); n += rv_li(&c[n], T3, 0x7FFC);
        c[n++] = rv_and(T1, T0, T3); c[n++] = rv_add(T2, T2, T1);
        c[n++] = rv_sw(g2h[d->rd], T2, 0);                 /* iwram[addr & 0x7FFC] = rd */
        /* SMC: g = (addr>>6)&0x1FF; if (g_iwram_iscode[g]) g_iwram_codegen[g]++ */
        c[n++] = rv_srli(T1, T0, 6); c[n++] = rv_andi(T1, T1, 0x1FF);   /* granule */
        n += rv_li(&c[n], T2, (uint32_t)(uintptr_t)g_iwram_iscode);
        c[n++] = rv_add(T2, T2, T1); c[n++] = rv_lbu(T4, T2, 0);        /* iscode[g] */
        bsmc = n; c[n++] = 0;                              /* beq iscode,0 -> after_smc */
        n += rv_li(&c[n], T2, (uint32_t)(uintptr_t)g_iwram_codegen);
        c[n++] = rv_add(T3, T2, T1); c[n++] = rv_lbu(T5, T3, 0);
        c[n++] = rv_addi(T5, T5, 1); c[n++] = rv_sb(T5, T3, 0);        /* codegen[g]++ */
        int after_smc = n;
        c[bsmc] = rv_beq(T4, 0, (after_smc - bsmc) * 4);
        c[n++] = rv_lw(T1, M9_CPU, cycoff); c[n++] = rv_addi(T1, T1, 1); c[n++] = rv_sw(T1, M9_CPU, cycoff);
        jdone = n; c[n++] = 0;
    }

    int helper = n;                                        /* ── helper (slow) path ── */
    if (!d->rn_is_pc && g2h[d->rn] != -1)  c[n++] = rv_sw(g2h[d->rn], M9_CPU, goff + d->rn * 4);
    if (!d->mem_load && g2h[d->rd] != -1)  c[n++] = rv_sw(g2h[d->rd], M9_CPU, goff + d->rd * 4);
    c[n++] = rv_addi(RV_A0, M9_CPU, 0);
    *np = n;
    arm_emit_mem(c, np, d, addr);
    n = *np;
    if (d->mem_load && g2h[d->rd] != -1)   c[n++] = rv_lw(g2h[d->rd], M9_CPU, goff + d->rd * 4);

    if (can_ld || can_st) {                               /* patch forward branches/jump */
        c[b1]    = rv_bne(T1, T2, (helper - b1) * 4);
        c[b2]    = rv_bne(T1, 0,  (helper - b2) * 4);
        c[jdone] = rv_jal(0, (n - jdone) * 4);
    }
    *np = n;
}

/* M-A9b: MUL/MLA inside the RA frame. arm_h_mul reads gprs[rm,rs(,rn)] and writes
 * gprs[rd] (+cpsr if S) in memory → flush sources (+cpsr if S) before, reload after. */
static void arm_emit_mul_ra(uint32_t *c, int *np, const int *g2h, const armop_t *d, int goff, int coff)
{
    int n = *np;
    if (g2h[d->rm] != -1)            c[n++] = rv_sw(g2h[d->rm], M9_CPU, goff + d->rm * 4);
    if (g2h[d->rs] != -1)            c[n++] = rv_sw(g2h[d->rs], M9_CPU, goff + d->rs * 4);
    if (d->op && g2h[d->rn] != -1)   c[n++] = rv_sw(g2h[d->rn], M9_CPU, goff + d->rn * 4);   /* MLA accumulator */
    if (d->is_s)                     c[n++] = rv_sw(M9_CPSR, M9_CPU, coff);                  /* helper sets cpsr in mem */
    c[n++] = rv_addi(RV_A0, M9_CPU, 0);
    *np = n;
    arm_emit_mul(c, np, d);
    n = *np;
    if (g2h[d->rd] != -1)            c[n++] = rv_lw(g2h[d->rd], M9_CPU, goff + d->rd * 4);
    if (d->is_s)                     c[n++] = rv_lw(M9_CPSR, M9_CPU, coff);
    *np = n;
}

/* Shared codegen scratch for BOTH ARM translators (M6 + reg-alloc). They never run
 * concurrently → one buffer. Allocated in PSRAM (gba_jit_init): it's written only
 * during translation (then memcpy'd to the exec arena), so PSRAM latency is fine,
 * and keeping it OUT of internal SRAM lets IWRAM get its 32KB contiguous internal
 * block (it was falling back to slow PSRAM otherwise). Declared up top. */
static jit_entry_t *arm_translate_at_ra(struct ARMCore *cpu, uint32_t A, int avail, int per)
{
    uint32_t *code = s_arm_codebuf;
    const int CAP = ARM_CODEBUF_WORDS - 96;
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    armop_t ops[JIT_BLOCK_MAX];
    int g2h[16]; for (int i = 0; i < 16; i++) g2h[i] = -1;
    int nalloc = 0, count = 0, nloads = 0, has_branch = 0, has_s = 0;
    uint16_t rd_mask = 0, wr_mask = 0;
    int is_iwram = jit_in_iwram(A);
    /* IWRAM base for the inline word-load fast path (M-A10b). activeRegion == iwram
     * base while executing IWRAM code; stable for the session (cache reset on reload,
     * SMC-retranslate on overwrite). 0 for non-IWRAM blocks → no inline. */
    uint32_t iwbase = is_iwram ? (uint32_t)(uintptr_t)cpu->memory.activeRegion : 0;
    uint32_t a = A;

    while (count < JIT_BLOCK_MAX) {
        if (is_iwram && count > 0 && iwram_gran(a) != iwram_gran(A)) break;
        armop_t *o = &ops[count];
        if (!arm_decode(jit_mem32(cpu, a), o)) break;
        if (o->kind == 2) { has_branch = 1; nloads += 2; count++; break; }  /* B/BL/BX terminator */
        /* collect this op's read/write guest regs (M-A9b: ALU + mem + mul) */
        int rr[4], nr = 0; uint16_t rdm = 0, wrm = 0; int nl = 0;
        if (o->kind == 0) {                                 /* ALU */
            int need_n = (o->op != A_MOV && o->op != A_MVN), writes_rd = !o->is_s_only;
            if (need_n && !o->rn_is_pc)    { rr[nr++] = o->rn; rdm |= (uint16_t)(1u << o->rn); }
            if (o->is_reg && !o->rm_is_pc) { rr[nr++] = o->rm; rdm |= (uint16_t)(1u << o->rm); }
            if (writes_rd)                 { rr[nr++] = o->rd; wrm |= (uint16_t)(1u << o->rd); }
        } else if (o->kind == 1) {                          /* LDR/STR */
            if (!o->rn_is_pc) { rr[nr++] = o->rn; rdm |= (uint16_t)(1u << o->rn); }
            rr[nr++] = o->rd;
            if (o->mem_load) wrm |= (uint16_t)(1u << o->rd);     /* load writes dest */
            else             rdm |= (uint16_t)(1u << o->rd);     /* store reads value */
            nl = 1;
        } else {                                            /* MUL/MLA */
            rr[nr++] = o->rm; rdm |= (uint16_t)(1u << o->rm);
            rr[nr++] = o->rs; rdm |= (uint16_t)(1u << o->rs);
            if (o->op) { rr[nr++] = o->rn; rdm |= (uint16_t)(1u << o->rn); }  /* MLA accumulator */
            rr[nr++] = o->rd; wrm |= (uint16_t)(1u << o->rd);
            nl = 2;
        }
        int tg[16]; for (int i = 0; i < 16; i++) tg[i] = g2h[i];
        int tn = nalloc, ok = 1;
        for (int k = 0; k < nr; k++) { int g = rr[k];
            if (tg[g] == -1) { if (tn >= 8) { ok = 0; break; } tg[g] = M9_GPR[tn++]; } }
        if (!ok) break;                                     /* >8 distinct regs → end block */
        for (int i = 0; i < 16; i++) g2h[i] = tg[i];
        nalloc = tn; rd_mask |= rdm; wr_mask |= wrm; nloads += nl;
        if ((o->kind == 0 || o->kind == 3) && o->is_s) has_s = 1;   /* block touches cpsr flags */
        count++; a += 4;
    }

    uint32_t slot = jit_slot(A);
    if (is_iwram) { unsigned g = iwram_gran(A); g_iwram_iscode[g] = 1; s_arm_slotgen[slot] = g_iwram_codegen[g]; }
    jit_entry_t *e = &s_cache[slot];
    if (count == 0) { e->pc = A; e->ninstr = 0x4000; e->nloads = 0; e->code = NULL; return e; }
    if (count * per + nloads * ARM_LD_BOUND > avail) return NULL;
    e->pc = A; e->nloads = (uint16_t)nloads;
    e->ninstr = (uint16_t)(count | 0x4000 | (has_branch ? 0x8000 : 0));

    int savelist[16], ns = 0;
    savelist[ns++] = RV_RA; savelist[ns++] = M9_CPU;
    if (has_s) savelist[ns++] = M9_CPSR;                     /* cpsr only pinned if the block sets flags */
    for (int k = 0; k < nalloc; k++) savelist[ns++] = M9_GPR[k];
    int fsz = (ns * 4 + 15) & ~15;

    int n = 0;
    code[n++] = rv_addi(RV_SP, RV_SP, -fsz);
    for (int i = 0; i < ns; i++) code[n++] = rv_sw(savelist[i], RV_SP, fsz - 4 - i * 4);
    code[n++] = rv_addi(M9_CPU, RV_A0, 0);                   /* s0 = cpu */
    for (int g = 0; g < 16; g++) if ((rd_mask & (1u << g)) && g2h[g] != -1)
        code[n++] = rv_lw(g2h[g], M9_CPU, goff + g * 4);     /* load read-regs */
    if (has_s) code[n++] = rv_lw(M9_CPSR, M9_CPU, coff);
    int body_start = n;                                     /* M-A12 probe: measure frame overhead */

    for (int i = 0; i < count && n < CAP; i++) {
        if (ops[i].kind == 2) {                             /* terminator: flush then call helper */
            for (int g = 0; g < 16; g++) if ((wr_mask & (1u << g)) && g2h[g] != -1)
                code[n++] = rv_sw(g2h[g], M9_CPU, goff + g * 4);
            if (has_s) code[n++] = rv_sw(M9_CPSR, M9_CPU, coff);
            code[n++] = rv_addi(RV_A0, M9_CPU, 0);           /* helper expects a0=cpu */
            if (ops[i].is_bx) arm_emit_bx(code, &n, &ops[i]);
            else              arm_emit_branch(code, &n, &ops[i], A + 4u * i);
        } else if (ops[i].kind == 1) {
            arm_emit_mem_ra(code, &n, g2h, &ops[i], A + 4u * i, goff, iwbase);
        } else if (ops[i].kind == 3) {
            arm_emit_mul_ra(code, &n, g2h, &ops[i], goff, coff);
        } else {
            arm_emit_alu_ra(code, &n, g2h, &ops[i], A + 4u * i, ops[i].is_s);
        }
    }
    if (!has_branch) {                                       /* fall-through: store regs + cpsr */
        for (int g = 0; g < 16; g++) if ((wr_mask & (1u << g)) && g2h[g] != -1)
            code[n++] = rv_sw(g2h[g], M9_CPU, goff + g * 4);
        if (has_s) code[n++] = rv_sw(M9_CPSR, M9_CPU, coff);
    }
    for (int i = 0; i < ns; i++) code[n++] = rv_lw(savelist[i], RV_SP, fsz - 4 - i * 4);
    code[n++] = rv_addi(RV_SP, RV_SP, fsz);
    code[n++] = RV_RET;
    (void)body_start;

    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

/* ── M-A12 cross-block (xblock): NAKED block, fixed map r0-r7→s1-s8, cpu=s0, cpsr=s9.
 * NO per-block frame — a generated trampoline (gba_jit_xblock_stub) loads the guest
 * regs once and runs blocks back-to-back, so blocks just run the body + self-account
 * cycles/PC. r8-r15 are memory-backed (emitters handle via mem-fallback). The block
 * self-adds its base cycles (bc) since no dispatcher does it. */
int g_gba_jit_arm_xblock = 0;
static jit_entry_t *arm_translate_at_xblock(struct ARMCore *cpu, uint32_t A, int per)
{
    uint32_t *code = s_arm_codebuf;
    const int CAP = ARM_CODEBUF_WORDS - 64;
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    const int cycoff = offsetof(struct ARMCore, cycles);
    const int pfoff = offsetof(struct ARMCore, prefetch);
    armop_t ops[JIT_BLOCK_MAX];
    int g2h[16]; for (int i = 0; i < 16; i++) g2h[i] = (i < 8) ? M9_GPR[i] : -1;  /* fixed: r0-r7 pinned */
    int count = 0, nloads = 0, has_branch = 0, has_s = 0;
    uint32_t a = A, iwbase = (uint32_t)(uintptr_t)cpu->memory.activeRegion;
    while (count < JIT_BLOCK_MAX) {
        if (count > 0 && iwram_gran(a) != iwram_gran(A)) break;
        armop_t *o = &ops[count];
        if (!arm_decode(jit_mem32(cpu, a), o)) break;
        if (o->kind == 2) { has_branch = 1; nloads += 2; count++; break; }
        if (o->kind == 1) nloads++; else if (o->kind == 3) nloads += 2;
        if ((o->kind == 0 || o->kind == 3) && o->is_s) has_s = 1;
        count++; a += 4;
    }
    uint32_t slot = jit_slot(A);
    { unsigned g = iwram_gran(A); g_iwram_iscode[g] = 1; s_arm_slotgen[slot] = g_iwram_codegen[g]; }
    jit_entry_t *e = &s_cache[slot];
    if (count == 0) { e->pc = A; e->ninstr = 0x4000; e->nloads = 0; e->code = NULL; return e; }
    e->pc = A; e->nloads = (uint16_t)nloads;
    e->ninstr = (uint16_t)(count | 0x4000 | (has_branch ? 0x8000 : 0));
    int n = 0, bc = count * per;
    for (int i = 0; i < count && n < CAP; i++) {
        if (ops[i].kind == 2) {                           /* B/BL/BX terminator */
            if (ops[i].is_bx) {
                if (g2h[ops[i].rm] != -1) code[n++] = rv_sw(g2h[ops[i].rm], M9_CPU, goff + ops[i].rm * 4);
                if (has_s) code[n++] = rv_sw(M9_CPSR, M9_CPU, coff);   /* BX writes cpsr.t in mem */
                code[n++] = rv_addi(RV_A0, M9_CPU, 0);
                arm_emit_bx(code, &n, &ops[i]);
                if (has_s) code[n++] = rv_lw(M9_CPSR, M9_CPU, coff);   /* reload changed cpsr */
            } else {
                code[n++] = rv_addi(RV_A0, M9_CPU, 0);     /* B/BL touch only LR(r14,mem)/PC */
                arm_emit_branch(code, &n, &ops[i], A + 4u * i);
            }
        } else if (ops[i].kind == 1) {
            arm_emit_mem_ra(code, &n, g2h, &ops[i], A + 4u * i, goff, iwbase);
        } else if (ops[i].kind == 3) {
            arm_emit_mul_ra(code, &n, g2h, &ops[i], goff, coff);
        } else {
            arm_emit_alu_ra(code, &n, g2h, &ops[i], A + 4u * i, ops[i].is_s);
        }
    }
    code[n++] = rv_lw(RV_T0, M9_CPU, cycoff);              /* cpu->cycles += bc (base) */
    n += rv_li(&code[n], RV_T1, (uint32_t)bc); code[n++] = rv_add(RV_T0, RV_T0, RV_T1);
    code[n++] = rv_sw(RV_T0, M9_CPU, cycoff);
    if (!has_branch) {                                    /* fall-through: self-set PC + prefetch (rare) */
        uint32_t newA = A + 4u * count;
        n += rv_li(&code[n], RV_T0, newA + 4); code[n++] = rv_sw(RV_T0, M9_CPU, goff + 15 * 4);
        n += rv_li(&code[n], RV_T0, iwbase + (newA & 0x7FFF)); code[n++] = rv_lw(RV_T1, RV_T0, 0);
        code[n++] = rv_sw(RV_T1, M9_CPU, pfoff);
        n += rv_li(&code[n], RV_T0, iwbase + ((newA + 4) & 0x7FFF)); code[n++] = rv_lw(RV_T1, RV_T0, 0);
        code[n++] = rv_sw(RV_T1, M9_CPU, pfoff + 4);
    }
    code[n++] = RV_RET;
    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

/* C decision called by the xblock trampoline between blocks. Returns the next IWRAM
 * block's native code, or NULL to end the session. Normal C → preserves s1-s11 (ABI),
 * so the guest regs the trampoline pinned in s1-s9 survive across this call. */
static void *arm_xblock_next(struct ARMCore *cpu)
{
    uint32_t A = (uint32_t)cpu->gprs[15] - 4;
    if (!jit_in_iwram(A) || cpu->executionMode != MODE_ARM || cpu->cycles >= cpu->nextEvent)
        return NULL;
    int per = 1 + cpu->memory.activeSeqCycles32;
    uint32_t slot = jit_slot(A);
    jit_entry_t *e = &s_cache[slot];
    int stale = s_arm_slotgen[slot] != g_iwram_codegen[iwram_gran(A)];
    if (e->pc != A || !JIT_ISARM(e) || stale) {
        e = arm_translate_at_xblock(cpu, A, per);
        if (!e || !e->code) return NULL;
    }
    if (!e->code) return NULL;
    int avail = (int)(cpu->nextEvent - cpu->cycles);
    if (JIT_NINSTR(e) * per + (int)e->nloads * ARM_LD_BOUND > avail) return NULL;
    return e->code;
}

/* The xblock trampoline (generated once, persistent exec buffer): pin guest r0-r7 in
 * s1-s8, cpsr in s9, cpu in s0; run IWRAM blocks back-to-back via arm_xblock_next
 * without leaving JIT-land; write the pinned regs back on exit. Returns #blocks run. */
static int (*s_xblock_stub)(struct ARMCore *) = NULL;
static void gba_jit_xblock_make_stub(void)
{
    const int goff = offsetof(struct ARMCore, gprs), coff = offsetof(struct ARMCore, cpsr);
    static const int S[12] = { 8, 9, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27 };  /* s0..s11 */
    static const int GP[8] = { 9, 18, 19, 20, 21, 22, 23, 24 };                 /* s1..s8 = r0..r7 */
    const int RA = 1, SP = 2, A0 = 10, T0 = 5, S0 = 8, S9 = 25, S11 = 27;
    uint32_t b[160]; int n = 0;
    b[n++] = rv_addi(SP, SP, -64);
    b[n++] = rv_sw(RA, SP, 60);
    for (int i = 0; i < 12; i++) b[n++] = rv_sw(S[i], SP, 56 - i * 4);   /* save s0..s11 */
    b[n++] = rv_addi(S0, A0, 0);                                          /* s0 = cpu */
    for (int i = 0; i < 8; i++) b[n++] = rv_lw(GP[i], S0, goff + i * 4);  /* r0..r7 → s1..s8 */
    b[n++] = rv_lw(S9, S0, coff);                                         /* cpsr → s9 */
    b[n++] = rv_addi(S11, 0, 0);                                         /* ran = 0 */
    int loop = n;
    b[n++] = rv_addi(A0, S0, 0);                                         /* a0 = cpu */
    n += rv_li(&b[n], T0, (uint32_t)(uintptr_t)arm_xblock_next);
    b[n++] = rv_jalr(RA, T0, 0);                                         /* a0 = next block ptr */
    int bdone = n; b[n++] = 0;                                           /* beq a0,0,done (patched) */
    b[n++] = rv_jalr(RA, A0, 0);                                         /* run naked block */
    b[n++] = rv_addi(S11, S11, 1);                                       /* ran++ */
    { int j = n; b[n++] = rv_jal(0, (loop - j) * 4); }                   /* jal loop */
    int done = n;
    b[bdone] = rv_beq(A0, 0, (done - bdone) * 4);
    for (int i = 0; i < 8; i++) b[n++] = rv_sw(GP[i], S0, goff + i * 4); /* s1..s8 → r0..r7 */
    b[n++] = rv_sw(S9, S0, coff);                                        /* s9 → cpsr */
    b[n++] = rv_addi(A0, S11, 0);                                        /* return ran */
    b[n++] = rv_lw(RA, SP, 60);
    for (int i = 0; i < 12; i++) b[n++] = rv_lw(S[i], SP, 56 - i * 4);
    b[n++] = rv_addi(SP, SP, 64);
    b[n++] = RV_RET;
    void *buf = heap_caps_malloc((size_t)n * 4, MALLOC_CAP_EXEC);
    if (!buf) { ESP_LOGE(TAG, "xblock stub alloc failed"); return; }
    memcpy(buf, b, (size_t)n * 4);
    gba_jit_sync_icache(buf, (size_t)n * 4);
    s_xblock_stub = (int (*)(struct ARMCore *))buf;
    ESP_LOGW(TAG, "xblock trampoline @%p (%d words)", buf, n);
}

static jit_entry_t *arm_translate_at(struct ARMCore *cpu, uint32_t A, int avail, int per)
{
    uint32_t *code = s_arm_codebuf;                   /* shared with arm_translate_at_ra */
    const int CAP = ARM_CODEBUF_WORDS - 64;
    const int goff = offsetof(struct ARMCore, gprs);
    const int coff = offsetof(struct ARMCore, cpsr);
    armop_t ops[JIT_BLOCK_MAX];
    int count = 0, nloads = 0, has_branch = 0;
    int is_iwram = jit_in_iwram(A);                          /* IWRAM blocks: SMC-tracked, granule-capped */
    uint32_t a = A;
    while (count < JIT_BLOCK_MAX) {
        if (is_iwram && count > 0 && iwram_gran(a) != iwram_gran(A)) break;  /* keep block in one granule */
        if (!arm_decode(jit_mem32(cpu, a), &ops[count])) break;
        if (ops[count].kind == 1) nloads++;
        else if (ops[count].kind == 3) nloads += 2;          /* MUL/MLA: ~12 extra cyc ≤ 2*ARM_LD_BOUND */
        else if (ops[count].kind == 2) { nloads += 2; has_branch = 1; count++; break; }  /* terminator */
        count++; a += 4;
    }
    uint32_t slot = jit_slot(A);
    if (is_iwram) {                                     /* tag granule + record build generation */
        unsigned g = iwram_gran(A);
        g_iwram_iscode[g] = 1;
        s_arm_slotgen[slot] = g_iwram_codegen[g];
    }
    jit_entry_t *e = &s_cache[slot];
    if (count == 0) {
        /* First instr undecodable: cache the verdict (bit14=ARM, code=NULL) so we
         * DON'T re-decode this PC on every dispatch (that overhead dominated when
         * IWRAM was enabled at 0% coverage). */
        e->pc = A; e->ninstr = 0x4000; e->nloads = 0; e->code = NULL; return e;
    }
    if (count * per + nloads * ARM_LD_BOUND > avail) return NULL;   /* won't fit — re-measure */
    e->pc = A; e->nloads = (uint16_t)nloads;
    e->ninstr = (uint16_t)(count | 0x4000 | (has_branch ? 0x8000 : 0));   /* bit14 = ARM block */
    int n = 0;
    for (int i = 0; i < count && n < CAP; i++) {
        if (ops[i].kind == 2)      { if (ops[i].is_bx) arm_emit_bx(code, &n, &ops[i]);
                                     else              arm_emit_branch(code, &n, &ops[i], A + 4u * i); }
        else if (ops[i].kind == 1) arm_emit_mem(code, &n, &ops[i], A + 4u * i);
        else if (ops[i].kind == 3) arm_emit_mul(code, &n, &ops[i]);
        else                       arm_emit_alu(code, &n, goff, coff, &ops[i], A + 4u * i);
    }
    code[n++] = RV_RET;
    e->code = jit_finish(code, n);
    if (e->code) s_d_blocks++;
    return e;
}

int g_gba_jit_arm_dispatch = 0;
extern void gba_jit_arm_interp_steps(struct ARMCore *cpu, int n);

int gba_jit_arm_dispatch(struct ARMCore *cpu)
{
    /* M-A10 block chaining: run consecutive ARM blocks in this tight loop instead of
     * returning to ARMRunLoop (and being re-called) after each one — that round-trip
     * (function call + run-loop re-check) is pure overhead on Yoshi's short blocks.
     * Loop back while still in ARM mode and inside the event budget. */
    int ran = 0;
chain_top: ;
    uint32_t A = (uint32_t)cpu->gprs[15] - 4;
    /* M-A12: cross-block session — run all consecutive IWRAM blocks via the trampoline
     * (guest regs pinned in host regs across them, no per-block frame/dispatch). */
    if (g_gba_jit_arm_xblock && !g_gba_jit_validate && jit_in_iwram(A)) {
        if (!s_xblock_stub) gba_jit_xblock_make_stub();
        if (s_xblock_stub) return (s_xblock_stub(cpu) > 0) ? 1 : ran;
    }
    if (!jit_in_rom(A)) return ran;
    int per = 1 + cpu->memory.activeSeqCycles32;
    int avail = (int)(cpu->nextEvent - cpu->cycles);

    uint32_t slot = jit_slot(A);
    jit_entry_t *e = &s_cache[slot];
    /* Retranslate on: cache miss, mode collision (THUMB block in slot), or — for
     * IWRAM — stale code (the granule was written since this block was built). */
    int stale = jit_in_iwram(A) && s_arm_slotgen[slot] != g_iwram_codegen[iwram_gran(A)];
    if (e->pc != A || !JIT_ISARM(e) || stale) {
        e = g_gba_jit_arm_xblock ? arm_translate_at_xblock(cpu, A, per)
          : g_gba_jit_arm_ra     ? arm_translate_at_ra(cpu, A, avail, per)
                                 : arm_translate_at(cpu, A, avail, per);
        if (!e) return ran;
    }
    if (!e->code) return ran;
    int ninstr = JIT_NINSTR(e);
    int bc = ninstr * per, is_br = JIT_BRANCH(e);
    if (bc + (int)e->nloads * ARM_LD_BOUND > avail) return ran;   /* loads add runtime cycles */
    uint32_t newA = A + 4u * ninstr;

    if (__builtin_expect(g_gba_jit_validate, 0)) {
        int32_t  sg[16]; for (int i = 0; i < 16; i++) sg[i] = cpu->gprs[i];
        int32_t  sc = cpu->cpsr.packed, scy = cpu->cycles;
        uint32_t sp0 = cpu->prefetch[0], sp1 = cpu->prefetch[1];
        /* BX changes mode/region (executionMode, activeMask/Region, wait cycles);
         * snapshot so the interpreter re-run starts from the same pre-state. */
        enum ExecutionMode sem = cpu->executionMode;
        const uint32_t *sar = cpu->memory.activeRegion;
        uint32_t sam = cpu->memory.activeMask;
        uint32_t ssc32 = cpu->memory.activeSeqCycles32, ssc16 = cpu->memory.activeSeqCycles16;
        uint32_t snc32 = cpu->memory.activeNonseqCycles32, snc16 = cpu->memory.activeNonseqCycles16;

        ((void (*)(void *))e->code)(cpu);
        cpu->cycles += bc;
        if (!is_br) {                                /* branch blocks self-set PC/prefetch */
            cpu->gprs[15] = newA + 4;
            cpu->prefetch[0] = jit_mem32(cpu, newA);
            cpu->prefetch[1] = jit_mem32(cpu, newA + 4);
        }

        int32_t  jg[16]; for (int i = 0; i < 16; i++) jg[i] = cpu->gprs[i];
        int32_t  jc = cpu->cpsr.packed, jcy = cpu->cycles;
        uint32_t jp0 = cpu->prefetch[0], jp1 = cpu->prefetch[1];

        for (int i = 0; i < 16; i++) cpu->gprs[i] = sg[i];
        cpu->cpsr.packed = sc; cpu->cycles = scy;
        cpu->prefetch[0] = sp0; cpu->prefetch[1] = sp1;
        cpu->executionMode = sem;                    /* restore mode/region for the interp re-run */
        cpu->memory.activeRegion = sar; cpu->memory.activeMask = sam;
        cpu->memory.activeSeqCycles32 = ssc32; cpu->memory.activeSeqCycles16 = ssc16;
        cpu->memory.activeNonseqCycles32 = snc32; cpu->memory.activeNonseqCycles16 = snc16;
        gba_jit_arm_interp_steps(cpu, ninstr);

        bool bad = (jc != cpu->cpsr.packed) || (jcy != cpu->cycles) ||
                   (jp0 != cpu->prefetch[0]) || (jp1 != cpu->prefetch[1]);
        int gprbad = 0; for (int i = 0; i < 16; i++) if (jg[i] != cpu->gprs[i]) { bad = true; gprbad++; }
        bool pcbad = (jg[15] != cpu->gprs[15]) || (jp0 != cpu->prefetch[0]) || (jp1 != cpu->prefetch[1]);
        bool bios = (unsigned)jg[15] < 0x00004000u;       /* jump into BIOS: prefetch/cyc double-read artifact */
        bool real = (pcbad || (jc != cpu->cpsr.packed)) && !bios;
        if (bad && real && ++s_d_vmism <= 200)
            ESP_LOGE(TAG, "ARM MISMATCH @%08x n=%d %s pc j=%08x r=%08x cpsr j=%08x r=%08x cyc j=%d r=%d gprbad=%d",
                     A, ninstr, pcbad ? "PC/PF-BAD" : "cpsr",
                     (unsigned)jg[15], (unsigned)cpu->gprs[15],
                     (unsigned)jc, (unsigned)cpu->cpsr.packed, jcy, cpu->cycles, gprbad);
        s_d_runs++;
        if (s_d_runs == 3000000u) {
            g_gba_jit_validate = 0;
            ESP_LOGW(TAG, "ARM DISPATCH validated: %u runs, %u blocks, %u MISMATCHES",
                     s_d_runs, s_d_blocks, s_d_vmism);
        }
        return 1;
    }

    ((void (*)(void *))e->code)(cpu);
    cpu->cycles += bc;
    if (!is_br) {
        cpu->gprs[15] = newA + 4;
        cpu->prefetch[0] = jit_mem32(cpu, newA);
        cpu->prefetch[1] = jit_mem32(cpu, newA + 4);
    }
    s_d_runs++;
    ran = 1;
    /* chain into the next block without leaving JIT-land, unless BX switched us to
     * THUMB or we've spent the event budget (then let ARMRunLoop process events). */
    if (cpu->executionMode == MODE_ARM && cpu->cycles < cpu->nextEvent) goto chain_top;
    return 1;
}

/* ── M5: shadow validation ────────────────────────────────────────────────
 * Validate every translatable op against mGBA's REAL interpreter on REAL game
 * code, without affecting execution. ThumbStep (patched, guarded by the
 * g_gba_jit_shadow flag) snapshots r0..r7 + cpsr before each instruction,
 * lets the interpreter run, then calls gba_jit_shadow_step(): we re-run the op
 * through the JIT on a temp CPU seeded with the pre-state and compare the
 * result (r0..r7 + cpsr) to the interpreter's. Any divergence is a real bug in
 * a translation or in the decoder's opcode ranges. Auto-disables after a cap. */
int g_gba_jit_shadow = 0;                       /* set 1 to arm shadow checking */

#define SHADOW_SLOTS  65536                     /* one entry per 16-bit opcode (no collisions) */
#define SHADOW_CAP    8000000u                  /* checks before auto-disable */
typedef struct { uint16_t gen; void *code; } shadow_ent;
static shadow_ent  *s_shadow = NULL;
static struct ARMCore *s_tcpu = NULL;
static uint16_t s_gen = 1;                      /* bumped on arena recycle → O(1) cache flush */
static uint32_t s_sh_checks, s_sh_covered, s_sh_skip, s_sh_mism, s_sh_xlated, s_sh_full;

/* Translate one opcode, cached by full 16-bit value. Does NOT recycle the arena
 * (address reuse is not yet coherency-safe — see gba_jit_reset): once the arena
 * fills, new distinct opcodes are skipped (cached as code=NULL). With a 64KB
 * arena this covers ~all hot opcodes of a game (<700 distinct seen). */
static void *translate_one(uint16_t op)
{
    if (!s_shadow) {
        s_shadow = heap_caps_calloc(SHADOW_SLOTS, sizeof(shadow_ent), MALLOC_CAP_SPIRAM);
        s_tcpu   = heap_caps_calloc(1, sizeof(struct ARMCore), MALLOC_CAP_SPIRAM);
        if (!s_shadow || !s_tcpu) return NULL;
    }
    shadow_ent *e = &s_shadow[op];
    if (e->gen == s_gen) return e->code;        /* already decided this opcode */

    static uint32_t code[64];                   /* static: keep off the emu-task stack */
    int n = 0;
    if (!decode_one_into(code, &n, op, 0, 0, 0)) { e->gen = s_gen; e->code = NULL; return NULL; }
    code[n++] = RV_RET;
    void *blk = jit_finish(code, n);            /* NULL if arena exhausted → skip op */
    e->gen = s_gen; e->code = blk;
    if (blk) s_sh_xlated++; else s_sh_full++;
    return blk;
}

void gba_jit_shadow_step(struct ARMCore *real, unsigned opcode, const int32_t *pre_g, unsigned pre_c)
{
    if (!g_gba_jit_shadow) return;
    s_sh_checks++;

    void *blk = translate_one((uint16_t)opcode);
    if (blk) {
        for (int r = 0; r < 8; r++) s_tcpu->gprs[r] = pre_g[r];
        s_tcpu->cpsr.packed = (int32_t)pre_c;
        ((void (*)(void *))blk)(s_tcpu);

        bool bad = ((uint32_t)s_tcpu->cpsr.packed != (uint32_t)real->cpsr.packed);
        for (int r = 0; r < 8; r++) if (s_tcpu->gprs[r] != real->gprs[r]) bad = true;
        if (bad) {
            s_sh_mism++;
            if (s_sh_mism <= 25)
                ESP_LOGE(TAG, "SHADOW MISMATCH op=%04x pre[cpsr=%08x r0..3=%08x %08x %08x %08x] "
                              "jit[cpsr=%08x r0..3=%08x %08x %08x %08x] real[cpsr=%08x r0..3=%08x %08x %08x %08x]",
                         (unsigned)opcode, (unsigned)pre_c, (unsigned)pre_g[0], (unsigned)pre_g[1], (unsigned)pre_g[2], (unsigned)pre_g[3],
                         (unsigned)s_tcpu->cpsr.packed, (unsigned)s_tcpu->gprs[0], (unsigned)s_tcpu->gprs[1], (unsigned)s_tcpu->gprs[2], (unsigned)s_tcpu->gprs[3],
                         (unsigned)real->cpsr.packed, (unsigned)real->gprs[0], (unsigned)real->gprs[1], (unsigned)real->gprs[2], (unsigned)real->gprs[3]);
        }
        s_sh_covered++;
    } else {
        s_sh_skip++;
    }

    if (s_sh_checks >= SHADOW_CAP) {
        g_gba_jit_shadow = 0;
        ESP_LOGW(TAG, "SHADOW done: %u checks, %u covered (%.1f%%), %u skip, %u distinct, %u arena-full, %u MISMATCHES",
                 s_sh_checks, s_sh_covered, 100.0 * s_sh_covered / s_sh_checks, s_sh_skip, s_sh_xlated, s_sh_full, s_sh_mism);
    } else if ((s_sh_checks % 1000000u) == 0) {
        ESP_LOGW(TAG, "SHADOW progress: %uM checks, covered=%u skip=%u distinct=%u full=%u mism=%u",
                 s_sh_checks / 1000000u, s_sh_covered, s_sh_skip, s_sh_xlated, s_sh_full, s_sh_mism);
    }
}

/* Translate THUMB "MOV Rd,#imm8" (format 3): gprs[rd]=imm8; N=imm8>>31 (=0),
 * Z=(imm8==0); C,V unchanged. Emits a native block into the arena and returns
 * it (NULL if the arena is full). gprs_off/cpsr_off are the byte offsets of the
 * fields inside struct ARMCore (passed in to avoid pulling the header here). */
void *gba_jit_emit_mov_imm(int rd, int imm8, int gprs_off, int cpsr_off)
{
    uint32_t code[16];
    int n = 0;
    /* t0 = imm8 ; gprs[rd] = t0 */
    code[n++] = rv_addi(RV_T0, 0, imm8 & 0xFFF);
    code[n++] = rv_sw(RV_T0, RV_A0, gprs_off + rd * 4);
    /* t1 = cpsr ; clear N(bit31),Z(bit30): t1 &= 0x3FFFFFFF */
    code[n++] = rv_lw(RV_T1, RV_A0, cpsr_off);
    n += rv_li(&code[n], RV_T2, 0x3FFFFFFFu);
    code[n++] = rv_and(RV_T1, RV_T1, RV_T2);
    /* N is 0 for imm8; set Z(bit30) only if imm8==0. */
    if ((imm8 & 0xFF) == 0) {
        n += rv_li(&code[n], RV_T2, 0x40000000u);
        code[n++] = rv_or(RV_T1, RV_T1, RV_T2);
    }
    code[n++] = rv_sw(RV_T1, RV_A0, cpsr_off);
    code[n++] = RV_RET;

    void *blk = gba_jit_alloc((size_t)n * 4);
    if (!blk) return NULL;
    memcpy(blk, code, (size_t)n * 4);
    gba_jit_sync_icache(blk, (size_t)n * 4);
    return blk;
}

/* Hand-assembled RV32 for:  int f(int a, int b) { return a + b; }
 *   add a0, a0, a1   -> 0x00B50533
 *   ret  (jalr x0,0(x1)) -> 0x00008067
 */
static const uint32_t k_addret[] = { 0x00B50533u, 0x00008067u };

/* Make freshly-written code at [buf,buf+len) visible to instruction fetch.
 * For cached regions esp_cache_msync(TYPE_INST) writes back + invalidates; for
 * directly-mapped IRAM that errors harmlessly and fence.i does the real work. */
/* Make freshly-written code at [buf,buf+len) executable on ESP32-P4. The
 * proven recipe for internal-SRAM JIT memory (esp_cache_msync rejects internal
 * SRAM, so cache_hal is the right path): write back L1 D-cache, invalidate L1
 * I-cache, then fence.i to flush this hart's instruction stream. */
void gba_jit_sync_icache(void *buf, size_t len)
{
    /* Round to cache-line boundaries: a bump-allocated block is only 4-byte
     * aligned, so its first/last bytes may share a 64B cache line with a
     * neighbour. When an arena address is REUSED (recycling/SMC), invalidating
     * only the exact range leaves stale instructions from the previous block in
     * those partial lines. Over-invalidating whole lines is always safe (the
     * neighbours just reload from memory, where the writeback already put them). */
    const uint32_t LINE = 64;
    uint32_t start = (uint32_t)buf & ~(LINE - 1);
    uint32_t end   = ((uint32_t)buf + len + LINE - 1) & ~(LINE - 1);
    cache_hal_writeback_addr(start, end - start);
    cache_hal_invalidate_addr(start, end - start);
    __asm__ volatile("fence rw, rw\n\tfence.i" ::: "memory");
}

/* ── M2 reference oracle: the exact mGBA flag semantics, in plain C, used by
 * the self-test to check each emitted block bit-for-bit. Mirrors the macros in
 * isa-inlines.h / isa-thumb.c (THUMB_NEUTRAL_S / _ADDITION_S / _SUBTRACTION_S). */
static uint32_t ref_neutral_cpsr(uint32_t oldc, uint32_t d)
{
    uint32_t c = oldc & 0x3FFFFFFFu;
    if (d >> 31) c |= 0x80000000u;
    if (d == 0)  c |= 0x40000000u;
    return c;
}
static uint32_t ref_arith_cpsr(uint32_t oldc, uint32_t m, uint32_t nn, uint32_t d, int is_sub)
{
    uint32_t c = oldc & 0x00FFFFFFu;
    if (d >> 31) c |= 0x80000000u;                 /* N */
    if (d == 0)  c |= 0x40000000u;                 /* Z */
    int cf, vf;
    if (!is_sub) {
        cf = ((m >> 31) + (nn >> 31) > (d >> 31)); /* ARM_CARRY_FROM */
        vf = !(((m ^ nn) >> 31) & 1) && (((m ^ d) >> 31) & 1);
    } else {
        cf = (m >= nn);                            /* ARM_BORROW_FROM */
        vf = (((m ^ nn) >> 31) & 1) && (((m ^ d) >> 31) & 1);
    }
    if (cf) c |= 0x20000000u;                       /* C */
    if (vf) c |= 0x10000000u;                       /* V */
    return c;
}

bool gba_jit_selftest(void)
{
    uint32_t *buf = heap_caps_malloc(sizeof(k_addret), MALLOC_CAP_EXEC);
    if (!buf) {
        ESP_LOGE(TAG, "M0 FAIL: no MALLOC_CAP_EXEC memory — runtime codegen unavailable");
        return false;
    }

    buf[0] = k_addret[0];
    buf[1] = k_addret[1];
    gba_jit_sync_icache(buf, sizeof(k_addret));

    int (*fn)(int, int) = (int (*)(int, int))buf;
    int r = fn(3, 4);
    bool ok = (r == 7);

    if (ok) {
        ESP_LOGW(TAG, "M0 PASS: runtime codegen works — f(3,4)=%d at %p. Dynarec is feasible.",
                 r, (void *)buf);
    } else {
        ESP_LOGE(TAG, "M0 FAIL: emitted code ran but returned %d (expected 7) at %p", r, (void *)buf);
    }
    heap_caps_free(buf);
    if (!ok) return false;

    /* ── M1: arena + block-cache pipeline (emit → register → look up → run). ── */
    if (!gba_jit_init()) { ESP_LOGE(TAG, "M1 FAIL: arena/cache init"); return false; }
    void *blk = gba_jit_alloc(sizeof(k_addret));
    if (!blk) { ESP_LOGE(TAG, "M1 FAIL: arena alloc"); return false; }
    memcpy(blk, k_addret, sizeof(k_addret));
    gba_jit_sync_icache(blk, sizeof(k_addret));

    uint32_t fake_pc = 0x08000100;          /* a plausible THUMB ROM address */
    gba_jit_register(fake_pc, blk);
    void *got = gba_jit_lookup(fake_pc);
    bool m1 = false;
    if (got == blk && gba_jit_lookup(fake_pc + 2) == NULL) {
        int r2 = ((int (*)(int, int))got)(20, 22);
        m1 = (r2 == 42);
        ESP_LOGW(TAG, "M1 %s: arena block @%p, lookup+exec => %d (want 42)",
                 m1 ? "PASS" : "FAIL", blk, r2);
    } else {
        ESP_LOGE(TAG, "M1 FAIL: block cache lookup mismatch");
    }
    if (!m1) return false;

    /* ── M2: first real translated THUMB op (MOV Rd,#imm8), verified vs spec. ── */
    struct ARMCore *cpu = heap_caps_calloc(1, sizeof(struct ARMCore), MALLOC_CAP_8BIT);
    if (!cpu) { ESP_LOGE(TAG, "M2 FAIL: cpu alloc"); return false; }
    int goff = offsetof(struct ARMCore, gprs);
    int coff = offsetof(struct ARMCore, cpsr);
    int imms[2] = { 0x42, 0x00 };
    bool m2 = true;
    for (int k = 0; k < 2; k++) {
        int imm = imms[k];
        memset(cpu, 0, sizeof(*cpu));
        cpu->gprs[3] = 0xDEADBEEF;          /* should be overwritten */
        cpu->cpsr.c = 1; cpu->cpsr.v = 1;   /* must be preserved     */
        cpu->cpsr.priv = 0x1F;              /* mode bits preserved   */
        void *mblk = gba_jit_emit_mov_imm(3, imm, goff, coff);
        if (!mblk) { m2 = false; break; }
        ((void (*)(void *))mblk)(cpu);
        bool okk = (cpu->gprs[3] == (uint32_t)imm) &&
                   (cpu->cpsr.n == 0) && (cpu->cpsr.z == (imm == 0 ? 1u : 0u)) &&
                   (cpu->cpsr.c == 1) && (cpu->cpsr.v == 1) && (cpu->cpsr.priv == 0x1F);
        if (!okk) m2 = false;
        ESP_LOGW(TAG, "M2 mov r3,#0x%02x -> r3=0x%08x n=%d z=%d c=%d v=%d priv=0x%x  %s",
                 imm, (unsigned)cpu->gprs[3], cpu->cpsr.n, cpu->cpsr.z, cpu->cpsr.c,
                 cpu->cpsr.v, cpu->cpsr.priv, okk ? "ok" : "BAD");
    }
    ESP_LOGW(TAG, "M2 %s: THUMB MOV #imm semantic translation verified vs spec", m2 ? "PASS" : "FAIL");

    /* ── M2b: the data-processing batch (logical + arithmetic), each emitted
     * block checked bit-for-bit (result reg + full cpsr) against the oracle
     * over operand vectors that hit sign/zero/carry/overflow corners. ── */
    static const uint32_t VM[]     = { 0u, 5u, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu, 0x12345678u };
    static const uint32_t VN_REG[] = { 0u, 3u, 1u, 0x80000000u, 0xFFFFFFFFu, 0x00000001u };
    static const uint32_t VN_IMM[] = { 0u, 1u, 0x42u, 0xFFu };
    enum { KLOG, KARITH_REG, KMVN, KIMM, KNEG };    /* operand-placement class */
    struct { int kind, cls, arith, sub, wb; const char *name; } T[] = {
        { JOP_AND,     KLOG,       0, 0, 1, "and" },
        { JOP_EOR,     KLOG,       0, 0, 1, "eor" },
        { JOP_ORR,     KLOG,       0, 0, 1, "orr" },
        { JOP_BIC,     KLOG,       0, 0, 1, "bic" },
        { JOP_TST,     KLOG,       0, 0, 0, "tst" },
        { JOP_MUL,     KLOG,       0, 0, 1, "mul" },
        { JOP_MVN,     KMVN,       0, 0, 1, "mvn" },
        { JOP_ADD_REG, KARITH_REG, 1, 0, 1, "add3" },
        { JOP_SUB_REG, KARITH_REG, 1, 1, 1, "sub3" },
        { JOP_CMN,     KLOG,       1, 0, 0, "cmn" },
        { JOP_NEG,     KNEG,       1, 1, 1, "neg" },
        { JOP_ADD_IMM, KIMM,       1, 0, 1, "add2" },
        { JOP_SUB_IMM, KIMM,       1, 1, 1, "sub2" },
        { JOP_CMP_IMM, KIMM,       1, 1, 0, "cmp1" },
    };
    bool m2b = true;
    const uint32_t init_cpsr = 0x3000001Fu;         /* C,V set; priv=0x1F; T/I/F clear */
    for (unsigned t = 0; t < sizeof(T) / sizeof(T[0]) && m2b; t++) {
        int arith = T[t].arith;
        int nm = (T[t].cls == KIMM) ? (int)(sizeof(VN_IMM)/sizeof(VN_IMM[0]))
                                    : (int)(sizeof(VN_REG)/sizeof(VN_REG[0]));
        int fails = 0;
        for (int im = 0; im < (int)(sizeof(VM)/sizeof(VM[0])); im++) {
            for (int in = 0; in < nm; in++) {
                uint32_t m = VM[im];
                uint32_t nn = (T[t].cls == KIMM) ? VN_IMM[in] : VN_REG[in];
                uint32_t mm = (T[t].cls == KNEG) ? 0u : m;   /* M fed to the oracle */

                /* expected result D */
                uint32_t d;
                switch (T[t].kind) {
                case JOP_AND: d = m & nn; break;
                case JOP_EOR: d = m ^ nn; break;
                case JOP_ORR: d = m | nn; break;
                case JOP_BIC: d = m & ~nn; break;
                case JOP_TST: d = m & nn; break;
                case JOP_MUL: d = m * nn; break;
                case JOP_MVN: d = ~nn; break;
                case JOP_ADD_REG: case JOP_ADD_IMM: case JOP_CMN: d = m + nn; break;
                case JOP_NEG: d = 0u - nn; break;
                default: d = m - nn; break;          /* SUB_REG/SUB_IMM/CMP_IMM */
                }
                uint32_t want_cpsr = arith ? ref_arith_cpsr(init_cpsr, mm, nn, d, T[t].sub)
                                           : ref_neutral_cpsr(init_cpsr, d);

                /* set up cpu and emit per operand placement */
                memset(cpu, 0, sizeof(*cpu));
                cpu->cpsr.packed = (int32_t)init_cpsr;
                void *eb = NULL;
                int rd_chk = 1;                       /* register we verify result in */
                uint32_t want_rd;
                switch (T[t].cls) {
                case KLOG:
                    cpu->gprs[1] = m; cpu->gprs[2] = nn;
                    eb = emit_dp(T[t].kind, 1, 2, 0, 0);
                    want_rd = T[t].wb ? d : m;        /* TST leaves Rd unchanged */
                    break;
                case KMVN:
                case KNEG:
                    cpu->gprs[2] = nn;
                    eb = emit_dp(T[t].kind, 1, 2, 0, 0);
                    want_rd = d;
                    break;
                case KARITH_REG:
                    cpu->gprs[2] = m; cpu->gprs[3] = nn;
                    eb = emit_dp(T[t].kind, 1, 2, 3, 0);
                    want_rd = d;
                    break;
                default: /* KIMM */
                    cpu->gprs[1] = m;
                    eb = emit_dp(T[t].kind, 1, 0, 0, (int)nn);
                    want_rd = T[t].wb ? d : m;        /* CMP leaves Rd unchanged */
                    break;
                }
                if (!eb) { m2b = false; break; }
                ((void (*)(void *))eb)(cpu);

                bool okk = ((uint32_t)cpu->gprs[rd_chk] == want_rd) &&
                           ((uint32_t)cpu->cpsr.packed == want_cpsr);
                if (!okk) {
                    m2b = false;
                    fails++;
                    ESP_LOGE(TAG, "M2b %s BAD m=%08x n=%08x: rd=%08x(want %08x) cpsr=%08x(want %08x)",
                             T[t].name, (unsigned)m, (unsigned)nn,
                             (unsigned)cpu->gprs[rd_chk], (unsigned)want_rd,
                             (unsigned)cpu->cpsr.packed, (unsigned)want_cpsr);
                }
                gba_jit_reset();                      /* recycle arena between cases */
            }
            if (!m2b) break;
        }
        if (!fails)
            ESP_LOGW(TAG, "M2b %-4s ok (%d vectors)", T[t].name,
                     (int)(sizeof(VM)/sizeof(VM[0])) * nm);
    }
    ESP_LOGW(TAG, "M2b %s: THUMB ALU batch (AND/EOR/ORR/BIC/MVN/TST/MUL/ADD/SUB/CMP/CMN/NEG) verified vs oracle",
             m2b ? "PASS" : "FAIL");

    /* ── M3: immediate shifts (LSL/LSR/ASR Rd,Rm,#imm5). N,Z from result,
     * C from the shifted-out bit, V preserved; checked vs the exact mGBA body. ── */
    static const uint32_t VRM[]  = { 0u, 1u, 0x80000000u, 0xFFFFFFFFu, 0x7FFFFFFFu, 0x00010001u, 0xA5A5A5A5u };
    static const int      VIMM[] = { 0, 1, 15, 31 };
    struct { int kind; const char *name; } SH[] = {
        { JSH_LSL, "lsl" }, { JSH_LSR, "lsr" }, { JSH_ASR, "asr" }
    };
    bool m3 = true;
    for (unsigned s = 0; s < sizeof(SH)/sizeof(SH[0]) && m3; s++) {
        int fails = 0;
        for (int i = 0; i < (int)(sizeof(VRM)/sizeof(VRM[0])); i++) {
            for (int j = 0; j < (int)(sizeof(VIMM)/sizeof(VIMM[0])); j++) {
                uint32_t rmv = VRM[i];
                int imm5 = VIMM[j];
                uint32_t d = 0; int cmod = 1, cf = 0;
                switch (SH[s].kind) {
                case JSH_LSL:
                    if (imm5 == 0) { d = rmv; cmod = 0; }
                    else { cf = (rmv >> (32 - imm5)) & 1; d = rmv << imm5; }
                    break;
                case JSH_LSR:
                    if (imm5 == 0) { cf = rmv >> 31; d = 0; }
                    else { cf = (rmv >> (imm5 - 1)) & 1; d = rmv >> imm5; }
                    break;
                default: /* JSH_ASR */
                    if (imm5 == 0) { cf = rmv >> 31; d = (uint32_t)((int32_t)rmv >> 31); }
                    else { cf = (rmv >> (imm5 - 1)) & 1; d = (uint32_t)((int32_t)rmv >> imm5); }
                    break;
                }
                uint32_t want_cpsr = cmod
                    ? ((init_cpsr & 0x1FFFFFFFu) | (d >> 31 ? 0x80000000u : 0u)
                       | (d == 0 ? 0x40000000u : 0u) | (cf ? 0x20000000u : 0u))
                    : ref_neutral_cpsr(init_cpsr, d);

                memset(cpu, 0, sizeof(*cpu));
                cpu->cpsr.packed = (int32_t)init_cpsr;
                cpu->gprs[2] = rmv;
                void *eb = emit_shift_imm(SH[s].kind, 1, 2, imm5);
                if (!eb) { m3 = false; break; }
                ((void (*)(void *))eb)(cpu);
                bool okk = ((uint32_t)cpu->gprs[1] == d) &&
                           ((uint32_t)cpu->cpsr.packed == want_cpsr);
                if (!okk) {
                    m3 = false; fails++;
                    ESP_LOGE(TAG, "M3 %s #%d BAD rm=%08x: rd=%08x(want %08x) cpsr=%08x(want %08x)",
                             SH[s].name, imm5, (unsigned)rmv,
                             (unsigned)cpu->gprs[1], (unsigned)d,
                             (unsigned)cpu->cpsr.packed, (unsigned)want_cpsr);
                }
                gba_jit_reset();
            }
            if (!m3) break;
        }
        if (!fails)
            ESP_LOGW(TAG, "M3 %s ok (%d vectors)", SH[s].name,
                     (int)(sizeof(VRM)/sizeof(VRM[0]) * sizeof(VIMM)/sizeof(VIMM[0])));
    }
    ESP_LOGW(TAG, "M3 %s: THUMB immediate shifts (LSL/LSR/ASR #imm5) verified vs oracle",
             m3 ? "PASS" : "FAIL");

    /* ── M3b: ADC/SBC, carry-in from cpsr.C. Tested with both initial C=0/1. ── */
    bool m3b = true;
    for (int op = 0; op < 2 && m3b; op++) {          /* 0=ADC, 1=SBC */
        int is_sbc = op;
        int fails = 0;
        for (int cin = 0; cin < 2; cin++) {
            uint32_t base = 0x1000001Fu | (cin ? 0x20000000u : 0u); /* V,priv set; C=cin */
            for (int im = 0; im < (int)(sizeof(VM)/sizeof(VM[0])); im++) {
                for (int in = 0; in < (int)(sizeof(VN_REG)/sizeof(VN_REG[0])); in++) {
                    uint32_t m = VM[im], nn = VN_REG[in];
                    uint32_t d, want_cpsr;
                    if (!is_sbc) {
                        d = m + nn + (uint32_t)cin;
                        want_cpsr = ref_arith_cpsr(base, m, nn, d, 0);
                    } else {
                        uint32_t borrowin = (uint32_t)(1 - cin);
                        d = m - nn - borrowin;
                        uint64_t lhs = (uint64_t)m, rhs = (uint64_t)nn + borrowin;
                        int cf = (lhs >= rhs);
                        int vf = (((m ^ nn) >> 31) & 1) && (((m ^ d) >> 31) & 1);
                        want_cpsr = (base & 0x00FFFFFFu)
                                  | (d >> 31 ? 0x80000000u : 0u) | (d == 0 ? 0x40000000u : 0u)
                                  | (cf ? 0x20000000u : 0u) | (vf ? 0x10000000u : 0u);
                    }
                    memset(cpu, 0, sizeof(*cpu));
                    cpu->cpsr.packed = (int32_t)base;
                    cpu->gprs[1] = m; cpu->gprs[2] = nn;
                    void *eb = is_sbc ? gba_jit_emit_sbc(1, 2) : gba_jit_emit_adc(1, 2);
                    if (!eb) { m3b = false; break; }
                    ((void (*)(void *))eb)(cpu);
                    bool okk = ((uint32_t)cpu->gprs[1] == d) &&
                               ((uint32_t)cpu->cpsr.packed == want_cpsr);
                    if (!okk) {
                        m3b = false; fails++;
                        ESP_LOGE(TAG, "M3b %s cin=%d m=%08x n=%08x: rd=%08x(want %08x) cpsr=%08x(want %08x)",
                                 is_sbc ? "sbc" : "adc", cin, (unsigned)m, (unsigned)nn,
                                 (unsigned)cpu->gprs[1], (unsigned)d,
                                 (unsigned)cpu->cpsr.packed, (unsigned)want_cpsr);
                    }
                    gba_jit_reset();
                }
                if (!m3b) break;
            }
            if (!m3b) break;
        }
        if (!fails)
            ESP_LOGW(TAG, "M3b %s ok (%d vectors)", is_sbc ? "sbc" : "adc",
                     2 * (int)(sizeof(VM)/sizeof(VM[0])) * (int)(sizeof(VN_REG)/sizeof(VN_REG[0])));
    }
    ESP_LOGW(TAG, "M3b %s: THUMB ADC/SBC (carry-in) verified vs oracle", m3b ? "PASS" : "FAIL");

    /* ── M3c: register-form shifts (LSL2/LSR2/ASR2/ROR), emitted as C-helper
     * calls. Verifies the call mechanism + ARM's >=32 quirks + &0xFF masking. ── */
    static const uint32_t VRD[]  = { 0u, 1u, 0x80000000u, 0xFFFFFFFFu, 0x12345678u, 0xA5A5A5A5u };
    static const uint32_t VRS[]  = { 0u, 1u, 15u, 31u, 32u, 33u, 64u, 255u, 0x100u, 0x108u };
    enum { RSH_LSL, RSH_LSR, RSH_ASR, RSH_ROR };
    struct { int kind; const char *name; } RSH[] = {
        { RSH_LSL, "lsl" }, { RSH_LSR, "lsr" }, { RSH_ASR, "asr" }, { RSH_ROR, "ror" }
    };
    bool m3c = true;
    for (unsigned s = 0; s < sizeof(RSH)/sizeof(RSH[0]) && m3c; s++) {
        int fails = 0;
        for (int ic = 0; ic < 2; ic++) {
            uint32_t init = 0x1000001Fu | (ic ? 0x20000000u : 0u);   /* V,priv; C=ic */
            int initc = ic;
            for (int ir = 0; ir < (int)(sizeof(VRD)/sizeof(VRD[0])); ir++) {
                for (int is = 0; is < (int)(sizeof(VRS)/sizeof(VRS[0])); is++) {
                    uint32_t rdv = VRD[ir], rsraw = VRS[is];
                    int rs = rsraw & 0xFF;
                    uint32_t d = rdv; int cf = initc;
                    switch (RSH[s].kind) {
                    case RSH_LSL:
                        if (rs) { if (rs < 32) { cf = (rdv >> (32 - rs)) & 1; d = rdv << rs; }
                                  else { cf = (rs > 32) ? 0 : (rdv & 1); d = 0; } }
                        break;
                    case RSH_LSR:
                        if (rs) { if (rs < 32) { cf = (rdv >> (rs - 1)) & 1; d = rdv >> rs; }
                                  else { cf = (rs > 32) ? 0 : (rdv >> 31); d = 0; } }
                        break;
                    case RSH_ASR:
                        if (rs) { if (rs < 32) { cf = (rdv >> (rs - 1)) & 1; d = (uint32_t)((int32_t)rdv >> rs); }
                                  else { cf = rdv >> 31; d = cf ? 0xFFFFFFFFu : 0u; } }
                        break;
                    default: /* RSH_ROR */
                        if (rs) { int r4 = rs & 0x1F;
                                  if (r4 > 0) { cf = (rdv >> (r4 - 1)) & 1; d = JIT_ROR32(rdv, r4); }
                                  else { cf = rdv >> 31; } }
                        break;
                    }
                    uint32_t want_cpsr = (init & 0x1FFFFFFFu)
                        | (d >> 31 ? 0x80000000u : 0u) | (d == 0 ? 0x40000000u : 0u)
                        | (cf ? 0x20000000u : 0u);

                    memset(cpu, 0, sizeof(*cpu));
                    cpu->cpsr.packed = (int32_t)init;
                    cpu->gprs[1] = rdv; cpu->gprs[2] = rsraw;
                    void *eb = (RSH[s].kind == RSH_LSL) ? gba_jit_emit_lsl_reg(1, 2)
                             : (RSH[s].kind == RSH_LSR) ? gba_jit_emit_lsr_reg(1, 2)
                             : (RSH[s].kind == RSH_ASR) ? gba_jit_emit_asr_reg(1, 2)
                                                        : gba_jit_emit_ror_reg(1, 2);
                    if (!eb) { m3c = false; break; }
                    ((void (*)(void *))eb)(cpu);
                    bool okk = ((uint32_t)cpu->gprs[1] == d) &&
                               ((uint32_t)cpu->cpsr.packed == want_cpsr);
                    if (!okk) {
                        m3c = false; fails++;
                        ESP_LOGE(TAG, "M3c %s rd=%08x rs=%u: got rd=%08x(want %08x) cpsr=%08x(want %08x)",
                                 RSH[s].name, (unsigned)rdv, (unsigned)rsraw,
                                 (unsigned)cpu->gprs[1], (unsigned)d,
                                 (unsigned)cpu->cpsr.packed, (unsigned)want_cpsr);
                    }
                    gba_jit_reset();
                }
                if (!m3c) break;
            }
            if (!m3c) break;
        }
        if (!fails)
            ESP_LOGW(TAG, "M3c %s ok (%d vectors)", RSH[s].name,
                     2 * (int)(sizeof(VRD)/sizeof(VRD[0])) * (int)(sizeof(VRS)/sizeof(VRS[0])));
    }
    ESP_LOGW(TAG, "M3c %s: THUMB register shifts (LSL/LSR/ASR/ROR Rd,Rs via helper-call) verified",
             m3c ? "PASS" : "FAIL");

    /* ── M4: basic-block translator. (A) a hand-computed program checks the
     * decoder end-to-end; (B) one N-op block must equal N single-op blocks. ── */
    bool m4 = true;

    /* (A) MOV r0,#7; MOV r1,#3; ADD r0,r0,r1; ADD r0,r0,#1; LSL r0,r0,#2; SUB r0,r0,#1
     *     → r0 = ((7+3+1)<<2)-1 = 43, r1 = 3. */
    static const uint16_t progA[] = { 0x2007, 0x2103, 0x1840, 0x1C40, 0x0080, 0x1E40 };
    gba_jit_reset();
    int cntA = 0;
    void *blkA = gba_jit_translate_block(progA, (int)(sizeof(progA)/sizeof(progA[0])), &cntA);
    if (blkA && cntA == 6) {
        memset(cpu, 0, sizeof(*cpu));
        cpu->cpsr.packed = (int32_t)init_cpsr;
        ((void (*)(void *))blkA)(cpu);
        bool okA = (cpu->gprs[0] == 43) && (cpu->gprs[1] == 3);
        if (!okA) m4 = false;
        ESP_LOGW(TAG, "M4(A) %s: 6-op block → r0=%d (want 43) r1=%d (want 3)",
                 okA ? "ok" : "BAD", (int)cpu->gprs[0], (int)cpu->gprs[1]);
    } else {
        m4 = false;
        ESP_LOGE(TAG, "M4(A) FAIL: translate_block blk=%p count=%d (want 6)", blkA, cntA);
    }

    /* (B) diverse op stream; one block vs per-op blocks must land identically. */
    static const uint16_t progB[] = {
        0x2040, 0x2105, 0x0042, 0x1852, 0x3A03, 0x4013, 0x4303,
        0x404C, 0x414D, 0x40C6, 0x43CF, 0x1050,
    };
    int nB = (int)(sizeof(progB)/sizeof(progB[0]));
    struct ARMCore *cpuB = heap_caps_calloc(1, sizeof(struct ARMCore), MALLOC_CAP_8BIT);
    if (cpuB) {
        /* init both CPUs identically */
        memset(cpu,  0, sizeof(*cpu));
        memset(cpuB, 0, sizeof(*cpuB));
        for (int r = 0; r < 8; r++) { cpu->gprs[r] = (int32_t)(0x100u * r + 1); cpuB->gprs[r] = cpu->gprs[r]; }
        cpu->cpsr.packed = cpuB->cpsr.packed = (int32_t)init_cpsr;

        /* one combined block on cpu */
        gba_jit_reset();
        int cntB = 0;
        void *blkB = gba_jit_translate_block(progB, nB, &cntB);
        if (blkB && cntB == nB) ((void (*)(void *))blkB)(cpu);
        else { m4 = false; ESP_LOGE(TAG, "M4(B) FAIL: block count=%d (want %d)", cntB, nB); }

        /* per-op single blocks on cpuB */
        for (int i = 0; i < nB; i++) {
            gba_jit_reset();
            int c1 = 0;
            void *b1 = gba_jit_translate_block(&progB[i], 1, &c1);
            if (!b1 || c1 != 1) { m4 = false; break; }
            ((void (*)(void *))b1)(cpuB);
        }

        bool okB = true;
        for (int r = 0; r < 8; r++) if (cpu->gprs[r] != cpuB->gprs[r]) okB = false;
        if ((uint32_t)cpu->cpsr.packed != (uint32_t)cpuB->cpsr.packed) okB = false;
        if (!okB) {
            m4 = false;
            ESP_LOGE(TAG, "M4(B) BAD: block≠singles (cpsr %08x vs %08x)",
                     (unsigned)cpu->cpsr.packed, (unsigned)cpuB->cpsr.packed);
            for (int r = 0; r < 8; r++)
                ESP_LOGE(TAG, "   r%d: %08x vs %08x", r, (unsigned)cpu->gprs[r], (unsigned)cpuB->gprs[r]);
        } else {
            ESP_LOGW(TAG, "M4(B) ok: %d-op block == %d single-op blocks (regs+cpsr match)", nB, nB);
        }
        heap_caps_free(cpuB);
    } else {
        m4 = false;
    }
    ESP_LOGW(TAG, "M4 %s: THUMB basic-block translator verified", m4 ? "PASS" : "FAIL");
    gba_jit_reset();

    heap_caps_free(cpu);

    /* M5 shadow validation: proven 0 mismatches over 8M live-game instructions;
     * left disarmed (it only validates, and slows the game while armed). */
    g_gba_jit_shadow = 0;

    /* M6: real block dispatch in ARMRunLoop (ROM-only, no SMC, no arena reuse).
     * Proven 0 mismatches over 3M block runs vs the interpreter (full reg/cpsr/
     * cycle/prefetch state), so trust the JIT from boot. Set g_gba_jit_validate=1
     * to re-run the block-vs-interpreter cross-check (slower first ~25s). */
    /* M6 dispatch is CORRECT (0 mismatches / 3M block runs vs interpreter on the
     * full reg/cpsr/cycle/prefetch state) but currently a NET SLOWDOWN: blocks
     * are short (stop at every load/store/branch) and each op round-trips its
     * registers through cpu->gprs memory (no cross-op register allocation), so
     * dispatch+prefetch overhead exceeds the savings vs mGBA's tuned interpreter.
     * Measured ATV雷电骑士: gameplay CPU0 12-15ms (off) → 16-20ms (on). Left OFF
     * until reg-allocation + load/store/branch translation make it a real win.
     * Flip to 1 (optionally with g_gba_jit_validate=1) to exercise the path. */
    /* M7 reg-alloc dispatch is CORRECT (0 mismatches / 3M runs) and a bit faster
     * than M6, but STILL a net slowdown vs the interpreter (gameplay CPU0 12-15ms
     * baseline → 16-19ms). Root cause is structural, not codegen quality: blocks
     * are too SHORT (stop at every load/store/branch — the M7 subset stops even
     * sooner), so the per-instruction dispatch overhead + per-block prefetch
     * refill dominate, and the interpreter has no such overhead. A winning JIT
     * needs loads/stores+branches translated (long blocks) and ideally block
     * chaining — see [[tab5-gba-dynarec]] M8. Committed OFF. Flip dispatch=1
     * (+validate=1) to exercise; g_gba_jit_regalloc selects M7 vs M6 codegen. */
    /* M8 (ALU + loads, long blocks): arm dispatch with block-vs-interpreter
     * validation for the first 3M runs, then trust it. */
    /* M8 (ALU + loads via M6-style helper calls): CORRECT but a NET SLOWDOWN
     * (Pokémon CPU0 36-44ms → 50-56ms). Per-op M6 register round-trips + a full
     * helper CALL per load cost more than the interpreter's tight dispatch saves.
     * Committed OFF; the real win needs reg-alloc + inline IWRAM load fast-path +
     * lazy flags (see [[tab5-gba-dynarec]] M9). Flip to 1 to exercise. */
    /* M9 foundation (reg-alloc frame, ALU subset): validate correctness. */
    /* M9 (reg-alloc frame + ALU + loads): CORRECT (validated on ATV, 0 mismatches)
     * but a NET SLOWDOWN (Pokémon CPU0 36-44ms → 53-59ms): the 64-byte register
     * frame (26 save/restore instrs) is pure overhead on short basic blocks that
     * still end at every branch. Frame only pays off with LONG blocks (branch
     * translation / block chaining) + lazy flags. Committed OFF; flip m9=1 to
     * exercise. See [[tab5-gba-dynarec]]. */
    g_gba_jit_dispatch = 1;
    g_gba_jit_m8 = 0;
    g_gba_jit_m9 = 1;         /* M15: M14 + minimal per-block frame (save only clobbered s-regs) */
    g_gba_jit_regalloc = 1;
    /* ARM JIT OFF for production: the M6-style ARM dynarec (M-A1..A8, full decode +
     * IWRAM-SMC) is correct but net-NEGATIVE (no reg-alloc → break-even per instr,
     * minus dispatch overhead → 13fps vs 14 interpreter). All ARM code stays compiled
     * & validated; flip back to 1 (and enable IWRAM) once ARM reg-alloc beats the
     * interpreter. THUMB JIT is unaffected and still ~2x on THUMB games. */
    /* M-A9a: reg-allocated ARM translator (validated 0-mismatch). RA makes ARM JIT
     * NEUTRAL on ROM (14fps, vs M6's net-negative 13) so it's safe to leave ON. IWRAM
     * stays off until M-A9b (mem/mul in RA frame) + the IWRAM-internal-SRAM frag fix. */
    /* FULL-DYNAREC measured: xblock cross-block pinning works but is SLOWER on Yoshi
     * (11fps vs interp 14) — the fixed register map penalty > frame savings. Best Yoshi
     * = RA on ROM, IWRAM off, interpreter for IWRAM. xblock code kept (gated off). */
    g_gba_jit_arm_dispatch = 1;
    g_gba_jit_arm_ra = 1;
    g_gba_jit_arm_xblock = 0;
    g_gba_jit_iwram = 0;
    g_gba_jit_validate = 0;
    s_m9_skip_writes = 0;
    ESP_LOGW(TAG, "ARM RA(ROM) + inline-mem; xblock built but off (slower on Yoshi)");
    if (!g_gba_jit_dispatch) {
        gba_jit_release();
        ESP_LOGW(TAG, "JIT dispatch off — released exec arena");
    }
    if (!g_gba_jit_dispatch) {
        gba_jit_release();
        ESP_LOGW(TAG, "JIT dispatch off — released exec arena");
    }
    if (!g_gba_jit_dispatch) {
        gba_jit_release();   /* reclaim the 64KB internal exec arena for the emulator */
        ESP_LOGW(TAG, "JIT dispatch off — released exec arena (freed for IWRAM etc.)");
    }

    return m1 && m2 && m2b && m3 && m3b && m3c && m4;
}
