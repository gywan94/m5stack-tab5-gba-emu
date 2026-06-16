"""
ARM7TDMI + THUMB decoder.

We decode every ARM and THUMB instruction into one of the unified forms in
`Insn`. The translator then walks `Insn` and emits RV32 code, so we have a
single place for ARM/THUMB semantic differences (bank switching in ARM,
immediate-7 rotates, THUMB high registers, etc.).

This module is decode-only — it does NOT execute the instruction.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from enum import IntEnum, auto
from typing import List, Optional


class Mode(IntEnum):
    """ARM processor mode — drives register bank selection."""
    USER = 0b10000
    FIQ  = 0b10001
    IRQ  = 0b10010
    SVC  = 0b10011
    ABT  = 0b10111
    UND  = 0b11011
    SYS  = 0b11111  # == USER but privileged


# 16 general-purpose registers visible in USER/SYS mode.
# In FIQ there are 5 extra banked regs (r8_fiq..r14_fiq); in other privileged
# modes r13/r14 are banked. The translator must allocate and bank-switch these.
@dataclass
class RegFile:
    # Current bank (depends on cpsr.mode)
    r: List[int] = field(default_factory=lambda: [0] * 16)
    # Banked
    r8_fiq: int = 0
    r9_fiq: int = 0
    r10_fiq: int = 0
    r11_fiq: int = 0
    r12_fiq: int = 0
    r13_fiq: int = 0
    r14_fiq: int = 0
    r13_svc: int = 0
    r14_svc: int = 0
    r13_abt: int = 0
    r14_abt: int = 0
    r13_irq: int = 0
    r14_irq: int = 0
    r13_und: int = 0
    r14_und: int = 0
    # SPSRs (saved program status registers) per privileged mode
    spsr_fiq: int = 0
    spsr_svc: int = 0
    spsr_abt: int = 0
    spsr_irq: int = 0
    spsr_und: int = 0


# ─── Unified instruction forms ───────────────────────────────────────────

class Form(IntEnum):
    UNDEF        = auto()
    NOP          = auto()
    # Data processing (imm or reg): Rd = Rn op Op2; sets flags if S bit
    DP           = auto()
    # Multiply family
    MUL          = auto()
    MLA          = auto()
    UMULL        = auto()
    UMLAL        = auto()
    SMULL        = auto()
    SMLAL        = auto()
    # Load/store
    LDR          = auto()
    LDRB         = auto()
    LDRH         = auto()
    LDRSB        = auto()
    LDRSH        = auto()
    STR          = auto()
    STRB         = auto()
    STRH         = auto()
    # Load/store multiple
    LDM          = auto()
    STM          = auto()
    # Branch
    B            = auto()
    BL           = auto()
    BX           = auto()
    BLX          = auto()      # both ARM BLX and THUMB BLX(1) variants
    # THUMB long branch halves — translator must pair them.
    BLX_HI       = auto()      # first half of BL/BLX(1): LR = PC+4 + (H<<22)+(imm11<<1)
    BLX_LO       = auto()      # second half: target = LR + (imm11<<1), LR = (pc+2)|1
    # Status register
    MRS          = auto()
    MSR           = auto()
    # Exception / software interrupt
    SWI           = auto()
    # CPSR<->SPSR transfer (only set when cpsr flags manipulated explicitly)
    CPSR_SET     = auto()
    # Unconditional (no equivalent on GBA — for completeness)
    UNCOND       = auto()
    # Halfword data transfer / swap (older ARM; not on GBA but harmless)
    SWP          = auto()


class Op(IntEnum):
    """ARM ALU operator (matches the encoding in bits 24..21 with I=0)."""
    AND = 0x0
    EOR = 0x1
    SUB = 0x2
    RSB = 0x3
    ADD = 0x4
    ADC = 0x5
    SBC = 0x6
    RSC = 0x7
    TST = 0x8
    TEQ = 0x9
    CMP = 0xA
    CMN = 0xB
    ORR = 0xC
    MOV = 0xD
    BIC = 0xE
    MVN = 0xF


# Operand kinds. Most data-processing operands are either a 32-bit immediate
# (after the ARM rotate-right-by-even-amount trick) or a shifted register.
@dataclass
class Op2Imm:
    value: int
    rotate: int = 0   # already-applied rotate amount (for diagnostics)

@dataclass
class Op2Reg:
    rm: int
    shift_kind: int   # 0=LSL,1=LSR,2=ASR,3=ROR
    shift_imm: int    # constant shift
    shift_reg: Optional[int] = None  # if non-None, register-form shift


# ─── Condition codes (ARM mode) ──────────────────────────────────────────

CC_ALWAYS = 0xE
CC_EQ = 0x0
CC_NE = 0x1
CC_CS = 0x2   # aka CC_HS
CC_CC = 0x3   # aka CC_LO
CC_MI = 0x4
CC_PL = 0x5
CC_VS = 0x6
CC_VC = 0x7
CC_HI = 0x8
CC_LS = 0x9
CC_GE = 0xA
CC_LT = 0xB
CC_GT = 0xC
CC_LE = 0xD

CC_NAMES = {
    CC_ALWAYS: "al", CC_EQ: "eq", CC_NE: "ne", CC_CS: "cs", CC_CC: "cc",
    CC_MI: "mi", CC_PL: "pl", CC_VS: "vs", CC_VC: "vc", CC_HI: "hi",
    CC_LS: "ls", CC_GE: "ge", CC_LT: "lt", CC_GT: "gt", CC_LE: "le",
}


# ─── Instruction envelope (Insn) ──────────────────────────────────────────

@dataclass
class Insn:
    form: Form
    pc: int                         # guest PC of this instruction
    raw: int                        # raw 32-bit (ARM) or 16-bit word (THUMB)
    is_thumb: bool

    # ARM condition code (only meaningful for ARM instructions). The decoder
    # always fills this in (CC_ALWAYS=0xE for unconditional); the translator
    # uses it to emit a predicated body.
    cond: int = CC_ALWAYS

    # Most forms use these:
    rd: int = 0
    rn: int = 0
    op2: object = None              # Op2Imm | Op2Reg | None
    op: Op = Op.ADD
    sets_flags: bool = False
    writeback: bool = False         # 'W' bit on LDM/STM / '!' on addr modes

    # Branches
    target: int = 0
    target_is_reg: bool = False     # True if BX/BLX with register target

    # Multiply family
    rs: int = 0
    rm: int = 0
    ra: int = 0                     # MLA / SMLAL accumulator

    # LDM/STM
    reg_list: int = 0               # 16-bit mask
    psr_load: bool = False          # LDM with '^' (load CPSR/SPSR)
    s_bit_in_reg_list: bool = False # for STM with S=1 (user bank in priv mode)

    # LDR/STR addressing: we collapse to {base, offset, U, P, W, B?, H?}
    # but since we already have form, we just keep:
    addr_base: int = 0              # rn
    addr_offset: int = 0            # 12-bit immediate or register-shifted
    addr_offset_reg: bool = False   # True if offset is register
    addr_pre_indexed: bool = True   # P bit (False = post-indexed)
    addr_add: bool = True           # U bit
    # 'S' (force user bank) on LDR/STR — rarely used
    addr_force_user: bool = False

    # MSR/MRS
    msr_field_mask: int = 0         # 4-bit field mask for MSR
    msr_value_imm: bool = False
    msr_value: int = 0              # if msr_value_imm else rm
    msr_to_spsr: bool = False       # True if SPSR_CXSF, False if CPSR_CXSF
    mrs_to_rd: int = 0

    # SWI
    swi_comment: str = ""
    swi_number: int = 0

    # Diagnostics
    notes: str = ""


def arm_expand_imm(imm8: int, rotate_imm: int) -> int:
    """ARM immediate operand expansion: (imm8 ROR (rotate_imm*2)).

    ARM semantics: the 8-bit immediate occupies the LOWEST byte of a 32-bit
    word, then the WHOLE word is rotated right by (rotate_imm * 2) bits
    (modulo 32). So:
        imm8 = 0xFF, rotate = 12  →  ROR 24
            word = 0x000000FF
            ROR 24 = 0xFF000000
    """
    r = (rotate_imm * 2) & 31
    v = imm8 & 0xFF
    if r == 0:
        return v
    v32 = v  # treated as the lowest 8 bits of a 32-bit word
    # ROR r = (v << r) | (v >> (32-r))
    return (((v32 << r) | (v32 >> (32 - r))) & 0xFFFFFFFF)


# ─── Public decode entry points ──────────────────────────────────────────

def decode_arm(word: int, pc: int) -> Insn:
    """Decode one 32-bit ARM instruction at the given guest PC."""
    cond = (word >> 28) & 0xF
    # Cond is now a first-class field on the Insn: the translator uses it to
    # emit a `b<invert><cond> skip_label` around the body for non-AL
    # instructions. The decode layer does NOT short-circuit never-true
    # conditions (e.g. CC_NV) because real GBA code never encodes those.
    if cond not in (CC_EQ, CC_NE, CC_CS, CC_CC, CC_MI, CC_PL, CC_VS, CC_VC,
                    CC_HI, CC_LS, CC_GE, CC_LT, CC_GT, CC_LE, CC_ALWAYS):
        # An invalid cond (0b1111 = NV on some cores, but not on GBA).
        # Treat as UNDEF to avoid surprises.
        return Insn(Form.UNDEF, pc, word, False,
                    cond=cond, notes=f"invalid cond=0x{cond:x}")

    # Bits 27..25 classify the major instruction family
    b27_25 = (word >> 25) & 0x7

    # ── Branch (B/BL) — bits 27..25 = 101 ─────────────────────────────
    # ARM branch encoding: cond_101L_imm24. The L bit distinguishes B vs
    # BL. This must be detected BEFORE the halfword transfer check (which
    # uses bit 4 = 1 in the same 27..25 = 000 space) and the DP/PSR
    # transfer dispatcher.
    if (word & 0x0E000000) == 0x0A000000:
        return _decode_arm_b_bl(word, pc, cond)

    # ── Multiply / extra (cond 00x / cond 0111) ────────────────────────
    if (word & 0x0FC000F0) == 0x00000090:
        # Multiply (MUL/MLA): cond 0000 00AS Rd Rn Rs 1001 Rm
        # NOTE: ARMv4 MUL/MLA uses Rd in bits 19..16 and Rn (the
        # accumulator for MLA) in bits 15..12. We translate so the
        # translator sees Rd in `rd` and Rn in `rn`.
        s = (word >> 20) & 1
        rd = (word >> 16) & 0xF
        rn = (word >> 12) & 0xF
        rs = (word >> 8)  & 0xF
        rm = word & 0xF
        if (word >> 21) & 1:
            return Insn(Form.MLA, pc, word, False, cond=cond,
                        rd=rd, rn=rn, rs=rs, rm=rm,
                        sets_flags=bool(s))
        return Insn(Form.MUL, pc, word, False, cond=cond,
                    rd=rd, rn=0, rs=rs, rm=rm,
                    sets_flags=bool(s))
    if (word & 0x0FC000F0) == 0x00800090:
        # Unsigned multiply long family (U=0, A=0)
        return _decode_mull(word, pc, signed=False, cond=cond)
    if (word & 0x0FC000F0) == 0x00C00090:
        # Signed multiply long family (U=1, A=0)
        return _decode_mull(word, pc, signed=True, cond=cond)

    # ── Data processing / misc ───────────────────────────────────────
    # bits 27..26 = 00 → data processing / PSR transfer / branch / misc
    # bit 25 = 1 → immediate operand (also valid)
    # We then dispatch into the more specific decoders.
    if ((word >> 26) & 0x3) == 0x0:
        return _decode_arm_dp_or_branch(word, pc, cond)

    # ── Single data transfer (LDR/STR) ──────────────────────────────
    if ((word >> 26) & 0x3) == 0x1:  # bits 27..26 = 01
        return _decode_arm_ldr_str(word, pc, cond)

    # ── Block data transfer (LDM/STM) ──────────────────────────────
    if ((word >> 25) & 0x7) == 0x4:  # bits 27..25 = 100
        return _decode_arm_ldm_stm(word, pc, cond)

    # ── SWI ────────────────────────────────────────────────────────
    if ((word >> 24) & 0xF) == 0xF:
        return Insn(Form.SWI, pc, word, False, cond=cond,
                    swi_number=word & 0x00FFFFFF)

    # ── Coprocessor / SWP / others — punt for now ─────────────────
    return Insn(Form.UNDEF, pc, word, False, cond=cond,
                notes=f"undecoded ARM word=0x{word:08x}")


def decode_thumb(hword: int, pc: int) -> Insn:
    """Decode one 16-bit THUMB instruction at the given guest PC (THUMB mode)."""
    # Dispatch by the top 4 bits (ARM7TDMI THUMB format table).
    top4 = (hword >> 12) & 0xF
    if top4 == 0x0:
        return _decode_thumb_000(hword, pc)               # Format 1: shift / add-sub
    if top4 == 0x1:
        return _decode_thumb_001(hword, pc)               # Format 2: add/sub (3-bit imm)
    if top4 == 0x2:
        return _decode_thumb_001(hword, pc)               # Format 3: MOV (top4=0010) imm8
    if top4 == 0x3:
        return _decode_thumb_001(hword, pc)               # Format 3 (top4=0011): CMP/ADD/SUB imm8
    if top4 == 0x4:
        # Sub-dispatch within top4=4:
        #   0100 0000 00xx (0x4000-0x43FF): format 4 ALU
        #   0100 0001 xxxx (0x4400-0x47FF): format 5 hi-reg + BX/BLX
        #   0100 1xxx xxxx (0x4800-0x4FFF): format 6/7/8 — bit 10 splits:
        #     bit 10=0: format 6 (literal pool, 0100 1 0 Rd imm8)
        #     bit 10=1: format 7/8 (load/store with reg offset)
        if (hword & 0xFC00) == 0x4000:
            return _decode_thumb_dp(hword, pc)
        if (hword & 0xFF00) == 0x4700 and (hword & 0x0078) == 0:
            return _decode_thumb_bx(hword, pc, link=False)
        if (hword & 0xFF00) == 0x4F00 and (hword & 0x0078) == 0:
            return _decode_thumb_bx(hword, pc, link=True)
        if (hword & 0xF800) == 0x4800:
            # bits 15..11 = 01001 → format 6 literal pool
            return _decode_thumb_lit(hword, pc)
        if (hword & 0xF800) == 0x4C00:
            # bits 15..11 = 01011 → format 7/8 (load/store with reg offset)
            return _decode_thumb_ls(hword, pc)
        if (hword & 0xF800) == 0x5000:
            # bits 15..12 = 0101 → format 8 (load/store with imm offset)
            return _decode_thumb_lsh(hword, pc)
        # Default: format 5 hi-reg
        return _decode_thumb_high_reg(hword, pc)
    if top4 == 0x5:
        return _decode_thumb_lit(hword, pc)               # Format 6: PC-rel literal pool
    if top4 == 0x6:
        return _decode_thumb_ls(hword, pc)                # Format 7: load/store single
    if top4 == 0x7:
        return _decode_thumb_lsh(hword, pc)               # Format 8: load/store hword / imm offset
    if top4 == 0x8:
        # Format 9: load/store with immediate offset. Some of these
        # collide with formats 10/11 — re-dispatch based on bits 11..9.
        # 1000 0 00x = LDR/STR word; 1000 0 01x = LDR/STR byte; etc.
        # For first cut we use the same handler as format 7.
        return _decode_thumb_lsh(hword, pc)
    if top4 == 0x9:
        return _decode_thumb_lsspr(hword, pc)             # Format 10: SP-relative LDR/STR
    if top4 == 0xA:
        return _decode_thumb_add_pc_sp(hword, pc, sp=False)  # Format 11: ADD to PC
    if top4 == 0xB:
        # Format 12: ADD to SP (bits 11..8 = 0000/0001) or PUSH/POP
        # (bits 11..9 = 110/111). For first cut we only decode ADD to SP.
        return _decode_thumb_add_pc_sp(hword, pc, sp=True)
    if top4 == 0xC:
        return _decode_thumb_lsm(hword, pc)               # Format 13/14: LDM/STM
    if top4 == 0xD:
        return _decode_thumb_b_swi(hword, pc)             # Format 15: cond branch / SWI
    if top4 in (0xE, 0xF):
        return _decode_thumb_b_bl(hword, pc)              # Format 16/17/18/22
    return Insn(Form.UNDEF, pc, hword, True,
                notes=f"undecoded THUMB hword=0x{hword:04x}")


# ─── ARM decoding helpers ───────────────────────────────────────────────

def _decode_arm_dp_or_branch(word: int, pc: int, cond: int = CC_ALWAYS) -> Insn:
    b27_26 = (word >> 26) & 0x3
    b25    = (word >> 25) & 0x1

    # Halfword / signed transfer (ARMv5+ / GBA extension). Encoded in
    # the LDR/STR space: bit 22 = 1, bit 4 = 1. The LDR/STR dispatcher
    # at the top of decode_arm can't see this because bits 27..26 = 00
    # here, so it falls into the DP path. We catch it before the
    # regular DP dispatch.
    if (word & 0x00400010) == 0x00400010:
        return _decode_arm_ldr_str(word, pc, cond)

    # Branch (B/BL) when bits 27..25 = 101
    if (word & 0x0E000000) == 0x0A000000:
        return _decode_arm_b_bl(word, pc, cond)

    # PSR transfer / MRS / MSR — discriminator-based detection. Both share
    # bits 27..25 = 000 with regular DP, but they're picked out by the
    # 0xF/0xF markers in the operand fields:
    #   MRS:    cond 00010 R 0 1111 0000 Rd 0000 0000
    #           bits 19..16 = 0xF AND bits 11..0 = 0
    #   MSR reg:  cond 00010 R 1 mask 1111 Rm
    #           bits 15..12 = 0xF (SBO marker for Rm)
    #           BUT bits 7..4 != 1 (BX magic) AND bits 7..4 != 3 (BLX magic)
    #           (i.e., not 0x1, 0x3, 0x5, 0x7, 0x9, 0xB, 0xD, 0xF)
    #   MSR imm:  cond 00110 R 1 mask rotate imm8
    #           bit 25 = 1 (I=1) AND bit 24 = 1 (PSR marker)
    # The b27_21 discriminator rules out TST/TEQ/CMP/CMN which have the
    # same top-7 bits but no 0xF marker.
    b27_21 = (word >> 21) & 0x7F
    if b27_21 in (0x08, 0x0A) and ((word >> 16) & 0xF) == 0xF and (word & 0xFFF) == 0:
        # MRS
        return _decode_arm_mrs_msr(word, pc, cond)
    if b27_21 in (0x09, 0x0B) and ((word >> 12) & 0xF) == 0xF:
        # MSR register. The bits 7..4 region holds the Rm field plus
        # optional shift. For BX/BLX (bits 7..4 = 0x1 or 0x3) the upper
        # bits of that field are 1 or 3 — which IS in the legal shift
        # range. We disambiguate by checking that bits 11..8 (the shift
        # amount field in MSR reg) is NOT 0xF (which is the BX/BLX
        # magic pattern: 1111 shift + 0001/0011 Rm-magic).
        if ((word >> 8) & 0xF) != 0xF:
            return _decode_arm_mrs_msr(word, pc, cond)
    if b27_21 in (0x19, 0x1B) and ((word >> 16) & 0xF) != 0:
        # MSR immediate. b27_21 = 0x19/0x1B is shared with TEQ (op=9,
        # b27_21 = 0x19) and CMN (op=B, b27_21 = 0x1B). The discriminator is
        # the mask field (bits 19..16): MSR imm must have at least one bit
        # set in the mask (otherwise it's a no-op), while TEQ/CMN put Rn
        # there which is usually 0 for R0 tests.
        return _decode_arm_mrs_msr(word, pc, cond)
    # BX Rm
    if (word & 0x0FFFFFF0) == 0x012FFF10:
        return Insn(Form.BX, pc, word, False, cond=cond,
                    target_is_reg=True, rn=word & 0xF)
    if (word & 0x0FFFFFF0) == 0x012FFF30:
        return Insn(Form.BLX, pc, word, False, cond=cond,
                    target_is_reg=True, rn=word & 0xF)
    if (word & 0x0F000000) == 0x01600000:
        # CLZ / BLX(2) — on ARM7TDMI, BLX(2) is "BLX label" with H bit set
        h = (word >> 5) & 1
        imm24 = word & 0x00FFFFFF
        if (word & 0x0FFFFFFF) == 0x01600000 and h:
            return Insn(Form.UNDEF, pc, word, False, cond=cond,
                        notes="CLZ not implemented")
        # BLX imm
        target = pc + 8 + (imm24 << 2)  # +8 because ARM pipeline
        if h:
            target |= 1   # bit 0 = 1 forces THUMB mode
        return Insn(Form.BLX, pc, word, False, cond=cond,
                    target_is_reg=False, target=target & 0xFFFFFFFF)

    # Data processing: ignore bit 25 (PSR transfer) and bit 4 (force user bank
    # for register-form shift); both are privileged-mode tricks not used by
    # game code. Bit 4 is the SBO for register-form shifts — we treat it as
    # a forced "user bank" bit and stash it in addr_force_user for the
    # translator to honor when the shift base is R15.
    return _decode_arm_dp(word, pc, cond)


def _decode_arm_dp(word: int, pc: int, cond: int = CC_ALWAYS) -> Insn:
    I = (word >> 25) & 1
    op = (word >> 21) & 0xF
    S  = (word >> 20) & 1
    rn = (word >> 16) & 0xF
    rd = (word >> 12) & 0xF
    op2_raw = word & 0xFFF

    if I == 0:
        # Register / shifted register
        rm = op2_raw & 0xF
        shift_imm = (op2_raw >> 7) & 0x1F
        shift_kind = (op2_raw >> 5) & 0x3
        rs = (op2_raw >> 8) & 0xF
        # rs != 0 → register-form shift; rs == 0 → immediate shift (handled here)
        if rs != 0:
            op2 = Op2Reg(rm=rm, shift_kind=shift_kind, shift_imm=0, shift_reg=rs)
        else:
            # LSR #0 and ASR #0 are special: amount = 32
            if shift_kind == 0:    # LSL #0  → no shift
                op2 = Op2Reg(rm=rm, shift_kind=0, shift_imm=0)
            elif shift_kind == 1:  # LSR
                op2 = Op2Reg(rm=rm, shift_kind=1, shift_imm=shift_imm or 32)
            elif shift_kind == 2:  # ASR
                op2 = Op2Reg(rm=rm, shift_kind=2, shift_imm=shift_imm or 32)
            else:                  # ROR
                if shift_imm == 0:  # RRX
                    op2 = Op2Reg(rm=rm, shift_kind=4, shift_imm=1)  # RRX is ROR #1 with C in
                else:
                    op2 = Op2Reg(rm=rm, shift_kind=3, shift_imm=shift_imm)
    else:
        # Immediate
        rotate_imm = (op2_raw >> 8) & 0xF
        imm8 = op2_raw & 0xFF
        value = arm_expand_imm(imm8, rotate_imm)
        op2 = Op2Imm(value=value, rotate=rotate_imm * 2)

    # Special handling: MOV/ MVN write to rd only (no rn).
    # TST/ TEQ/ CMP/ CMN only set flags (no rd write).
    # For everything else, result goes to rd.

    insn = Insn(Form.DP, pc, word, False, cond=cond,
                rd=rd, rn=rn, op2=op2, op=Op(op),
                sets_flags=bool(S))
    return insn


def _decode_arm_b_bl(word: int, pc: int, cond: int = CC_ALWAYS) -> Insn:
    L = (word >> 24) & 1
    imm24 = word & 0x00FFFFFF
    # Sign-extend 24-bit offset, multiply by 4, add PC+8 (pipeline offset)
    offset = (imm24 - (1 << 24)) if (imm24 & (1 << 23)) else imm24
    target = (pc + 8 + offset * 4) & 0xFFFFFFFF
    return Insn(Form.BL if L else Form.B, pc, word, False, cond=cond, target=target)


def _decode_arm_mrs_msr(word: int, pc: int, cond: int = CC_ALWAYS) -> Insn:
    # ARMv4 PSR transfer encoding:
    #   MRS:  cond 00010 R15 0 0000 Rd 0000 0000
    #   MSR reg:  cond 00010 1 0 R mask 1111 Rm
    #   MSR imm:  cond 00010 1 1 R mask rotate imm8
    # Decoding: bit 22 = 0 → MRS; bit 22 = 1 → MSR.
    # For MRS, bit 21 (R) = 0 → CPSR, 1 → SPSR.
    # For MSR, bit 21 (R) = 0 → CPSR, 1 → SPSR.
    bit22 = (word >> 22) & 1
    bit21 = (word >> 21) & 1
    # For MRS, R bit (bit 22) selects SPSR. For MSR, the same bit
    # selects the destination PSR. (See ARMv7 ARM, B9.3.1 / B9.3.4.)
    psr = bit22
    if bit21 == 0:
        # MRS (or MSR with Rm, depending on bit pattern). The
        # discriminator is bits 19..16 == 1111: 1111 means MRS, anything
        # else means MSR.
        if ((word >> 16) & 0xF) == 0xF:
            rd = (word >> 12) & 0xF
            return Insn(Form.MRS, pc, word, False, cond=cond,
                        mrs_to_rd=rd, msr_to_spsr=bool(psr),
                        notes=("SPSR " if psr else "CPSR "))
        # MSR register form
        rm = word & 0xF
        mask = (word >> 16) & 0xF
        return Insn(Form.MSR, pc, word, False, cond=cond,
                    msr_to_spsr=bool(psr), msr_value_imm=False,
                    msr_value=rm, msr_field_mask=mask,
                    notes=("SPSR_" if psr else "CPSR_"))
    # bit21 = 1: MSR with immediate
    I = (word >> 25) & 1
    mask = (word >> 16) & 0xF
    if I == 0:
        rm = word & 0xF
        return Insn(Form.MSR, pc, word, False, cond=cond,
                    msr_to_spsr=bool(psr), msr_value_imm=False,
                    msr_value=rm, msr_field_mask=mask,
                    notes=("SPSR_" if psr else "CPSR_"))
    rotate = (word >> 8) & 0xF
    imm8 = word & 0xFF
    value = arm_expand_imm(imm8, rotate)
    return Insn(Form.MSR, pc, word, False, cond=cond,
                msr_to_spsr=bool(psr), msr_value_imm=True,
                msr_value=value, msr_field_mask=mask,
                notes=("SPSR_" if psr else "CPSR_"))


def _decode_arm_ldr_str(word: int, pc: int, cond: int = CC_ALWAYS) -> Insn:
    I = (word >> 25) & 1
    P = (word >> 24) & 1
    U = (word >> 23) & 1
    B = (word >> 22) & 1
    W = (word >> 21) & 1
    L = (word >> 20) & 1
    rn = (word >> 16) & 0xF
    rd = (word >> 12) & 0xF

    if I == 0:
        # Immediate offset: offset = imm12
        imm12 = word & 0xFFF
        offset = imm12
        reg = False
    else:
        # Register offset / scaled register
        rm = word & 0xF
        shift_imm = (word >> 7) & 0x1F
        shift_kind = (word >> 5) & 0x3
        # We collapse to a single "register offset" with a precomputed shift
        # amount: for the translator it's easier if we emit
        #   rn + apply_shift(rm, ...)
        # with the actual ARM-style shift baked in.
        offset = rm
        reg = True
        # Stash the shift info into the lowest bits of offset so the
        # translator can recover them without changing the dataclass.
        # (We use a sentinel high bit to mark "register operand".)
        # Encoding used: offset = rm | (shift_kind << 8) | (shift_imm << 10)
        offset = rm | (shift_kind << 8) | (shift_imm << 10)
        # The kind=1 LSR/ASR #0 case maps to #32 (handled in translator).

    # Halfword / signed transfer discriminator. For halfword transfers,
    # bits 7..4 = 1 S H 1 (the magic "1" at bit 4 is the discriminator that
    # distinguishes halfword from byte when bit 22 is also set). When this
    # pattern is present, we MUST classify as LDRH/STRH/LDRSB/LDRSH even
    # though B is also 1 (B=1 alone means byte).
    is_halfword = (word & 0x90) == 0x90 and B  # bits 7..4 = 1x1, plus B=1

    if is_halfword:
        s_bit = (word >> 6) & 1
        h_bit = (word >> 5) & 1
        if s_bit == 0 and h_bit == 1:
            form = Form.LDRH if L else Form.STRH
        elif s_bit == 1 and h_bit == 0:
            form = Form.LDRSB if L else Form.UNDEF
        elif s_bit == 1 and h_bit == 1:
            form = Form.LDRSH if L else Form.UNDEF
        else:
            form = Form.UNDEF
    elif B:
        # LDRB / STRB
        form = Form.LDRB if L else Form.STRB
    elif I == 0 and not L:
        # SWP shares encoding space; guard against it
        if (word & 0x0FB00000) == 0x01000000:
            return Insn(Form.UNDEF, pc, word, False, cond=cond,
                        notes="SWP encountered")
        form = Form.STR
    else:
        form = Form.LDR if L else Form.STR

    return Insn(form, pc, word, False, cond=cond,
                rd=rd, rn=rn,
                addr_offset=offset, addr_offset_reg=reg,
                addr_pre_indexed=bool(P), addr_add=bool(U),
                writeback=bool(W))


def _decode_arm_ldm_stm(word: int, pc: int, cond: int = CC_ALWAYS) -> Insn:
    P = (word >> 24) & 1
    U = (word >> 23) & 1
    S = (word >> 22) & 1
    W = (word >> 21) & 1
    L = (word >> 20) & 1
    rn = (word >> 16) & 0xF
    reg_list = word & 0xFFFF

    # Bit 15: when LDM and bit 15 set, force user mode banks (S+user)
    # We treat this as ordinary LDM with s_bit_in_reg_list for diagnostics.
    form = Form.LDM if L else Form.STM
    return Insn(form, pc, word, False, cond=cond,
                rn=rn, reg_list=reg_list,
                writeback=bool(W), addr_add=bool(U),
                s_bit_in_reg_list=bool(S))


def _decode_mull(word: int, pc: int, signed: bool, cond: int = CC_ALWAYS) -> Insn:
    U = (word >> 22) & 1
    A = (word >> 21) & 1
    S = (word >> 20) & 1
    rdHi = (word >> 16) & 0xF
    rdLo = (word >> 12) & 0xF
    rs = (word >> 8) & 0xF
    rm = word & 0xF
    if not A:
        kind = Form.SMULL if signed else Form.UMULL
        return Insn(kind, pc, word, False, cond=cond,
                    rd=rdLo, rn=rdHi, rs=rs, rm=rm,
                    sets_flags=bool(S))
    kind = Form.SMLAL if signed else Form.UMLAL
    return Insn(kind, pc, word, False, cond=cond,
                rd=rdLo, rn=rdHi, rs=rs, rm=rm, ra=rdHi,
                sets_flags=bool(S))


# ─── THUMB decoding helpers ─────────────────────────────────────────────

def _decode_thumb_000(hword: int, pc: int) -> Insn:
    sub = (hword >> 11) & 0x3
    rd  = hword & 0x7
    rs  = (hword >> 3) & 0x7
    x   = (hword >> 6) & 0x7
    if sub < 3:
        # LSL/LSR/ASR Rd,Rs,#imm5
        imm5 = (hword >> 6) & 0x1F
        shift = sub  # 0=LSL,1=LSR,2=ASR
        op2 = Op2Reg(rm=rs, shift_kind=shift, shift_imm=imm5)
        return Insn(Form.DP, pc, hword, True,
                    rd=rd, rn=0, op2=op2, op=Op.MOV,
                    sets_flags=True)
    # ADD/SUB Rd,Rs,Rn|imm3
    I = (hword >> 10) & 1
    Op_ = (hword >> 9) & 1
    if I:
        # Rd = Rs + imm3
        op2 = Op2Imm(value=x)
    else:
        # Rd = Rs + Rn
        op2 = Op2Reg(rm=x, shift_kind=0, shift_imm=0)
    return Insn(Form.DP, pc, hword, True,
                rd=rd, rn=rs, op2=op2,
                op=Op.SUB if Op_ else Op.ADD,
                sets_flags=True)


def _decode_thumb_001(hword: int, pc: int) -> Insn:
    op = (hword >> 11) & 0x3
    rd = (hword >> 8) & 0x7
    imm = hword & 0xFF
    if op == 0:   # MOV Rd,#imm8
        return Insn(Form.DP, pc, hword, True,
                    rd=rd, op2=Op2Imm(value=imm),
                    op=Op.MOV, sets_flags=True)
    if op == 1:   # CMP Rd,#imm8
        return Insn(Form.DP, pc, hword, True,
                    rd=0, rn=rd, op2=Op2Imm(value=imm),
                    op=Op.CMP, sets_flags=True)
    if op == 2:   # ADD Rd,#imm8
        return Insn(Form.DP, pc, hword, True,
                    rd=rd, rn=rd, op2=Op2Imm(value=imm),
                    op=Op.ADD, sets_flags=True)
    # SUB Rd,#imm8
    return Insn(Form.DP, pc, hword, True,
                rd=rd, rn=rd, op2=Op2Imm(value=imm),
                op=Op.SUB, sets_flags=True)


def _decode_thumb_dp(hword: int, pc: int) -> Insn:
    """010000: data-processing (ALU). High registers (rd/rn in 0..7 only)."""
    op = (hword >> 6) & 0xF
    rn = (hword >> 3) & 0x7
    rd = hword & 0x7
    # Map THUMB ALU op to ARM-style Op (this lets the translator treat
    # THUMB ALU and ARM ALU identically). For THUMB MUL (op=0xD), return
    # Form.MUL rather than DP — the translator routes MUL to its own emitter.
    table = {
        0x0: Op.AND, 0x1: Op.EOR, 0x2: Op.MOV, 0x3: Op.MOV,  # LSL/LSR register
        0x4: Op.MOV, 0x5: Op.ADD, 0x6: Op.SUB, 0x7: Op.MOV,  # ASR register
        0x8: Op.AND, 0x9: Op.SUB, 0xA: Op.SUB, 0xB: Op.ADD,
        0xC: Op.ORR, 0xD: Op.AND, 0xE: Op.BIC, 0xF: Op.MVN,
    }
    arm_op = table[op]
    if op == 0xD:
        # THUMB MUL: Rd = Rd * Rs (Rd in low 3 bits, Rs in bits 5..3).
        # Return Form.MUL so the translator routes it through the MUL emitter.
        return Insn(Form.MUL, pc, hword, True,
                    rd=rd, rs=rn, rm=rd, sets_flags=True,
                    notes="THUMB MUL")
    if op in (0x2, 0x3, 0x4, 0x7):
        # Register-form shift: result = Rd shifted by Rs
        shift_kind = {0x2: 0, 0x3: 1, 0x4: 2, 0x7: 3}[op]
        return Insn(Form.DP, pc, hword, True,
                    rd=rd, op2=Op2Reg(rm=rd, shift_kind=shift_kind,
                                       shift_imm=0, shift_reg=rn),
                    op=arm_op, sets_flags=True,
                    notes="register-form shift")
    return Insn(Form.DP, pc, hword, True,
                rd=rd, rn=rd, op2=Op2Reg(rm=rn, shift_kind=0, shift_imm=0),
                op=arm_op, sets_flags=True)


def _decode_thumb_ls(hword: int, pc: int) -> Insn:
    """010: load/store single word/byte."""
    B = (hword >> 10) & 1
    L = (hword >> 11) & 1
    offset = (hword >> 6) & 0x1F
    rb = (hword >> 3) & 0x7
    rd = hword & 0x7
    form = (Form.LDRB if L else Form.STRB) if B else (Form.LDR if L else Form.STR)
    return Insn(form, pc, hword, True,
                rd=rd, rn=rb,
                addr_offset=offset * (1 if B else 4),
                addr_offset_reg=False, addr_pre_indexed=True,
                addr_add=True, writeback=False)


def _decode_thumb_lsh(hword: int, pc: int) -> Insn:
    """011: load/store halfword / immediate-offset word or byte."""
    L = (hword >> 11) & 1
    offset = (hword >> 6) & 0x1F
    rb = (hword >> 3) & 0x7
    rd = hword & 0x7
    # bits 10..9 classify:
    #   00: STRH Rd,[Rb,#imm5*2]
    #   01: LDRH Rd,[Rb,#imm5*2]
    #   10: STR  Rd,[Rb,#imm5*4]
    #   11: LDR  Rd,[Rb,#imm5*4]
    sub = (hword >> 9) & 0x3
    if sub == 0:
        return Insn(Form.STRH, pc, hword, True,
                    rd=rd, rn=rb,
                    addr_offset=offset * 2,
                    addr_offset_reg=False, addr_pre_indexed=True,
                    addr_add=True)
    if sub == 1:
        return Insn(Form.LDRH, pc, hword, True,
                    rd=rd, rn=rb,
                    addr_offset=offset * 2,
                    addr_offset_reg=False, addr_pre_indexed=True,
                    addr_add=True)
    if sub == 2:
        return Insn(Form.STR, pc, hword, True,
                    rd=rd, rn=rb,
                    addr_offset=offset * 4,
                    addr_offset_reg=False, addr_pre_indexed=True,
                    addr_add=True)
    return Insn(Form.LDR, pc, hword, True,
                rd=rd, rn=rb,
                addr_offset=offset * 4,
                addr_offset_reg=False, addr_pre_indexed=True,
                addr_add=True)


def _decode_thumb_lit(hword: int, pc: int) -> Insn:
    """10100: load from literal pool. PC-relative, offset in words."""
    rd = (hword >> 8) & 0x7
    imm8 = hword & 0xFF
    # address = (PC & ~3) + imm8*4
    addr = ((pc & ~3) + imm8 * 4) & 0xFFFFFFFF
    return Insn(Form.LDR, pc, hword, True,
                rd=rd, rn=15,
                addr_offset=addr,
                addr_offset_reg=False, addr_pre_indexed=True,
                addr_add=True,
                notes="literal pool")


def _decode_thumb_lsm(hword: int, pc: int) -> Insn:
    """100: load/store multiple."""
    L = (hword >> 11) & 1
    rb = (hword >> 8) & 0x7
    reg_list = hword & 0xFF
    return Insn(Form.LDM if L else Form.STM, pc, hword, True,
                rn=rb, reg_list=reg_list,
                writeback=True, addr_add=True)


def _decode_thumb_high_reg(hword: int, pc: int) -> Insn:
    """Format 2: high-register add/cmp/mov.

    Encoding: 0100 01 [op H1 H2] Rs Rd
      op=ADD: 000 / op=CMP: 001 / op=MOV: 010 / op=BX(ignored here)=011
      The H1/H2 bits extend the Rd/Rs register spec to 4 bits.
    For ADD only, the H1 flag decides if the source is also high (R8..R15)
    and H2 is the destination-extension bit.
    """
    op = (hword >> 8) & 0x3
    h1 = (hword >> 7) & 1
    h2 = (hword >> 6) & 1
    rs = ((hword >> 3) & 0x7) | (h1 << 3)
    rd = (hword & 0x7) | (h2 << 3)
    if op == 0:        # ADD
        return Insn(Form.DP, pc, hword, True,
                    rd=rd, rn=rd, op2=Op2Reg(rm=rs, shift_kind=0, shift_imm=0),
                    op=Op.ADD, sets_flags=False,
                    notes="high-reg ADD")
    if op == 1:        # CMP
        return Insn(Form.DP, pc, hword, True,
                    rd=0, rn=rd, op2=Op2Reg(rm=rs, shift_kind=0, shift_imm=0),
                    op=Op.CMP, sets_flags=True,
                    notes="high-reg CMP")
    if op == 2:        # MOV
        return Insn(Form.DP, pc, hword, True,
                    rd=rd, rn=0, op2=Op2Reg(rm=rs, shift_kind=0, shift_imm=0),
                    op=Op.MOV, sets_flags=False,
                    notes="high-reg MOV")
    # op == 3 is BX/BLX (handled in the dispatcher)
    return Insn(Form.UNDEF, pc, hword, True,
                notes=f"undecoded format-2 op={op}")


def _decode_thumb_bx(hword: int, pc: int, link: bool) -> Insn:
    """Format 4: BX/BLX Rm.

    Encoding: 0100 [L=0] 0111 H 000 Rm[2:0]   (BX)
              0100 [L=1] 1111 H 000 Rm[2:0]   (BLX)
    Rm is the 4-bit value (H << 3) | Rm[2:0].
    H=1 means the destination is a high register (R8..R15) AND that the
    jump target's bit 0 should be ignored (i.e. force switch).
    """
    # H is bit 7; Rm[2:0] is bits 2..0. The 4-bit Rm index is
    # (H << 3) | Rm[2:0]. Using `>>3` would also include bit 5..4
    # (which are SBO and must be 0 — we already checked that).
    rm = (hword & 0x7) | (((hword >> 7) & 1) << 3)
    h  = (hword >> 7) & 1
    return Insn(Form.BLX if link else Form.BX, pc, hword, True,
                target_is_reg=True, rn=rm,
                notes=f"h={h}")


def _decode_thumb_add_pc_sp(hword: int, pc: int, sp: bool) -> Insn:
    """Format 9: ADD Rd, PC/SP, #imm8 (word-aligned, imm8*4)."""
    rd = (hword >> 8) & 0x7
    imm8 = hword & 0xFF
    # The base is PC (with bit 1 forced to 0) or SP. The translator must
    # apply the appropriate base when emitting code.
    return Insn(Form.DP, pc, hword, True,
                rd=rd, rn=(15 if not sp else 13),
                op2=Op2Imm(value=imm8 * 4),
                op=Op.ADD, sets_flags=False,
                notes=("ADD-to-SP" if sp else "ADD-to-PC"))


def _decode_thumb_lsspr(hword: int, pc: int) -> Insn:
    """Format 10: LDR/STR Rd, [SP, #imm8*4]. The imm8 field is a word
    count (multiplied by 4) — so the actual byte offset is imm8 * 4.
    """
    L = (hword >> 11) & 1
    rd = (hword >> 8) & 0x7
    imm8 = hword & 0xFF
    form = Form.LDR if L else Form.STR
    return Insn(form, pc, hword, True,
                rd=rd, rn=13,  # SP
                addr_offset=imm8 * 4,
                addr_offset_reg=False, addr_pre_indexed=True,
                addr_add=True,
                notes="SP-relative")


def _decode_thumb_b_swi(hword: int, pc: int) -> Insn:
    if (hword >> 8) == 0xDF:
        # 1101 1111 = SWI
        return Insn(Form.SWI, pc, hword, True,
                    swi_number=hword & 0xFF)
    # Conditional branch
    cond = (hword >> 8) & 0xF
    imm8 = hword & 0xFF
    # Sign-extend 8-bit offset, shift left 1, add PC+4 (pipeline)
    offset = (imm8 - 256) if (imm8 & 0x80) else imm8
    target = (pc + 4 + offset * 2) & 0xFFFFFFFF
    return Insn(Form.B, pc, hword, True, target=target,
                notes=f"cond={cond:#x}")


def _decode_thumb_b_bl(hword: int, pc: int) -> Insn:
    """Decode 1110x and 1111x forms: unconditional B and BL/BLX(1) halves.

    The long branch (BL/BLX(1)) is encoded as TWO consecutive 16-bit
    halfwords. The first halfword (bits 15..11 = 11110, bit 10 = H, bits
    9..0 = imm11) is BLX_HI; it sets LR = (PC+4) + (H<<22) + (imm11<<1)
    and does NOT take a branch. The second halfword (bits 15..11 = 11111,
    bit 10 = H, bits 9..0 = imm11) is BLX_LO; the target is
    (LR & ~1) + (imm11<<1) and the link register is set to
    (next_pc) | 1.

    The translator MUST see BLX_HI followed immediately by BLX_LO at
    the next two-byte PC and merge them into a single BLX Insn.
    """
    # 11100 imm11 = unconditional B (in bits 15..11 = 11100)
    if (hword >> 11) == 0x1C:
        imm11 = hword & 0x7FF
        offset = (imm11 - 2048) if (imm11 & 0x400) else imm11
        target = (pc + 4 + offset * 2) & 0xFFFFFFFF
        return Insn(Form.B, pc, hword, True, target=target)
    # 1111x: BL/BLX(1) halves — first half has bit 11 = 0, second half has bit 11 = 1
    if (hword >> 11) == 0x1E:  # 11110 H imm11
        h = (hword >> 10) & 1
        return Insn(Form.BLX_HI, pc, hword, True,
                    rd=h,   # repurpose rd to hold the H bit (avoid dataclass growth)
                    notes=f"BLX_HI h={h}")
    if (hword >> 11) == 0x1F:  # 11111 H imm11
        h = (hword >> 10) & 1
        return Insn(Form.BLX_LO, pc, hword, True,
                    rd=h,
                    notes=f"BLX_LO h={h}")
    return Insn(Form.UNDEF, pc, hword, True,
                notes=f"undecoded 111xx hword=0x{hword:04x}")


# ─── Convenience: walk a ROM and produce IR ──────────────────────────────

def decode_block_arm(rom_data: bytes, start_rom_offset: int) -> List[Insn]:
    """Decode a linear run of ARM instructions starting at a ROM offset."""
    out: List[Insn] = []
    o = start_rom_offset
    while o + 4 <= len(rom_data):
        w = int.from_bytes(rom_data[o:o + 4], "little")
        pc = 0x08000000 | o
        insn = decode_arm(w, pc)
        out.append(insn)
        if insn.form in (Form.B, Form.BL, Form.BX, Form.BLX, Form.UNDEF, Form.SWI):
            break
        o += 4
    return out


def decode_block_thumb(rom_data: bytes, start_rom_offset: int) -> List[Insn]:
    """Decode a linear run of THUMB instructions starting at a ROM offset.

    Long branches (BL/BLX(1)) are two halfwords; we stop on the first
    half (BLX_HI) and let the caller consume the second half.
    """
    out: List[Insn] = []
    o = start_rom_offset
    while o + 2 <= len(rom_data):
        h = int.from_bytes(rom_data[o:o + 2], "little")
        pc = 0x08000000 | (o + 4)   # THUMB pipeline: pc = address + 4
        insn = decode_thumb(h, pc)
        out.append(insn)
        if insn.form in (Form.B, Form.BL, Form.BX, Form.BLX,
                         Form.BLX_HI, Form.UNDEF, Form.SWI):
            break
        o += 2
    return out


def merge_thumb_long_branch(insns: List[Insn], rom_data: bytes,
                            start_rom_offset: int) -> List[Insn]:
    """Walk a decoded THUMB block and merge every BLX_HI+BLX_LO pair into
    a single Form.BLX Insn. The merged Insn's `target` is the real
    branch target, and `notes` records the new LR. The translator can
    then treat the merged BLX the same as any other branch.
    """
    out: List[Insn] = []
    o = start_rom_offset
    i = 0
    while i < len(insns):
        cur = insns[i]
        if cur.form == Form.BLX_HI:
            # The second half should follow immediately
            if i + 1 < len(insns) and insns[i + 1].form == Form.BLX_LO:
                lo = insns[i + 1]
                hi = cur
                h = lo.rd   # we stashed H in `rd`
                # Compute target per ARM ARM:
                #   LR = (PC_of_hi + 4) + (H<<22) + (imm11_of_hi << 1)
                #   target = (LR & ~1) + (imm11_of_lo << 1)
                imm_hi = hi.raw & 0x7FF
                imm_lo = lo.raw & 0x7FF
                lr = (hi.pc + 4 + (h << 22) + (imm_hi << 1)) & 0xFFFFFFFF
                target = ((lr & ~1) + (imm_lo << 1)) & 0xFFFFFFFF
                if h:
                    # Force ARM mode: low bit of target must be 0
                    target &= ~1
                else:
                    # Force THUMB mode: low bit of target must be 1
                    target |= 1
                # Next-instruction LR = (lo.pc + 2) | 1 (or 0 for BLX(1) ARM)
                new_lr = (lo.pc + 2) & ~1   # top bit dropped
                if h:
                    # BLX(1) to ARM: the link register's low bit = 0
                    next_pc_lr = new_lr
                else:
                    # BL/THUMB: low bit = 1
                    next_pc_lr = new_lr | 1
                merged = Insn(Form.BLX, hi.pc, hi.raw, True,
                              target=target, target_is_reg=False,
                              rd=next_pc_lr,  # repurpose `rd` to hold new LR
                              notes=f"merged long-branch (h={h}, lr=0x{next_pc_lr:08x})")
                out.append(merged)
                i += 2
                continue
            # Hmm — got a half without its pair. Treat as a 2-byte block
            # boundary (defensive).
            out.append(cur)
            i += 1
            continue
        out.append(cur)
        i += 1
    return out
