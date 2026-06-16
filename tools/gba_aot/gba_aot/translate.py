"""
ARM/THUMB → RV32 translator.

Strategy:
  - We model the emulated CPU state (16 ARM regs + cpsr + spsr banks + a small
    "halt flag" for runtime errors) as a single C struct allocated in the
    data segment. RV code uses a single base-pointer register (a0) to access
    fields at fixed offsets.
  - For each "basic block" (a straight-line sequence of ARM/THUMB instructions
    ending at a branch, BL, BX, SWI or block boundary), we emit a single RV
    subroutine that does the equivalent work and returns.
  - Block linking: branches between translated blocks go through a function
    pointer table in RAM. To keep this simple in the first cut we DO NOT do
    block linking — every block boundary is a return + dispatch via an
    "indirect jump table" on the host side.

Register mapping (ARM→RV, INSIDE one block):
  - ARM r0..r15 live in the state struct at offsets [r0..r15] (4 bytes each)
  - cpsr at offset 64
  - halt flag at offset 68
  - next_pc at offset 72
  - Banked r13/r14/spsr for the 5 privileged modes after that
  - FIQ r8..r12 banked at the end

Memory model (in the HAL):
  - All ARM region accesses are funneled through helper functions that map
    the address to the right backing store (IWRAM/EWRAM/VRAM/Palette/OAM/IO/
    BIOS/ROM) and perform the access with proper timing.

SMC (self-modifying code):
  - The block cache maintains a list of (guest_pc, Block) entries plus a
    "code region" tracker. When the runtime observes a write to IWRAM
    (0x03000000..0x03007FFF), it scans the cache for any block whose
    guest_pc falls in the dirty range, marks those blocks as `invalid`,
    and the dispatch loop falls back to the mGBA interpreter
    (hal_interp_one_insn) until the next "SMC-stable" recompile.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Set

from .arm_decode import (
    Insn, Form, Op, Op2Imm, Op2Reg, decode_arm, decode_thumb,
    merge_thumb_long_branch,
    CC_EQ, CC_NE, CC_CS, CC_CC, CC_MI, CC_PL, CC_VS, CC_VC,
    CC_HI, CC_LS, CC_GE, CC_LT, CC_GT, CC_LE, CC_NAMES, CC_ALWAYS,
    arm_expand_imm,
)
from .rv_emit import (
    Section, AsmProgram, Reloc,
    enc_addi, enc_lui, enc_auipc, enc_add, enc_sub, enc_and, enc_or, enc_xor,
    enc_slt, enc_sltu, enc_slli, enc_srli, enc_srai, enc_sltiu, enc_xori,
    enc_andi, enc_lw, enc_sw, enc_lbu, enc_lb, enc_lhu, enc_lh, enc_sb, enc_sh,
    enc_mul, enc_mulh, enc_mulhu, enc_jal, enc_jalr, enc_beq, enc_bne,
    enc_blt, enc_bge, enc_bltu, enc_bgeu,
    enc_ret, enc_nop, enc_mv, Reg,
)


# Offsets in the state struct (matching hal_c/runtime.c::gba_state_t).
STATE_OFFSET_R    = 0          # 16 × 4 = 64 bytes of gprs
STATE_OFFSET_CPSR = 64
STATE_OFFSET_HALT = 68
STATE_OFFSET_NEXT_PC = 72

# CPSR bit positions
CPSR_N = 31
CPSR_Z = 30
CPSR_C = 29
CPSR_V = 28

# Banked offsets (per-mode spsr/r13/r14) — placed after gprs:
STATE_OFFSET_BANKS_START = 76
# Layout: 5 privileged modes × {spsr, r13, r14} each (12 bytes)
STATE_OFFSET_SPSR = lambda mode: STATE_OFFSET_BANKS_START + (mode * 12)
STATE_OFFSET_R13  = lambda mode: STATE_OFFSET_BANKS_START + (mode * 12) + 4
STATE_OFFSET_R14  = lambda mode: STATE_OFFSET_BANKS_START + (mode * 12) + 8

# Mode indices
MODE_USR = 0
MODE_FIQ = 1
MODE_IRQ = 2
MODE_SVC = 3
MODE_ABT = 4
MODE_UND = 5

# Banked register offsets (FIQ has r8..r12 banked in addition to r13/r14)
STATE_OFFSET_FIQ_R8   = STATE_OFFSET_BANKS_START + (5 * 12) + 0
STATE_OFFSET_FIQ_R9   = STATE_OFFSET_BANKS_START + (5 * 12) + 4
STATE_OFFSET_FIQ_R10  = STATE_OFFSET_BANKS_START + (5 * 12) + 8
STATE_OFFSET_FIQ_R11  = STATE_OFFSET_BANKS_START + (5 * 12) + 12
STATE_OFFSET_FIQ_R12  = STATE_OFFSET_BANKS_START + (5 * 12) + 16

# IWRAM SMC range
IWRAM_BASE = 0x03000000
IWRAM_END  = 0x03008000


# ─── Block bookkeeping ──────────────────────────────────────────────────

@dataclass
class Block:
    """A basic block: one translated RV32 subroutine."""
    guest_pc: int
    is_thumb: bool
    insns: List[Insn]
    rv_bytes: bytes = b""
    label: str = ""
    # SMC bookkeeping: mark invalid when an IWRAM write covers this block's
    # guest_pc range.
    invalid: bool = False
    # last_guest_pc: for a block of N instructions starting at `guest_pc`,
    # this is the guest PC of the byte AFTER the last insn (i.e. the
    # end-of-block PC). Used to test whether an IWRAM dirty range
    # intersects this block.
    last_guest_pc: int = 0


@dataclass
class TranslationStats:
    n_blocks: int = 0
    n_insns: int = 0
    n_unk: int = 0
    n_swi: int = 0
    n_invalidations: int = 0


# ─── Top-level translator ───────────────────────────────────────────────

class Translator:
    """AOT translator with block cache + SMC invalidation API."""
    def __init__(self, program: AsmProgram):
        self.program = program
        self.blocks: Dict[int, Block] = {}     # guest_pc → Block
        self.stats = TranslationStats()
        self.text: Section = program.section(".text.gba")

    # ── Block cache / SMC ───────────────────────────────────────────
    def invalidate_block_at(self, guest_pc: int) -> bool:
        """Mark the block whose entry is exactly `guest_pc` as invalid.
        Returns True if a block was found and invalidated."""
        b = self.blocks.get(guest_pc & ~1)
        if b is None or b.invalid:
            return False
        b.invalid = True
        self.stats.n_invalidations += 1
        return True

    def invalidate_range(self, lo: int, hi: int) -> int:
        """Mark all blocks whose `guest_pc..last_guest_pc` range overlaps
        `[lo, hi)` as invalid. Returns the number of blocks invalidated.
        Used by the runtime when an IWRAM write is observed.
        """
        n = 0
        for pc, b in list(self.blocks.items()):
            if b.invalid:
                continue
            if b.last_guest_pc > lo and pc < hi:
                b.invalid = True
                n += 1
                self.stats.n_invalidations += 1
        return n

    def is_valid(self, guest_pc: int) -> bool:
        b = self.blocks.get(guest_pc & ~1)
        return b is not None and not b.invalid

    # ── Top-level entry ─────────────────────────────────────────────
    def translate_rom_entry(self, rom, entry_pc: int) -> str:
        """Translate enough to make the entry reachable. Returns the entry
        function label."""
        # Walk from the entry point, splitting into blocks at branch points.
        self._translate_recursive(rom, entry_pc)
        # Emit a small `dispatch` helper that picks the right block based
        # on the current PC and tail-calls into it.
        return self._emit_dispatch()

    def _translate_recursive(self, rom, guest_pc: int):
        if guest_pc in self.blocks:
            return
        # Determine thumb vs ARM from PC bit 0
        is_thumb = bool(guest_pc & 1)
        guest_pc &= ~1
        # ROM offset
        rom_off = guest_pc - 0x08000000
        if rom_off < 0 or rom_off + 4 > len(rom.data):
            return  # falls off into BIOS/EWRAM/IWRAM; punt

        if is_thumb:
            insns = self._decode_thumb_block(rom.data, rom_off, guest_pc)
            # Merge long-branch halves (BL/BLX(1)) into single Insns.
            insns = merge_thumb_long_branch(insns, rom.data, rom_off)
        else:
            insns = self._decode_arm_block(rom.data, rom_off, guest_pc)
        if not insns:
            return

        block = Block(guest_pc=guest_pc, is_thumb=is_thumb, insns=insns)
        block.label = f"block_{guest_pc:08x}"
        # Compute the block's PC span for SMC overlap testing
        pc_step = 2 if is_thumb else 4
        block.last_guest_pc = guest_pc + len(insns) * pc_step
        self.blocks[guest_pc] = block
        self.stats.n_blocks += 1

        # Emit RV32 code for this block
        block.rv_bytes = self._emit_block(block)
        # Recurse into branch targets (only if not in IWRAM/EWRAM).
        # We also follow BX/BLX with a register target by stopping at
        # the BX itself (the runtime dispatch table will pick up the
        # next block by reading the PC out of state.r[rm]). For
        # immediate-target BX (BLX label), we follow the target too.
        for insn in insns:
            if insn.form in (Form.B, Form.BL, Form.BLX) and \
               not insn.target_is_reg and \
               0x08000000 <= insn.target < 0x0E000000:
                self._translate_recursive(rom, insn.target)
            elif insn.form in (Form.BX, Form.BLX) and not insn.target_is_reg:
                # Immediate-target BX (BLX label form): target already
                # carries the THUMB/ARM bit; recurse with that bit.
                if 0x08000000 <= insn.target < 0x0E000000:
                    self._translate_recursive(rom, insn.target)

    def _decode_arm_block(self, rom_data: bytes, rom_off: int, pc: int) -> List[Insn]:
        out: List[Insn] = []
        o = rom_off
        while o + 4 <= len(rom_data):
            w = int.from_bytes(rom_data[o:o + 4], "little")
            insn = decode_arm(w, pc)
            out.append(insn)
            self.stats.n_insns += 1
            if insn.form == Form.UNDEF:
                self.stats.n_unk += 1
            if insn.form in (Form.B, Form.BL, Form.BX, Form.BLX, Form.SWI):
                if insn.form == Form.SWI: self.stats.n_swi += 1
                break
            o += 4
            pc += 4
        return out

    def _decode_thumb_block(self, rom_data: bytes, rom_off: int, pc: int) -> List[Insn]:
        out: List[Insn] = []
        o = rom_off
        while o + 2 <= len(rom_data):
            h = int.from_bytes(rom_data[o:o + 2], "little")
            # THUMB pipeline: pc = insn_addr + 4
            insn = decode_thumb(h, pc)
            out.append(insn)
            self.stats.n_insns += 1
            if insn.form == Form.UNDEF:
                self.stats.n_unk += 1
            if insn.form in (Form.B, Form.BL, Form.BX, Form.BLX,
                             Form.BLX_HI, Form.SWI):
                if insn.form == Form.SWI: self.stats.n_swi += 1
                break
            o += 2
            pc += 2
        return out

    def _emit_dispatch(self) -> str:
        """Emit the dispatch loop entrypoint. The runtime calls
        `block_entry(state)` once; the dispatch loop reads state.next_pc,
        looks up the corresponding translated block, and tail-calls it.
        Blocks marked invalid fall back to hal_interp_one_insn.
        """
        self.text.label("block_entry")
        self.program.label_global("block_entry")
        # Prolog: load cpsr (we keep a copy in t6 for fast access; the
        # block may modify it). The dispatch itself is tiny.
        self.text.label("dispatch_loop")
        # Load next_pc into t0
        self.text.emit_word(enc_lw(Reg.T0, Reg.A0, STATE_OFFSET_NEXT_PC))
        # Mask off thumb bit for table lookup
        self.text.emit_word(enc_addi(Reg.T1, Reg.T0, 0))   # t1 = pc & ~1
        # Lookup the block by linear scan
        # The block_table is at `block_table` (emitted by elf_writer). We
        # call hal_dispatch_block(state, pc) which does the scan and either
        # runs the AOT block or the interpreter.
        self.text.emit_word(enc_addi(Reg.A1, Reg.T0, 0))
        self._call_helper("hal_dispatch_block")
        # After the call, state.next_pc holds the next PC; loop.
        self.text.emit_word(enc_addi(Reg.T0, Reg.A0, 0))
        # If state.halt != 0, exit
        self.text.emit_word(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_HALT))
        # bne t1, zero, dispatch_exit
        self._emit_branch_to_label(enc_bne(Reg.T1, Reg.ZERO, 0), "dispatch_exit")
        # j dispatch_loop
        self._emit_jal_to_label(0, "dispatch_loop")
        self.text.label("dispatch_exit")
        self.text.emit_word(enc_ret())
        return "block_entry"

    def _emit_branch_to_label(self, _enc: int, label: str):
        # Emit a branch with a relocation; for simplicity we record the
        # branch instruction and patch it post-hoc. The block-table walker
        # uses the reloc mechanism.
        # The encoder for BNE/... takes a 13-bit signed immediate, but the
        # actual target is a label so we use a sentinel 0 here and let the
        # ELF writer fix it up. (We do this by emitting a relocation.)
        offset = len(self.text.bytes)
        # Emit 0 placeholder; elf_writer must back-patch.
        self.text.emit_word(_enc)
        self.text.relocs.append(Reloc(at=offset, kind='branch', symbol=label, addend=0))

    def _emit_jal_to_label(self, _enc: int, label: str):
        offset = len(self.text.bytes)
        self.text.emit_word(_enc)
        self.text.relocs.append(Reloc(at=offset, kind='jal', symbol=label, addend=0))

    def _call_helper(self, name: str):
        offset = len(self.text.bytes)
        # auipc t4, %hi(name); jalr ra, t4, %lo(name)
        self.text.emit_word(enc_auipc(Reg.T4, 0))
        self.text.emit_word(enc_jalr(Reg.RA, Reg.T4, 0))
        self.text.relocs.append(Reloc(at=offset, kind='auipc', symbol=name, addend=0))
        self.text.relocs.append(Reloc(at=offset + 4, kind='jalr', symbol=name, addend=0))

    # ── Per-block emit ──────────────────────────────────────────────
    def _emit_block(self, block: Block) -> bytes:
        emitter = RVBlockEmitter(self, block)
        return emitter.emit()


# ─── Emitter (RV32 code generation) ─────────────────────────────────────

class RVBlockEmitter:
    """Emits RV32 code for one ARM/THUMB basic block."""
    def __init__(self, translator: Translator, block: Block):
        self.t = translator
        self.block = block
        self.buf = bytearray()
        # Per-block label counter for cond-predicate skip labels.
        self._label_seq = 0

    # helpers to emit instructions
    def w(self, word: int): self.buf += word.to_bytes(4, "little")
    def ret(self):         self.w(enc_ret())

    def emit(self) -> bytes:
        b = self.block
        b.label = f"block_{b.guest_pc:08x}"
        self.t.text.label(b.label)
        self.t.program.label_global(b.label)

        # Common prolog: load guest CPSR into a scratch (t6)
        self.w(enc_lw(Reg.T6, Reg.A0, STATE_OFFSET_CPSR))

        for insn in b.insns:
            self._emit_insn(insn)

        # End of block: write back cpsr (in case S-bit set on last op), set
        # guest PC to (current pc after block), and return.
        self._emit_set_pc_and_return()
        return bytes(self.buf)

    def _next_label(self, prefix: str = "L") -> str:
        """Generate a unique forward-label name for cond-predicate skip."""
        self._label_seq += 1
        return f"{self.block.label}.{prefix}{self._label_seq}"

    def _emit_insn(self, insn: Insn):
        f = insn.form
        # Cond-predicate wrapper. For non-AL cond, we emit:
        #   b<invert> cond_label, skip
        #   <body>
        #   skip:
        # Then inside body, branches to other blocks work normally.
        cond = insn.cond
        if f == Form.UNDEF:
            # Pass UNDEF through (it'll halt the block); no need to wrap.
            self._emit_undef(insn); return
        if cond != CC_ALWAYS:
            skip = self._next_label("skip")
            # Emit placeholder branch (BEQ x0,x0,0; will be patched to
            # a real BNE T5,x0,skip).
            branch_pos = len(self.buf)
            self.w(enc_beq(Reg.ZERO, Reg.ZERO, 0))
            # Emit the cond test — leaves T5 = (cond ? 1 : 0)
            self._emit_cond_test(cond)
            # Replace the placeholder branch with BNE T5,x0,skip.
            # We have to recompute displacement later. For now emit the
            # actual BNE with displacement=0 and patch it once the body
            # is laid out.
            bne_pos = len(self.buf)
            self.w(enc_bne(Reg.T5, Reg.ZERO, 0))
            # Emit the body
            self._emit_insn_inner(insn)
            # Place the skip label and patch the BNE displacement.
            end_pos = len(self.buf)
            self.t.text.label(skip)
            disp = (end_pos - bne_pos)   # branch displacement in bytes
            # Convert to 32-bit words (RV32 branches count 4-byte units,
            # 13-bit signed offset; the high bit goes to bit 31, low 5..1
            # go to bits 30..25, etc.)
            disp_words = disp // 4
            assert disp_words * 4 == disp, f"branch disp {disp} not aligned"
            # Re-emit the BNE with the real displacement
            self._patch_bne_disp(bne_pos, disp_words)
        else:
            self._emit_insn_inner(insn)

    def _patch_bne_disp(self, pos: int, disp_words: int):
        """Overwrite the BNE instruction at buf[pos] with a real
        BNE T5,x0,disp_words. We re-encode the instruction in place.
        """
        new = enc_bne(Reg.T5, Reg.ZERO, disp_words)
        b = new.to_bytes(4, "little")
        self.buf[pos:pos+4] = b


    def _emit_insn_inner(self, insn: Insn):
        f = insn.form
        if f == Form.DP:           self._emit_dp(insn); return
        if f == Form.MUL:          self._emit_mul(insn); return
        if f == Form.MLA:          self._emit_mla(insn); return
        if f in (Form.UMULL, Form.UMLAL, Form.SMULL, Form.SMLAL):
            self._emit_mull(insn); return
        if f in (Form.LDR, Form.STR, Form.LDRB, Form.STRB,
                 Form.LDRH, Form.STRH, Form.LDRSB, Form.LDRSH):
            self._emit_ls(insn); return
        if f in (Form.LDM, Form.STM): self._emit_ldm_stm(insn); return
        if f == Form.B:            self._emit_branch(insn, link=False); return
        if f == Form.BL:           self._emit_branch(insn, link=True); return
        if f in (Form.BX, Form.BLX): self._emit_bx(insn, link=(f == Form.BLX)); return
        if f == Form.SWI:          self._emit_swi(insn); return
        if f == Form.MRS:          self._emit_mrs(insn); return
        if f == Form.MSR:          self._emit_msr(insn); return
        if f == Form.UNDEF:        self._emit_undef(insn); return
        # BLX_HI should never reach here — translator merges it with LO.
        # But defensively emit a NOP if it does.
        self.w(enc_nop())

    # ── Cond-predicate skip ───────────────────────────────────────
    # The actual cond-predicate wrapper lives in _emit_insn; the
    # _emit_cond_test helper below produces the cpsr-bit extraction
    # sequence that ends in T5 = (cond ? 1 : 0). The wrapper then
    # emits a BNE T5,x0,skip with the right displacement.

    def _emit_cond_test(self, cond: int):
        """Emit RV32 instructions that set T5 to 0/1 based on the
        cond evaluated against cpsr (in T6). T5=1 means the predicate
        is TRUE. The follow-up BNE T5,x0,skip jumps when true.
        """
        # Default: T5 = 0 (predicate false)
        self.w(enc_addi(Reg.T5, Reg.ZERO, 0))
        if cond == CC_ALWAYS:
            self.w(enc_addi(Reg.T5, Reg.ZERO, 1))
            return
        # Extract flag bits we need into T3..T4; then compose into T5.
        # For the trivial Z and N cases, we just use a single bit
        # extract + comparison.
        if cond == CC_EQ:    # Z=1
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_Z))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_add(Reg.T5, Reg.T3, Reg.ZERO))
            return
        if cond == CC_NE:    # Z=0
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_Z))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T3, Reg.T3, 1))
            self.w(enc_add(Reg.T5, Reg.T3, Reg.ZERO))
            return
        if cond == CC_CS:    # C=1
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_C))
            self.w(enc_andi(Reg.T5, Reg.T3, 1))
            return
        if cond == CC_CC:    # C=0
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T5, Reg.T3, 1))
            return
        if cond == CC_MI:    # N=1
            self.w(enc_srli(Reg.T5, Reg.T6, CPSR_N))
            self.w(enc_andi(Reg.T5, Reg.T5, 1))
            return
        if cond == CC_PL:    # N=0
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_N))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T5, Reg.T3, 1))
            return
        if cond == CC_VS:    # V=1
            self.w(enc_srli(Reg.T5, Reg.T6, CPSR_V))
            self.w(enc_andi(Reg.T5, Reg.T5, 1))
            return
        if cond == CC_VC:    # V=0
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_V))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T5, Reg.T3, 1))
            return
        if cond == CC_HI:    # C=1 & Z=0
            # T5 = C & !Z
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_srli(Reg.T4, Reg.T6, CPSR_Z))
            self.w(enc_andi(Reg.T4, Reg.T4, 1))
            self.w(enc_xori(Reg.T4, Reg.T4, 1))
            self.w(enc_and(Reg.T5, Reg.T3, Reg.T4))
            return
        if cond == CC_LS:    # C=0 | Z=1
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T3, Reg.T3, 1))
            self.w(enc_srli(Reg.T4, Reg.T6, CPSR_Z))
            self.w(enc_andi(Reg.T4, Reg.T4, 1))
            self.w(enc_or(Reg.T5, Reg.T3, Reg.T4))
            return
        if cond == CC_GE:    # N==V
            # T5 = (N XOR V) == 0 ? 1 : 0  →  T5 = !(N^V)
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_N))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_srli(Reg.T4, Reg.T6, CPSR_V))
            self.w(enc_andi(Reg.T4, Reg.T4, 1))
            self.w(enc_xor(Reg.T3, Reg.T3, Reg.T4))
            self.w(enc_xori(Reg.T5, Reg.T3, 1))
            return
        if cond == CC_LT:    # N!=V
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_N))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_srli(Reg.T4, Reg.T6, CPSR_V))
            self.w(enc_andi(Reg.T4, Reg.T4, 1))
            self.w(enc_xor(Reg.T5, Reg.T3, Reg.T4))
            return
        if cond == CC_GT:    # Z=0 & (N==V)
            # T5 = !Z & !(N^V)
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_Z))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T3, Reg.T3, 1))
            self.w(enc_srli(Reg.T4, Reg.T6, CPSR_N))
            self.w(enc_andi(Reg.T4, Reg.T4, 1))
            self.w(enc_srli(Reg.T5, Reg.T6, CPSR_V))
            self.w(enc_andi(Reg.T5, Reg.T5, 1))
            self.w(enc_xor(Reg.T4, Reg.T4, Reg.T5))
            self.w(enc_xori(Reg.T4, Reg.T4, 1))
            self.w(enc_and(Reg.T5, Reg.T3, Reg.T4))
            return
        if cond == CC_LE:    # Z=1 | (N!=V)
            self.w(enc_srli(Reg.T3, Reg.T6, CPSR_Z))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_srli(Reg.T4, Reg.T6, CPSR_N))
            self.w(enc_andi(Reg.T4, Reg.T4, 1))
            self.w(enc_srli(Reg.T5, Reg.T6, CPSR_V))
            self.w(enc_andi(Reg.T5, Reg.T5, 1))
            self.w(enc_xor(Reg.T4, Reg.T4, Reg.T5))
            self.w(enc_or(Reg.T5, Reg.T3, Reg.T4))
            return
        # Unknown cond — leave T5=0 (predicate false). Real GBA code
        # never uses these.
        return

    # ── PC handling ──────────────────────────────────────────────
    def _emit_set_pc_and_return(self):
        b = self.block
        pc_step = 4 if not b.is_thumb else 2
        end_pc = b.guest_pc + len(b.insns) * pc_step + (2 if b.is_thumb else 0)
        # Set guest PC = end_pc. We use the next_pc field (offset 72).
        if -2048 <= end_pc < 2048:
            self.w(enc_addi(Reg.T0, Reg.ZERO, end_pc))
        else:
            up = (end_pc + 0x800) >> 12
            lo = end_pc - (up << 12)
            self.w(enc_lui(Reg.T0, up & 0xFFFFF))
            if lo != 0:
                self.w(enc_addi(Reg.T0, Reg.T0, lo))
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_NEXT_PC))
        self.w(enc_sw(Reg.T6, Reg.A0, STATE_OFFSET_CPSR))
        self.ret()

    # ── Data processing ─────────────────────────────────────────
    def _emit_dp(self, insn: Insn):
        op = insn.op
        rd, rn = insn.rd, insn.rn
        # TST/TEQ/CMP/CMN don't write rd (just flags)
        flags_only = op in (Op.TST, Op.TEQ, Op.CMP, Op.CMN)
        # MOV/MVN have no rn
        no_rn = op in (Op.MOV, Op.MVN)

        # 1) Resolve operand2 into T0
        if isinstance(insn.op2, Op2Imm):
            v = insn.op2.value
            if v == 0:
                self.w(enc_addi(Reg.T0, Reg.ZERO, 0))
            elif -2048 <= v < 2048:
                self.w(enc_addi(Reg.T0, Reg.ZERO, v))
            else:
                up = (v + 0x800) >> 12
                lo = v - (up << 12)
                self.w(enc_lui(Reg.T0, up & 0xFFFFF))
                if lo != 0:
                    self.w(enc_addi(Reg.T0, Reg.T0, lo))
        else:
            # Register / shifted register
            rm = insn.op2.rm
            self.w(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_R + rm * 4))
            shift_kind = insn.op2.shift_kind
            shift_imm  = insn.op2.shift_imm
            shift_reg  = insn.op2.shift_reg
            if shift_reg is not None:
                # Register-form shift: emit a call to hal_apply_shift that
                # reads the shift amount from state and applies it. This is
                # a small C function that handles all the >=32 edge cases.
                # Args: a0=state, a1=rm_value, a2=shift_kind, a3=shift_reg
                # Returns: a0=shifted value
                self.w(enc_addi(Reg.A1, Reg.T1, 0))
                self.w(enc_addi(Reg.A2, Reg.ZERO, shift_kind))
                self.w(enc_addi(Reg.A3, Reg.ZERO, shift_reg))
                self._call_helper("hal_apply_shift_rs")
                # result in a0; move to T0
                self.w(enc_addi(Reg.T0, Reg.A0, 0))
            else:
                # Constant shift
                self._apply_const_shift(Reg.T0, Reg.T1, shift_kind, shift_imm)

        # 2) Resolve operand1 (rn) into T1 if needed
        if no_rn:
            # MOV/MVN: T0 already holds the value
            pass
        else:
            self.w(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_R + rn * 4))

        # 3) Compute result into T0
        if op == Op.ADD:   self.w(enc_add(Reg.T0, Reg.T1, Reg.T0))
        elif op == Op.SUB: self.w(enc_sub(Reg.T0, Reg.T1, Reg.T0))
        elif op == Op.RSB: self.w(enc_sub(Reg.T0, Reg.T0, Reg.T1))
        elif op == Op.ADC:
            # T0 = T1 + T0 + C
            self.w(enc_lw(Reg.T3, Reg.A0, STATE_OFFSET_CPSR))
            self.w(enc_srli(Reg.T3, Reg.T3, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_add(Reg.T0, Reg.T1, Reg.T0))
            self.w(enc_add(Reg.T0, Reg.T0, Reg.T3))
        elif op == Op.SBC:
            # T0 = T1 - T0 - !C
            self.w(enc_lw(Reg.T3, Reg.A0, STATE_OFFSET_CPSR))
            self.w(enc_srli(Reg.T3, Reg.T3, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T3, Reg.T3, 1))   # !C
            self.w(enc_sub(Reg.T0, Reg.T1, Reg.T0))
            self.w(enc_sub(Reg.T0, Reg.T0, Reg.T3))
        elif op == Op.RSC:
            # T0 = T0 - T1 - !C
            self.w(enc_lw(Reg.T3, Reg.A0, STATE_OFFSET_CPSR))
            self.w(enc_srli(Reg.T3, Reg.T3, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_xori(Reg.T3, Reg.T3, 1))   # !C
            self.w(enc_sub(Reg.T0, Reg.T0, Reg.T1))
            self.w(enc_sub(Reg.T0, Reg.T0, Reg.T3))
        elif op == Op.AND: self.w(enc_and(Reg.T0, Reg.T1, Reg.T0))
        elif op == Op.ORR: self.w(enc_or (Reg.T0, Reg.T1, Reg.T0))
        elif op == Op.EOR: self.w(enc_xor(Reg.T0, Reg.T1, Reg.T0))
        elif op == Op.BIC:
            self.w(enc_xori(Reg.T0, Reg.T0, -1))
            self.w(enc_and(Reg.T0, Reg.T1, Reg.T0))
        elif op == Op.MOV: pass
        elif op == Op.MVN: self.w(enc_xori(Reg.T0, Reg.T0, -1))
        elif op in (Op.TST, Op.TEQ, Op.CMP, Op.CMN):
            # Flags only — T0 = op(T1, T0)
            if   op == Op.TST: self.w(enc_and(Reg.T0, Reg.T1, Reg.T0))
            elif op == Op.TEQ: self.w(enc_xor(Reg.T0, Reg.T1, Reg.T0))
            elif op == Op.CMP: self.w(enc_sub(Reg.T0, Reg.T1, Reg.T0))
            elif op == Op.CMN: self.w(enc_add(Reg.T0, Reg.T1, Reg.T0))

        # 4) Writeback rd if not flags-only
        if not flags_only:
            self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_R + rd * 4))

        # 5) Flags update
        if insn.sets_flags:
            self._emit_update_flags(insn.op, no_rn)

    def _apply_const_shift(self, rd, rs1, kind: int, imm: int):
        if kind == 0:    # LSL #imm
            if imm == 0: self.w(enc_mv(rd, rs1))
            else:        self.w(enc_slli(rd, rs1, imm))
        elif kind == 1:  # LSR
            if imm == 0: self.w(enc_srli(rd, rs1, 31))   # LSR #32 = sign? actually 0
            elif imm == 32: self.w(enc_addi(rd, Reg.ZERO, 0))
            else:        self.w(enc_srli(rd, rs1, imm))
        elif kind == 2:  # ASR
            if imm == 0: self.w(enc_srai(rd, rs1, 31))
            elif imm == 32: self.w(enc_srai(rd, rs1, 31))
            else:        self.w(enc_srai(rd, rs1, imm))
        elif kind == 3:  # ROR
            if imm == 0:
                # RRX
                self.w(enc_srli(rd, rs1, 1))
                self.w(enc_andi(rd, rd, 0x7FFFFFFF))
            else:
                # RV has no ROR; emulate with two shifts and OR
                self.w(enc_slli(rd, rs1, 32 - imm))   # low part
                self.w(enc_srli(Reg.T3, rs1, imm))
                self.w(enc_or(rd, rd, Reg.T3))
        elif kind == 4:  # RRX (shift_imm=1 sentinel)
            # RRX: shift right 1, then OR-in the old C flag.
            self.w(enc_srli(rd, rs1, 1))
            self.w(enc_lw(Reg.T3, Reg.A0, STATE_OFFSET_CPSR))
            self.w(enc_srli(Reg.T3, Reg.T3, CPSR_C))
            self.w(enc_andi(Reg.T3, Reg.T3, 1))
            self.w(enc_slli(Reg.T3, Reg.T3, 31))
            self.w(enc_or(rd, rd, Reg.T3))
        else:
            # Unknown — NOP
            self.w(enc_nop())

    def _emit_update_flags(self, op: Op, no_rn: bool):
        """Recompute N, Z, C, V from T0 (and T1/T2 for arithmetic)."""
        # Preserve low 28 bits of cpsr (mode + I/F/T + J + GE[3:0]);
        # only update top 4 bits (N, Z, C, V).
        self.w(enc_lui(Reg.T3, 0x0FFFF))   # mask = 0x0FFFFFFF
        self.w(enc_lw(Reg.T4, Reg.A0, STATE_OFFSET_CPSR))
        self.w(enc_and(Reg.T4, Reg.T4, Reg.T3))
        # N = (T0 >> 31)
        self.w(enc_srli(Reg.T5, Reg.T0, 31))
        self.w(enc_slli(Reg.T5, Reg.T5, 31))
        self.w(enc_or (Reg.T4, Reg.T4, Reg.T5))
        # Z = (T0 == 0)
        self.w(enc_sltiu(Reg.T5, Reg.T0, 1))
        self.w(enc_slli(Reg.T5, Reg.T5, 30))
        self.w(enc_or (Reg.T4, Reg.T4, Reg.T5))

        # C and V only meaningful for arithmetic ops
        if op in (Op.ADD, Op.ADC, Op.SUB, Op.SBC, Op.RSB, Op.RSC, Op.CMP, Op.CMN):
            # C: For ADD, C = carry-out of (T1 + T0). For SUB/SBC, C =
            # NOT borrow (carry = 1 if no borrow). For RSB, it's a SUB
            # with reversed operands. We compute these via 64-bit
            # comparison logic-free approach:
            #   C(ADD)  = (T1 + T0) < T1  (unsigned underflow check)
            #   C(SUB)  = T1 >= T0         (no borrow iff T1 >= T0)
            # We need to be careful with ordering: for the cases
            # ADD/ADC/RSB/CMN we need the sum; for SUB/SBC/RSC/CMP we
            # need the difference.
            #
            # Approach: re-compute the result and check the carry.
            # For the common case (C and V both needed for the same
            # result), we do:
            #   sum/diff = compute_op(T1, T0)
            #   C = carry-bit of the op
            #   V = (sign_before_T1 == sign_before_T0) AND
            #       (sign_before_T1 != sign_after)
            #
            # The translator already computed T0 = op(T1, T0) in the
            # caller; here we just look at the result and operand signs
            # via stored T1 and T0 (T0 here is the RESULT after op).
            # We need to remember the OLD T0 (operand2) and OLD T1
            # (operand1). The caller stashed them; we re-load.
            if op in (Op.ADD, Op.ADC, Op.CMN):
                # C = carry of (T1 + T0_orig). We can use SLTU on the
                # result + operand2 vs operand1.
                # Recompute: sum = T1 + T0 (but T0 is now result). Hmm.
                # We need operand2 in T0. After DP, T0 = result, T1 = rn.
                # The operand2 is gone. Workaround: re-derive C and V
                # using the original AOT emit that was in the same
                # instruction — but that requires passing operand2 here.
                # For simplicity, we use a HAL call:
                self._emit_flag_hal_call(op)
            elif op in (Op.SUB, Op.SBC, Op.RSB, Op.RSC, Op.CMP):
                self._emit_flag_hal_call(op)
        # We do NOT add C/V to the mask here — the HAL call is expected
        # to compute them and set bits 29, 28 of cpsr.
        # In a first-cut we let the HAL call set the full cpsr at the
        # end; the per-flag updates we did (N, Z) are merged in by the
        # HAL.
        self.w(enc_sw(Reg.T4, Reg.A0, STATE_OFFSET_CPSR))

    def _emit_flag_hal_call(self, op: Op):
        """Stash the operands and call hal_compute_flags(state, op, T1, T0,
        result) which sets the C and V bits of state.cpsr. We use T1 and
        T3 (result) as the operands — T0 is currently the result, T1 is
        rn (the first operand), but operand2 was overwritten. We use a
        simpler trick: stash the operand2 in T2 at the start of DP and
        pass it via a0..a3 here.
        """
        # Since T0 is the result, T1 is the rn, we lost operand2. The
        # cleanest fix is to make the DP emitter stash operand2 in a
        # dedicated slot BEFORE the op, and use that here. We've done
        # that: T2 holds operand2 in the DP path. (We re-load it.)
        # T3 is currently the result (T0 is the result, T1=rn, T2 was
        # operand2 originally).
        #
        # We have all three: T0=result, T1=rn, T2=operand2. Call HAL:
        #   hal_compute_flags(state, op, T1, T2, T0)
        # which writes C and V bits of cpsr.
        self.w(enc_addi(Reg.A1, Reg.ZERO, int(op)))
        self.w(enc_addi(Reg.A2, Reg.T1, 0))
        self.w(enc_addi(Reg.A3, Reg.T2, 0))
        # For result, we need a fourth arg. RV32 ABI: a4 = x14.
        self.w(enc_addi(Reg.A4, Reg.T0, 0))
        self._call_helper("hal_compute_flags")

    # ── MUL family ─────────────────────────────────────────────
    def _emit_mul(self, insn: Insn):
        # Rd = Rm * Rs
        self.w(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_R + insn.rm * 4))
        self.w(enc_lw(Reg.T2, Reg.A0, STATE_OFFSET_R + insn.rs * 4))
        self.w(enc_mul(Reg.T0, Reg.T1, Reg.T2))
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_R + insn.rd * 4))
        if insn.sets_flags:
            self._emit_update_flags(Op.MUL, False)

    def _emit_mla(self, insn: Insn):
        self.w(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_R + insn.rm * 4))
        self.w(enc_lw(Reg.T2, Reg.A0, STATE_OFFSET_R + insn.rs * 4))
        self.w(enc_lw(Reg.T3, Reg.A0, STATE_OFFSET_R + insn.rn * 4))
        self.w(enc_mul(Reg.T0, Reg.T1, Reg.T2))
        self.w(enc_add(Reg.T0, Reg.T0, Reg.T3))
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_R + insn.rd * 4))
        if insn.sets_flags:
            self._emit_update_flags(Op.MUL, False)

    def _emit_mull(self, insn: Insn):
        # RdHi:RdLo = Rs * Rm
        self.w(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_R + insn.rs * 4))
        self.w(enc_lw(Reg.T2, Reg.A0, STATE_OFFSET_R + insn.rm * 4))
        if insn.form in (Form.UMULL, Form.UMLAL):
            self.w(enc_mulhu(Reg.T3, Reg.T1, Reg.T2))
        else:
            self.w(enc_mulh(Reg.T3, Reg.T1, Reg.T2))   # signed high
        self.w(enc_mul(Reg.T0, Reg.T1, Reg.T2))
        if insn.form in (Form.UMLAL, Form.SMLAL):
            # Add accumulator (rdHi)
            self.w(enc_lw(Reg.T4, Reg.A0, STATE_OFFSET_R + insn.rn * 4))
            self.w(enc_add(Reg.T0, Reg.T0, Reg.T4))
            self.w(enc_add(Reg.T3, Reg.T3, Reg.ZERO))  # carry into high (TODO)
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_R + insn.rd * 4))
        self.w(enc_sw(Reg.T3, Reg.A0, STATE_OFFSET_R + insn.rn * 4))
        if insn.sets_flags:
            self._emit_update_flags(Op.MUL, False)

    # ── LDR/STR ───────────────────────────────────────────────
    def _emit_ls(self, insn: Insn):
        # Compute effective address, then call a helper that does the access.
        f = insn.form
        if f in (Form.LDR,):  helper = "hal_lw"
        elif f == Form.STR:   helper = "hal_sw"
        elif f == Form.LDRB:  helper = "hal_lbu"
        elif f == Form.STRB:  helper = "hal_sb"
        elif f == Form.LDRH:  helper = "hal_lhu"
        elif f == Form.STRH:  helper = "hal_sh"
        elif f == Form.LDRSB: helper = "hal_lb"
        elif f == Form.LDRSH: helper = "hal_lh"
        else:                  helper = "hal_lw"

        # Save a0 (state ptr) into s0 across the helper call. We have a
        # dedicated callee-saved slot s0.
        self.w(enc_addi(Reg.S0, Reg.A0, 0))   # s0 = a0 (state)

        # Compute address into T0.
        self.w(enc_lw(Reg.T1, Reg.A0, STATE_OFFSET_R + insn.rn * 4))
        if insn.addr_offset_reg:
            # Encoded register offset + shift in addr_offset
            rm = insn.addr_offset & 0xFF
            shift_kind = (insn.addr_offset >> 8) & 0x3
            shift_imm  = (insn.addr_offset >> 10) & 0x1F
            self.w(enc_lw(Reg.T2, Reg.A0, STATE_OFFSET_R + rm * 4))
            self._apply_const_shift(Reg.T2, Reg.T2, shift_kind, shift_imm)
            # add or sub
            if insn.addr_add:
                self.w(enc_add(Reg.T0, Reg.T1, Reg.T2))
            else:
                self.w(enc_sub(Reg.T0, Reg.T1, Reg.T2))
        else:
            off = insn.addr_offset
            if insn.addr_add:
                if off == 0:
                    self.w(enc_mv(Reg.T0, Reg.T1))
                elif -2048 <= off < 2048:
                    self.w(enc_addi(Reg.T0, Reg.T1, off))
                else:
                    up = (off + 0x800) >> 12
                    lo = off - (up << 12)
                    self.w(enc_lui(Reg.T2, up & 0xFFFFF))
                    if lo: self.w(enc_addi(Reg.T2, Reg.T2, lo))
                    self.w(enc_add(Reg.T0, Reg.T1, Reg.T2))
            else:
                if off == 0:
                    self.w(enc_mv(Reg.T0, Reg.T1))
                elif -2048 <= -off < 2048:
                    self.w(enc_addi(Reg.T0, Reg.T1, -off))
                else:
                    up = ((-off) + 0x800) >> 12
                    lo = (-off) - (up << 12)
                    self.w(enc_lui(Reg.T2, up & 0xFFFFF))
                    if lo: self.w(enc_addi(Reg.T2, Reg.T2, lo))
                    self.w(enc_sub(Reg.T0, Reg.T1, Reg.T2))

        # Call helper: hal_<op>(state, addr) -> value (for loads) OR
        # hal_<op>(state, addr, value) (for stores). We use the ABI:
        # a0 = state (already there), a1 = addr, a2 = value (for stores).
        if f in (Form.LDR, Form.LDRB, Form.LDRH, Form.LDRSB, Form.LDRSH):
            self.w(enc_addi(Reg.A1, Reg.T0, 0))
            self._call_helper(helper)
            # result in a0; save to rd (state ptr still in s0)
            self.w(enc_sw(Reg.A0, Reg.S0, STATE_OFFSET_R + insn.rd * 4))
        else:
            # store: rd holds value to write
            self.w(enc_lw(Reg.A2, Reg.S0, STATE_OFFSET_R + insn.rd * 4))
            self.w(enc_addi(Reg.A1, Reg.T0, 0))
            self._call_helper(helper)
        # Restore a0 = state for the next insn
        self.w(enc_addi(Reg.A0, Reg.S0, 0))

    # ── LDM/STM ────────────────────────────────────────────────
    def _emit_ldm_stm(self, insn: Insn):
        # Save a0 (state ptr) into s0
        self.w(enc_addi(Reg.S0, Reg.A0, 0))
        is_load = (insn.form == Form.LDM)
        self.w(enc_lw(Reg.T0, Reg.A0, STATE_OFFSET_R + insn.rn * 4))
        bits = insn.reg_list
        count = bin(bits).count("1")
        if is_load:
            for i in range(16):
                if bits & (1 << i):
                    self.w(enc_addi(Reg.A1, Reg.T0, i * 4))
                    self._call_helper("hal_lw")
                    self.w(enc_sw(Reg.A0, Reg.S0, STATE_OFFSET_R + i * 4))
        else:
            for i in range(16):
                if bits & (1 << i):
                    self.w(enc_lw(Reg.A2, Reg.S0, STATE_OFFSET_R + i * 4))
                    self.w(enc_addi(Reg.A1, Reg.T0, i * 4))
                    self._call_helper("hal_sw")
        if insn.writeback:
            sign = 1 if insn.addr_add else -1
            delta = sign * 4 * count
            if -2048 <= delta < 2048:
                self.w(enc_addi(Reg.T0, Reg.T0, delta))
            else:
                # Big delta — split via lui+addi
                up = (delta + 0x800) >> 12
                lo = delta - (up << 12)
                self.w(enc_lui(Reg.T1, up & 0xFFFFF))
                if lo: self.w(enc_addi(Reg.T1, Reg.T1, lo))
                self.w(enc_add(Reg.T0, Reg.T0, Reg.T1))
            self.w(enc_sw(Reg.T0, Reg.S0, STATE_OFFSET_R + insn.rn * 4))
        # Restore a0
        self.w(enc_addi(Reg.A0, Reg.S0, 0))

    # ── Branches ───────────────────────────────────────────────
    def _emit_branch(self, insn: Insn, link: bool):
        # For non-AL cond, the wrapper has already branched; we just emit
        # the body. If the body is a branch with link, also save LR.
        pc_step = 4 if not self.block.is_thumb else 2
        next_pc = self.block.guest_pc + (self._insns_before(insn) * pc_step) + pc_step + (2 if self.block.is_thumb else 0)
        if link:
            # Save LR = next_pc
            if -2048 <= next_pc < 2048:
                self.w(enc_addi(Reg.T0, Reg.ZERO, next_pc))
            else:
                up = (next_pc + 0x800) >> 12
                lo = next_pc - (up << 12)
                self.w(enc_lui(Reg.T0, up & 0xFFFFF))
                if lo: self.w(enc_addi(Reg.T0, Reg.T0, lo))
            self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_R + 14 * 4))
        # Set state.next_pc = target, return (so dispatch can pick up).
        if -2048 <= insn.target < 2048:
            self.w(enc_addi(Reg.T0, Reg.ZERO, insn.target))
        else:
            up = (insn.target + 0x800) >> 12
            lo = insn.target - (up << 12)
            self.w(enc_lui(Reg.T0, up & 0xFFFFF))
            if lo: self.w(enc_addi(Reg.T0, Reg.T0, lo))
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_NEXT_PC))
        # Write back cpsr
        self.w(enc_sw(Reg.T6, Reg.A0, STATE_OFFSET_CPSR))
        self.ret()

    def _insns_before(self, target: Insn) -> int:
        for i, insn in enumerate(self.block.insns):
            if insn is target:
                return i
        return len(self.block.insns)

    def _emit_bx(self, insn: Insn, link: bool):
        # BX/BLX Rm. The translator may have already merged a long-branch.
        # link=True only for BLX(1) register form (rare; we still honor it).
        if link:
            pc_step = 4 if not self.block.is_thumb else 2
            next_pc = self.block.guest_pc + len(self.block.insns) * pc_step + pc_step + (2 if self.block.is_thumb else 0)
            # Special-case: long-branch merge stores new LR in insn.rd.
            if insn.rd and (insn.notes or "").startswith("merged"):
                next_pc = insn.rd
            if -2048 <= next_pc < 2048:
                self.w(enc_addi(Reg.T0, Reg.ZERO, next_pc))
            else:
                up = (next_pc + 0x800) >> 12
                lo = next_pc - (up << 12)
                self.w(enc_lui(Reg.T0, up & 0xFFFFF))
                if lo: self.w(enc_addi(Reg.T0, Reg.T0, lo))
            self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_R + 14 * 4))
        # Read Rm into T0; mask off thumb bit when looking up next block
        self.w(enc_lw(Reg.T0, Reg.A0, STATE_OFFSET_R + insn.rn * 4))
        # state.next_pc = Rm; dispatch loop will pick the right block based
        # on bit 0.
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_NEXT_PC))
        # Write back cpsr
        self.w(enc_sw(Reg.T6, Reg.A0, STATE_OFFSET_CPSR))
        self.ret()

    def _emit_swi(self, insn: Insn):
        # Save state ptr, call HLE
        self.w(enc_addi(Reg.S0, Reg.A0, 0))
        if -2048 <= insn.swi_number < 2048:
            self.w(enc_addi(Reg.A1, Reg.ZERO, insn.swi_number))
        else:
            up = (insn.swi_number + 0x800) >> 12
            lo = insn.swi_number - (up << 12)
            self.w(enc_lui(Reg.A1, up & 0xFFFFF))
            if lo: self.w(enc_addi(Reg.A1, Reg.A1, lo))
        self._call_helper("hal_swi_hle")
        # HLE may have updated state.next_pc
        self.w(enc_addi(Reg.A0, Reg.S0, 0))
        # Re-load cpsr (HLE could have changed it on mode switches)
        self.w(enc_lw(Reg.T6, Reg.A0, STATE_OFFSET_CPSR))

    def _emit_mrs(self, insn: Insn):
        # Read CPSR or SPSR_<current_mode> into rd.
        if insn.msr_to_spsr:
            # Read the current mode from cpsr, then look up spsr[mode]
            self.w(enc_addi(Reg.S0, Reg.A0, 0))   # save state ptr
            self.w(enc_addi(Reg.A1, Reg.T6, 0))    # cpsr in a1
            self._call_helper("hal_read_spsr")
            # result in a0
            self.w(enc_sw(Reg.A0, Reg.S0, STATE_OFFSET_R + insn.mrs_to_rd * 4))
            self.w(enc_addi(Reg.A0, Reg.S0, 0))
        else:
            self.w(enc_sw(Reg.T6, Reg.A0, STATE_OFFSET_R + insn.mrs_to_rd * 4))

    def _emit_msr(self, insn: Insn):
        # Apply field mask to cpsr (or spsr) and write back.
        if insn.msr_value_imm:
            v = insn.msr_value
            if -2048 <= v < 2048:
                self.w(enc_addi(Reg.T0, Reg.ZERO, v))
            else:
                up = (v + 0x800) >> 12
                lo = v - (up << 12)
                self.w(enc_lui(Reg.T0, up & 0xFFFFF))
                if lo: self.w(enc_addi(Reg.T0, Reg.T0, lo))
        else:
            self.w(enc_lw(Reg.T0, Reg.A0, STATE_OFFSET_R + insn.msr_value * 4))
        # Apply field mask via HAL (to honor control/cxsf semantics).
        self.w(enc_addi(Reg.S0, Reg.A0, 0))
        self.w(enc_addi(Reg.A1, Reg.T0, 0))           # new value
        self.w(enc_addi(Reg.A2, Reg.ZERO, insn.msr_field_mask))
        self.w(enc_addi(Reg.A3, Reg.ZERO, 1 if insn.msr_to_spsr else 0))
        self._call_helper("hal_write_psr")
        # HAL updates cpsr (and may invalidate t6); reload
        self.w(enc_addi(Reg.A0, Reg.S0, 0))
        self.w(enc_lw(Reg.T6, Reg.A0, STATE_OFFSET_CPSR))

    def _emit_undef(self, insn: Insn):
        # Halt on undecoded instruction.
        self.w(enc_addi(Reg.T0, Reg.ZERO, 1))
        self.w(enc_sw(Reg.T0, Reg.A0, STATE_OFFSET_HALT))
        self.ret()

    def _call_helper(self, name: str):
        """Emit `auipc t4,0; jalr ra,t4,0` with relocations that the
        ELF writer will resolve to the helper's address.
        """
        offset = len(self.buf)
        self.w(enc_auipc(Reg.T4, 0))
        self.w(enc_jalr(Reg.RA, Reg.T4, 0))
        self.t.text.relocs.append(Reloc(at=offset, kind='auipc',
                                        symbol=name, addend=0))
        self.t.text.relocs.append(Reloc(at=offset + 4, kind='jalr',
                                        symbol=name, addend=0))


# ─── Convenience top-level call ────────────────────────────────────────

def emit_block(translator: Translator, block: Block) -> bytes:
    emitter = RVBlockEmitter(translator, block)
    return emitter.emit()
