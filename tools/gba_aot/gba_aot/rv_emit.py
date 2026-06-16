"""
RV32IMC assembler writer.

We generate GAS-compatible RISC-V assembly text — easy to debug, inspect,
and feed into `riscv32-esp-elf-as` for the final ELF. For the standalone
ELF path (no external assembler), see `elf_writer.py`.

Register usage convention (RV32 has 32, of which a0..a7 are arg regs;
ra/s0..s11 are callee-saved):
  - a0    = guest r0..r15 backing pointer (we'll see — see strategy below)
  - a1..a7 = scratch regs for translation
  - s0..s11 = callee-saved (persistent across blocks if used)

Strategy:
  We model ARM7TDMI's 16 general registers as a struct in RAM and access
  them through a base pointer (a0). For each translated block we emit
  straight-line RV32 instructions that read/write the struct fields.

  Memory access uses the standard ABI: lw/sw with explicit offset.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from enum import IntEnum
from typing import List, Optional, Union


# RV32 register numbers
class Reg(IntEnum):
    ZERO = 0; RA = 1; SP = 2; GP = 3; TP = 4
    T0 = 5; T1 = 6; T2 = 7
    S0 = 8; S1 = 9
    A0 = 10; A1 = 11; A2 = 12; A3 = 13; A4 = 14; A5 = 15; A6 = 16; A7 = 17
    S2 = 18; S3 = 19; S4 = 20; S5 = 21; S6 = 22; S7 = 23; S8 = 24; S9 = 25; S10 = 26; S11 = 27
    T3 = 28; T4 = 29; T5 = 30; T6 = 31


# Standard RV32IMC instruction encoders
def _enc_r(funct7, rs2, rs1, funct3, rd, opcode):
    return ((funct7 & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) \
           | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_addi(rd, rs1, imm):      return (imm << 20) | (rs1 << 15) | (0x0 << 12) | (rd << 7) | 0x13
def enc_lui(rd, imm20):           return (imm20 << 12) | (rd << 7) | 0x37
def enc_auipc(rd, imm20):         return (imm20 << 12) | (rd << 7) | 0x17
def enc_add(rd, rs1, rs2):        return _enc_r(0x00, rs2, rs1, 0x0, rd, 0x33)
def enc_sub(rd, rs1, rs2):        return _enc_r(0x20, rs2, rs1, 0x0, rd, 0x33)
def enc_and(rd, rs1, rs2):        return _enc_r(0x00, rs2, rs1, 0x7, rd, 0x33)
def enc_or(rd, rs1, rs2):         return _enc_r(0x00, rs2, rs1, 0x6, rd, 0x33)
def enc_xor(rd, rs1, rs2):        return _enc_r(0x00, rs2, rs1, 0x4, rd, 0x33)
def enc_slt(rd, rs1, rs2):        return _enc_r(0x00, rs2, rs1, 0x2, rd, 0x33)
def enc_sltu(rd, rs1, rs2):       return _enc_r(0x00, rs2, rs1, 0x3, rd, 0x33)
def enc_slli(rd, rs1, shamt):     return ((shamt & 0x1F) << 20) | (rs1 << 15) | (0x1 << 12) | (rd << 7) | 0x13
def enc_srli(rd, rs1, shamt):     return ((shamt & 0x1F) << 20) | (rs1 << 15) | (0x5 << 12) | (rd << 7) | 0x13
def enc_srai(rd, rs1, shamt):     return ((0x20 | (shamt & 0x1F)) << 20) | (rs1 << 15) | (0x5 << 12) | (rd << 7) | 0x13
def enc_sltiu(rd, rs1, imm):      return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x3 << 12) | (rd << 7) | 0x13
def enc_xori(rd, rs1, imm):       return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x4 << 12) | (rd << 7) | 0x13
def enc_andi(rd, rs1, imm):       return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x7 << 12) | (rd << 7) | 0x13
def enc_lw(rd, rs1, imm):         return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x2 << 12) | (rd << 7) | 0x03
def enc_sw(rs2, rs1, imm):
    imm = imm & 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (0x2 << 12) | ((imm & 0x1F) << 7) | 0x23
def enc_lbu(rd, rs1, imm):        return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x4 << 12) | (rd << 7) | 0x03
def enc_lb(rd, rs1, imm):         return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x0 << 12) | (rd << 7) | 0x03
def enc_lhu(rd, rs1, imm):        return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x5 << 12) | (rd << 7) | 0x03
def enc_lh(rd, rs1, imm):         return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x1 << 12) | (rd << 7) | 0x03
def enc_sb(rs2, rs1, imm):
    imm = imm & 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (0x0 << 12) | ((imm & 0x1F) << 7) | 0x23
def enc_sh(rs2, rs1, imm):
    imm = imm & 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (0x1 << 12) | ((imm & 0x1F) << 7) | 0x23
def enc_mul(rd, rs1, rs2):        return _enc_r(0x01, rs2, rs1, 0x0, rd, 0x33)   # requires M
def enc_mulh(rd, rs1, rs2):       return _enc_r(0x01, rs2, rs1, 0x1, rd, 0x33)   # signed high
def enc_mulhu(rd, rs1, rs2):      return _enc_r(0x01, rs2, rs1, 0x3, rd, 0x33)   # unsigned high
def enc_jal(rd, imm):             return ((imm >> 12 & 0xFF) << 12) | ((imm >> 11 & 1) << 20) | ((imm >> 1 & 0x3FF) << 21) | ((imm >> 20 & 1) << 31) | (rd << 7) | 0x6F
def enc_jalr(rd, rs1, imm):       return ((imm & 0xFFF) << 20) | (rs1 << 15) | (0x0 << 12) | (rd << 7) | 0x67
def enc_beq(rs1, rs2, imm):       return ((imm >> 11 & 1) << 31) | ((imm >> 1 & 0x3FF) << 21) | (rs2 << 20) | (rs1 << 15) | (0x0 << 12) | ((imm >> 5 & 0x3F) << 25) | 0x63
def enc_bne(rs1, rs2, imm):       return ((imm >> 11 & 1) << 31) | ((imm >> 1 & 0x3FF) << 21) | (rs2 << 20) | (rs1 << 15) | (0x1 << 12) | ((imm >> 5 & 0x3F) << 25) | 0x63
def enc_blt(rs1, rs2, imm):       return ((imm >> 11 & 1) << 31) | ((imm >> 1 & 0x3FF) << 21) | (rs2 << 20) | (rs1 << 15) | (0x4 << 12) | ((imm >> 5 & 0x3F) << 25) | 0x63
def enc_bge(rs1, rs2, imm):       return ((imm >> 11 & 1) << 31) | ((imm >> 1 & 0x3FF) << 21) | (rs2 << 20) | (rs1 << 15) | (0x5 << 12) | ((imm >> 5 & 0x3F) << 25) | 0x63
def enc_bltu(rs1, rs2, imm):      return ((imm >> 12 & 0x7FF) << 25) | ((imm >> 1 & 0x3FF) << 21) | (rs2 << 20) | (rs1 << 15) | (0x6 << 12) | ((imm >> 11 & 1) << 31) | 0x63
def enc_bgeu(rs1, rs2, imm):      return ((imm >> 12 & 0x7FF) << 25) | ((imm >> 1 & 0x3FF) << 21) | (rs2 << 20) | (rs1 << 15) | (0x7 << 12) | ((imm >> 11 & 1) << 31) | 0x63
def enc_ret():                    return 0x00008067
def enc_nop():                    return 0x00000013  # addi x0,x0,0
def enc_mv(rd, rs):               return enc_addi(rd, rs, 0)


# ─── Assembler / emitter ────────────────────────────────────────────────

@dataclass
class Reloc:
    """A relocation request: at byte offset `at`, the linker must patch
    in a 32-bit value such that the relocation is satisfied."""
    at: int                       # byte offset in .text
    kind: str                     # 'lo' | 'hi' | 'abs' | 'pc' etc.
    symbol: str                   # label to resolve against
    addend: int = 0


class Section:
    """A binary section being assembled."""
    def __init__(self, name: str):
        self.name = name
        self.bytes = bytearray()
        self.relocs: List[Reloc] = []
        # Map of label → byte offset
        self.labels: dict[str, int] = {}

    def label(self, name: str):
        self.labels[name] = len(self.bytes)

    def emit_word(self, word: int):
        """Emit a 32-bit little-endian word."""
        self.bytes += word.to_bytes(4, "little")

    def emit_bytes(self, data: bytes):
        self.bytes += data

    def size(self) -> int:
        return len(self.bytes)


class AsmProgram:
    """Top-level assembler: holds sections, symbols."""
    def __init__(self):
        self.sections: dict[str, Section] = {}
        self.global_labels: set[str] = set()
        self.entry_label = "_start"

    def section(self, name: str) -> Section:
        if name not in self.sections:
            self.sections[name] = Section(name)
        return self.sections[name]

    def label_global(self, name: str):
        self.global_labels.add(name)

    def to_text(self) -> str:
        """Render as GAS-like text — handy for debugging before ELF writer."""
        lines = []
        for sec in self.sections.values():
            lines.append(f".section .{sec.name}, \"a\"")
            lines.append(f".global {sec.name}_start")
            lines.append(f"{sec.name}_start:")
            for name, off in sorted(sec.labels.items(), key=lambda kv: kv[1]):
                lines.append(f"{name}:")
                # Render bytes from previous label/offset to here
            lines.append(f"# {sec.name}: {sec.size()} bytes, {len(sec.labels)} labels")
        return "\n".join(lines)
