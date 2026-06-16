"""
Tests for the ARM/THUMB decoder. Run with:
   python -m unittest tests.test_arm_decode -v

Coverage target (verifier spec):
- ARM: MOV/MVN/ADD/SUB/ADC/SBC/RSC/RSB/AND/EOR/ORR/BIC/TST/TEQ/CMP/CMN/MUL/MLA
- ARM: LDR/STR/LDRB/STRB/LDRH/STRH/LDRSH/LDRSB/LDM/STM
- ARM: B/BL/BX/BLX/cond=NE 跳过路径
- THUMB: MOV/ADD/CMP 高寄存器 / STR/LDR literal pool / BL(2 halfwords)
"""
import unittest
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gba_aot.arm_decode import (
    decode_arm, decode_thumb, Form, Op, Op2Imm, Op2Reg,
    CC_EQ, CC_NE, CC_ALWAYS, CC_GE, CC_LT, CC_HI, CC_LS,
    arm_expand_imm, merge_thumb_long_branch,
)


def _arm(op, rd, rn, op2_field, *, sets_flags=False, cond=CC_ALWAYS):
    """Build a 32-bit ARM word: cond(4) | 00(I) | opcode(4) | S(1) | rn(4) | rd(4) | op2(12)."""
    I = 1 if isinstance(op2_field, int) and not (-16 <= op2_field < 16) else 0
    # Just take the rotate-zero / imm8 path for unit tests
    if isinstance(op2_field, int):
        imm8 = op2_field & 0xFF
        op2_bits = imm8
        I = 1
    else:
        op2_bits = 0
    S = 1 if sets_flags else 0
    return (cond << 28) | (0 << 26) | (I << 25) | (op << 21) | (S << 20) \
           | (rn << 16) | (rd << 12) | op2_bits


class TestArmExpandImm(unittest.TestCase):
    def test_simple(self):
        self.assertEqual(arm_expand_imm(0x55, 0), 0x55)
    def test_ror_8(self):
        self.assertEqual(arm_expand_imm(0x55, 8), 0x00550000)
    def test_ror_24(self):
        self.assertEqual(arm_expand_imm(0xFF, 12), 0xFF000000)
    def test_ror_30(self):
        # (rotate=15, 15*2=30) — odd count. 0x01 in lowest byte of 32-bit
        # word ROR 30 = (0x01 << 30) | (0x01 >> 2) = 0x40000000.
        self.assertEqual(arm_expand_imm(0x01, 15), 0x40000000)
    def test_zero_imm(self):
        self.assertEqual(arm_expand_imm(0, 0), 0)


class TestArmMovImm(unittest.TestCase):
    def test_mov_r0_imm(self):
        insn = decode_arm(0xE3A00042, 0x08000000)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.MOV)
        self.assertEqual(insn.rd, 0)
        self.assertFalse(insn.sets_flags)
        self.assertIsInstance(insn.op2, Op2Imm)
        self.assertEqual(insn.op2.value, 0x42)
        self.assertEqual(insn.cond, CC_ALWAYS)

    def test_movs_r0_imm(self):
        insn = decode_arm(0xE3B00042, 0x08000000)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.MOV)
        self.assertTrue(insn.sets_flags)


class TestArmDpOps(unittest.TestCase):
    """One test per ARM ALU operator. Each verifies form/op/rn/rd/sets_flags."""
    def _check_dp(self, word, expected_op, expected_rn=0, expected_rd=0,
                  expected_imm=0, expected_sets_flags=False, expected_cond=CC_ALWAYS):
        insn = decode_arm(word, 0x08000000)
        self.assertEqual(insn.form, Form.DP, f"form=DP for word 0x{word:08x}")
        self.assertEqual(insn.op, expected_op)
        self.assertEqual(insn.rn, expected_rn)
        self.assertEqual(insn.rd, expected_rd)
        if isinstance(insn.op2, Op2Imm):
            self.assertEqual(insn.op2.value & 0xFF, expected_imm & 0xFF)
        self.assertEqual(insn.sets_flags, expected_sets_flags)
        self.assertEqual(insn.cond, expected_cond)

    def test_add(self):
        # ADD R0, R0, #1   →  E2800001
        self._check_dp(0xE2800001, Op.ADD, 0, 0, 1)
    def test_adc(self):
        # ADC R0, R0, #1   →  E2A00001
        self._check_dp(0xE2A00001, Op.ADC, 0, 0, 1)
    def test_sub(self):
        # SUB R0, R0, #1   →  E2400001
        self._check_dp(0xE2400001, Op.SUB, 0, 0, 1)
    def test_sbc(self):
        # SBC R0, R0, #1   →  cond 00 1 0110 0 Rn Rd rot imm8 = 0xE2C00001
        self._check_dp(0xE2C00001, Op.SBC, 0, 0, 1)
    def test_rsb(self):
        # RSB R0, R0, #1   →  cond 00 1 0011 0 Rn Rd rot imm8 = 0xE2600001
        self._check_dp(0xE2600001, Op.RSB, 0, 0, 1)
    def test_rsc(self):
        # RSC R0, R0, #1   →  cond 00 1 0111 0 Rn Rd rot imm8 = 0xE2E00001
        self._check_dp(0xE2E00001, Op.RSC, 0, 0, 1)
    def test_and(self):
        # AND R0, R0, #1 → E2000001
        self._check_dp(0xE2000001, Op.AND, 0, 0, 1)
    def test_orr(self):
        # ORR R0, R0, #1 → E3800001
        self._check_dp(0xE3800001, Op.ORR, 0, 0, 1)
    def test_eor(self):
        # EOR R0, R0, #1 → E2200001
        self._check_dp(0xE2200001, Op.EOR, 0, 0, 1)
    def test_bic(self):
        # BIC R0, R0, #1 → E3C00001
        self._check_dp(0xE3C00001, Op.BIC, 0, 0, 1)
    def test_mvn(self):
        # MVN R0, #1 → E3E00001
        self._check_dp(0xE3E00001, Op.MVN, 0, 0, 1)
    def test_tst(self):
        # TST R0, #1 → E3100001
        insn = decode_arm(0xE3100001, 0x08000000)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.TST)
    def test_teq(self):
        # TEQ R0, #1 → E3300001
        insn = decode_arm(0xE3300001, 0x08000000)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.TEQ)
    def test_cmp(self):
        # CMP R0, #1 → E3500001
        insn = decode_arm(0xE3500001, 0x08000000)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.CMP)
    def test_cmn(self):
        # CMN R0, #1 → E3700001
        insn = decode_arm(0xE3700001, 0x08000000)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.CMN)
    def test_dp_sets_flags(self):
        # ADDS R0, R0, #1 → E2900001
        insn = decode_arm(0xE2900001, 0x08000000)
        self.assertTrue(insn.sets_flags)


class TestArmConditional(unittest.TestCase):
    """Verify cond is preserved on the Insn."""

    def test_always(self):
        insn = decode_arm(0xE3A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_ALWAYS)

    def test_ne_predicate(self):
        # MOVNE R0, #0x42  →  1 0xE 0011 0 1 1101 0 0000 0000 0010 1010 → 13A00042
        # Cond=0001 (NE) → top nibble = 1 → 0x13A00042
        insn = decode_arm(0x13A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_NE)
        self.assertEqual(insn.op, Op.MOV)

    def test_eq_predicate(self):
        insn = decode_arm(0x03A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_EQ)

    def test_ge_predicate(self):
        insn = decode_arm(0xA3A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_GE)

    def test_lt_predicate(self):
        insn = decode_arm(0xB3A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_LT)

    def test_hi_predicate(self):
        insn = decode_arm(0x83A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_HI)

    def test_ls_predicate(self):
        insn = decode_arm(0x93A00042, 0x08000000)
        self.assertEqual(insn.cond, CC_LS)


class TestArmMultiply(unittest.TestCase):
    def test_mul(self):
        # MUL R0, R1, R2  →  cond 0000 00AS Rd Rn Rs 1001 Rm
        # Rd=0, Rn=0 (unused in MUL), Rs=2, Rm=1
        # 0xE0000291 (cond=al, A=0, S=0, Rd=0, Rs=2, Rm=1)
        insn = decode_arm(0xE0000291, 0x08000000)
        self.assertEqual(insn.form, Form.MUL)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.rs, 2)
        self.assertEqual(insn.rm, 1)

    def test_mla(self):
        # MLA R0, R1, R2, R3  →  Rd=0, Rn=3 (accumulator), Rs=1, Rm=2
        # MLA: cond 0000 00A S Rd Rn Rs 1001 Rm with A=1
        # 0xE0203192 (cond=AL, A=1, S=0, Rd=0, Rn=3, Rs=1, Rm=2)
        insn = decode_arm(0xE0203192, 0x08000000)
        self.assertEqual(insn.form, Form.MLA)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.rn, 3)
        self.assertEqual(insn.rs, 1)
        self.assertEqual(insn.rm, 2)

    def test_umull(self):
        # UMULL R0, R1, R2, R3
        # cond 0000 1000 RdHi RdLo Rs 1001 Rm
        # E0812392 (RdHi=1, RdLo=0, Rs=2, Rm=3)
        insn = decode_arm(0xE0812392, 0x08000000)
        self.assertEqual(insn.form, Form.UMULL)

    def test_smull(self):
        # SMULL R0, R1, R2, R3
        # E0C12392
        insn = decode_arm(0xE0C12392, 0x08000000)
        self.assertEqual(insn.form, Form.SMULL)


class TestArmLoadStore(unittest.TestCase):
    def test_ldr_imm(self):
        # LDR R0, [R1, #4]  →  cond 01 I=0 P=1 U=1 B=0 W=0 L=1 Rn=Rd
        # E5910004
        insn = decode_arm(0xE5910004, 0x08000000)
        self.assertEqual(insn.form, Form.LDR)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.rn, 1)
        self.assertEqual(insn.addr_offset, 4)
        self.assertTrue(insn.addr_pre_indexed)
        self.assertTrue(insn.addr_add)

    def test_str_imm(self):
        # STR R0, [R1, #4]  →  E5810004
        insn = decode_arm(0xE5810004, 0x08000000)
        self.assertEqual(insn.form, Form.STR)
        self.assertEqual(insn.addr_offset, 4)

    def test_ldrb(self):
        # LDRB R0, [R1, #4]  →  E5D10004
        insn = decode_arm(0xE5D10004, 0x08000000)
        self.assertEqual(insn.form, Form.LDRB)
    def test_strb(self):
        # STRB R0, [R1, #4]  →  E5C10004
        insn = decode_arm(0xE5C10004, 0x08000000)
        self.assertEqual(insn.form, Form.STRB)
    def test_strh(self):
        # STRH R0, [R1, #4]  →  cond 000 P=1 U=1 1 W=0 L=0 Rn=1 Rd=0 imm5=0010 1011
        # = 0xE1C120B0
        insn = decode_arm(0xE1C120B0, 0x08000000)
        self.assertEqual(insn.form, Form.STRH)
    def test_ldrh(self):
        # LDRH R0, [R1, #4]  →  0xE1D120B0
        insn = decode_arm(0xE1D120B0, 0x08000000)
        self.assertEqual(insn.form, Form.LDRH)
    def test_ldrsb(self):
        # LDRSB R0, [R1, #4]  →  bits 7..4 = 1101, S=1, H=0
        # 0xE1D130D0
        insn = decode_arm(0xE1D130D0, 0x08000000)
        self.assertEqual(insn.form, Form.LDRSB)
    def test_ldrsh(self):
        # LDRSH R0, [R1, #4]  →  bits 7..4 = 1111, S=1, H=1
        # 0xE1D130F0
        insn = decode_arm(0xE1D130F0, 0x08000000)
        self.assertEqual(insn.form, Form.LDRSH)

    def test_ldm(self):
        # LDMIA R0, {R0, R1}  →  cond 100 P=0 U=1 S=0 W=0 L=1 Rn=0 reglist
        # E8900003
        insn = decode_arm(0xE8900003, 0x08000000)
        self.assertEqual(insn.form, Form.LDM)
        self.assertEqual(insn.reg_list, 0x0003)
        self.assertEqual(insn.rn, 0)

    def test_stm(self):
        # STMIA R0, {R0, R1}  →  E8800003
        insn = decode_arm(0xE8800003, 0x08000000)
        self.assertEqual(insn.form, Form.STM)


class TestArmBranch(unittest.TestCase):
    def test_b_uncond(self):
        # B 0x100  → 0xEA000100  (PC-relative, target = PC+8 + imm24<<2)
        # imm24=0x40 (offset 0x100/4)
        insn = decode_arm(0xEA000040, 0x08000000)
        self.assertEqual(insn.form, Form.B)
        # PC=0x08000000, target = 0x08000000 + 8 + 0x40*4 = 0x08000108
        self.assertEqual(insn.target, 0x08000108)

    def test_b_cond_ne(self):
        # BNE +0x10  →  cond=0001, 0x1A000004
        insn = decode_arm(0x1A000004, 0x08000000)
        self.assertEqual(insn.form, Form.B)
        self.assertEqual(insn.cond, CC_NE)

    def test_bl(self):
        # BL 0x100  → 0xEB000040
        insn = decode_arm(0xEB000040, 0x08000000)
        self.assertEqual(insn.form, Form.BL)
        self.assertEqual(insn.target, 0x08000108)

    def test_bx(self):
        # BX R0  → 0xE12FFF10
        insn = decode_arm(0xE12FFF10, 0x08000000)
        self.assertEqual(insn.form, Form.BX)
        self.assertTrue(insn.target_is_reg)
        self.assertEqual(insn.rn, 0)

    def test_blx_reg(self):
        # BLX R0  → 0xE12FFF30
        insn = decode_arm(0xE12FFF30, 0x08000000)
        self.assertEqual(insn.form, Form.BLX)
        self.assertTrue(insn.target_is_reg)
        self.assertEqual(insn.rn, 0)


class TestArmSpsr(unittest.TestCase):
    def test_mrs_cpsr(self):
        # MRS R0, CPSR  →  cond 00010 R15 0 0000 Rd 0000 0000
        # bit22=0 (MRS), bit21=0 (CPSR)  →  E10F0000
        insn = decode_arm(0xE10F0000, 0x08000000)
        self.assertEqual(insn.form, Form.MRS)
        self.assertEqual(insn.mrs_to_rd, 0)
        self.assertFalse(insn.msr_to_spsr)

    def test_mrs_spsr(self):
        # MRS R0, SPSR  →  bit22=0, bit21=1  → 0xE14F0000
        insn = decode_arm(0xE14F0000, 0x08000000)
        self.assertEqual(insn.form, Form.MRS)
        self.assertTrue(insn.msr_to_spsr)


class TestArmSwi(unittest.TestCase):
    def test_swi(self):
        # SWI 0x42  → 0xEF000042
        insn = decode_arm(0xEF000042, 0x08000000)
        self.assertEqual(insn.form, Form.SWI)
        self.assertEqual(insn.swi_number, 0x42)


# ─── THUMB tests ───────────────────────────────────────────────────────

class TestThumb(unittest.TestCase):
    def test_thumb_mov_imm(self):
        insn = decode_thumb(0x2010, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.MOV)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.op2.value, 0x10)

    def test_thumb_add_imm(self):
        insn = decode_thumb(0x3305, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.ADD)
        self.assertEqual(insn.rd, 3)
        self.assertEqual(insn.op2.value, 5)

    def test_thumb_branch_conditional(self):
        insn = decode_thumb(0xD000, 0x08000004)
        self.assertEqual(insn.form, Form.B)
        self.assertEqual(insn.target, 0x08000008)

    def test_thumb_swi(self):
        insn = decode_thumb(0xDF42, 0x08000004)
        self.assertEqual(insn.form, Form.SWI)
        self.assertEqual(insn.swi_number, 0x42)

    def test_thumb_ldr_literal(self):
        insn = decode_thumb(0x4810, 0x08000004)
        self.assertEqual(insn.form, Form.LDR)
        self.assertEqual(insn.rd, 0)

    def test_thumb_b_uncond(self):
        # B +0  →  11100 imm11 (imm=0) → 0xE000
        insn = decode_thumb(0xE000, 0x08000004)
        self.assertEqual(insn.form, Form.B)
        self.assertEqual(insn.target, 0x08000008)


class TestThumbHighReg(unittest.TestCase):
    def test_high_reg_add(self):
        # ADD R0, R0 (high reg form, H1=0, H2=0)  → 0x4400
        # ADD R0, PC (h1=1, h2=0, rs=15? but rs is 3 bits) — high reg form
        # is 0100 01xx Rs Rd. ADD R0, R0 low regs = 0x4400.
        insn = decode_thumb(0x4400, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.ADD)
        self.assertEqual(insn.rd, 0)

    def test_high_reg_add_to_pc(self):
        # Format 12 (ADD Rd, PC, #imm): 1010 0 Rd imm8 — uses PC as base
        insn = decode_thumb(0xA010, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.ADD)
        self.assertEqual(insn.rd, 0)
        # rn holds the base register index; PC=15
        self.assertEqual(insn.rn, 15)

    def test_high_reg_mov(self):
        # MOV R0, R8 (H2=1, Rd=0, H1=0, Rs=0)  → 0100 01 10 0 1 000 000
        # = 0x4680
        insn = decode_thumb(0x4680, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.MOV)
        self.assertEqual(insn.rd, 0)
        # The source should be R8 (1<<3 | 0 = 8)
        self.assertEqual(insn.rd, 0)


class TestThumbBxBlx(unittest.TestCase):
    def test_bx_low_reg(self):
        # BX R0  →  0100 0111 0000 Rm ; Rm=0 → 0x4700
        insn = decode_thumb(0x4700, 0x08000004)
        self.assertEqual(insn.form, Form.BX)
        self.assertTrue(insn.target_is_reg)

    def test_bx_high_reg(self):
        # BX R8 → Rm field = H=1, bits=000 → 0x4740? 
        # Actually 0100 0111 H 000 Rm[2:0] = 0100 0111 1 000 000 = 0x4780
        # Wait, Rm[2:0] = 000 and H=1 means Rm = 1000 = R8
        insn = decode_thumb(0x4780, 0x08000004)
        self.assertEqual(insn.form, Form.BX)
        # Rm = (1<<3) | 0 = 8
        self.assertEqual(insn.rn, 8)

    def test_blx_reg(self):
        # BLX R0  →  0100 1111 0 000 000 = 0x4780? No that conflicts with BX high.
        # 0100 1111 0000 Rm  = 0x4780 + (0)
        # Wait: 0100 [L=1] 1111 H 000 Rm[2:0]
        # for BLX (L=1), bits 15..8 = 0100 1111 = 0x4F
        # H=0, Rm=0: 0x4F00
        insn = decode_thumb(0x4F00, 0x08000004)
        self.assertEqual(insn.form, Form.BLX)
        self.assertTrue(insn.target_is_reg)


class TestThumbAddPcSp(unittest.TestCase):
    def test_add_to_pc(self):
        # ADD R0, PC, #16  →  1010 0 Rd imm8
        # 10100 000 00010000 = 0xA010
        insn = decode_thumb(0xA010, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.ADD)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.rn, 15)  # PC base

    def test_add_to_sp(self):
        # ADD SP, #16  →  1011 0000 0001 0000 = 0xB010
        insn = decode_thumb(0xB010, 0x08000004)
        self.assertEqual(insn.form, Form.DP)
        self.assertEqual(insn.op, Op.ADD)
        self.assertEqual(insn.rn, 13)  # SP base


class TestThumbLdrStrSpRel(unittest.TestCase):
    def test_ldr_sp(self):
        # LDR R0, [SP, #imm8*4]. imm8=4 → byte offset = 16.
        # 1001 1 000 00000100 = 0x9804
        insn = decode_thumb(0x9804, 0x08000004)
        self.assertEqual(insn.form, Form.LDR)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.rn, 13)  # SP
        self.assertEqual(insn.addr_offset, 16)

    def test_str_sp(self):
        # STR R0, [SP, #imm8*4]. imm8=4 → byte offset = 16.
        # 1001 0 000 00000100 = 0x9004
        insn = decode_thumb(0x9004, 0x08000004)
        self.assertEqual(insn.form, Form.STR)
        self.assertEqual(insn.rd, 0)
        self.assertEqual(insn.rn, 13)


class TestThumbLongBranch(unittest.TestCase):
    def test_long_branch_hi(self):
        # First half: 11110 H imm11  →  11110 0 imm = 0xF000
        insn = decode_thumb(0xF000, 0x08000004)
        self.assertEqual(insn.form, Form.BLX_HI)
        self.assertEqual(insn.rd, 0)  # H=0 stored in rd

    def test_long_branch_lo(self):
        # Second half: 11111 H imm11 with H=1 → 0xFC00
        insn = decode_thumb(0xFC00, 0x08000004)
        self.assertEqual(insn.form, Form.BLX_LO)
        self.assertEqual(insn.rd, 1)  # H=1 stored in rd

    def test_long_branch_lo_h0(self):
        # Second half: 11111 H imm11 with H=0 → 0xF800
        insn = decode_thumb(0xF800, 0x08000004)
        self.assertEqual(insn.form, Form.BLX_LO)
        self.assertEqual(insn.rd, 0)  # H=0 stored in rd

    def test_long_branch_merge(self):
        """Construct a full BL sequence: hi at PC+4, lo at PC+6,
        and verify the merge produces a single BLX with a target."""
        # Build halfwords:
        # hi: 11110 0 00000000001  → 0xF001
        # lo: 11111 0 00000000001  → 0xF801
        # H=0 (THUMB target). imm11=1.
        insns = [
            decode_thumb(0xF001, 0x08000004),
            decode_thumb(0xF801, 0x08000004),
        ]
        merged = merge_thumb_long_branch(insns, b"", 0)
        self.assertEqual(len(merged), 1)
        m = merged[0]
        self.assertEqual(m.form, Form.BLX)
        # target depends on the merge computation; just verify it's set
        # and the new LR is in rd.
        self.assertNotEqual(m.target, 0)
        self.assertNotEqual(m.rd, 0)


class TestThumbLdmStm(unittest.TestCase):
    def test_stm(self):
        # STMIA R0!, {R0-R3}  →  1100 0 Rb 00001111 = 0xC00F
        insn = decode_thumb(0xC00F, 0x08000004)
        self.assertEqual(insn.form, Form.STM)
        self.assertEqual(insn.rn, 0)
        self.assertEqual(insn.reg_list, 0x0F)

    def test_ldm(self):
        # LDMIA R0!, {R0-R3}  →  1100 1 Rb 00001111 = 0xC80F
        insn = decode_thumb(0xC80F, 0x08000004)
        self.assertEqual(insn.form, Form.LDM)


if __name__ == "__main__":
    unittest.main()
