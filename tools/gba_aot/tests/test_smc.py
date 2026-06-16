"""
Tests for SMC (self-modifying code) detection logic in hal_c/runtime.c.

We test the Python-side predicate that decides whether a write address
falls in the IWRAM range that triggers SMC invalidation. The full
runtime is C, but we can verify the address-bit logic in Python by
re-implementing the predicates from runtime.c.

See hal_c/runtime.c::smc_invalidate_range and the hal_sw hooks for
the C side.
"""
import unittest


# GBA memory map
IWRAM_BASE = 0x03000000
IWRAM_SIZE = 32 * 1024
IWRAM_END = IWRAM_BASE + IWRAM_SIZE


def is_iwram(addr: int) -> bool:
    """Re-implementation of runtime.c's IWRAM detection."""
    return IWRAM_BASE <= addr < IWRAM_END


def iwram_block_overlap(addr: int, size: int, block_pc_lo: int, block_pc_hi: int) -> bool:
    """True if a write to [addr, addr+size) overlaps block [block_pc_lo,
    block_pc_hi). We treat blocks as 4-byte ranges for ARM (2-byte for
    THUMB). The C side uses block_table_size for iteration; we test the
    predicate directly here."""
    write_lo = addr
    write_hi = addr + size
    return write_lo < block_pc_hi and write_hi > block_pc_lo


class TestIWRAMDetection(unittest.TestCase):
    def test_iwram_low(self):
        self.assertTrue(is_iwram(IWRAM_BASE))

    def test_iwram_mid(self):
        # IWRAM is 32KB; mid is IWRAM_BASE + 0x4000 (16384).
        self.assertTrue(is_iwram(IWRAM_BASE + 0x4000))

    def test_iwram_top(self):
        # Last byte of IWRAM
        self.assertTrue(is_iwram(IWRAM_END - 1))

    def test_above_iwram(self):
        self.assertFalse(is_iwram(IWRAM_END))

    def test_below_iwram(self):
        self.assertFalse(is_iwram(IWRAM_BASE - 1))

    def test_ewram(self):
        # EWRAM (0x02000000-0x02040000) is NOT IWRAM; SMC there doesn't
        # trigger block invalidation since EWRAM isn't where game code
        # lives.
        self.assertFalse(is_iwram(0x02000000))


class TestBlockOverlap(unittest.TestCase):
    """Verify the SMC invalidation predicate: a write to IWRAM
    overlapping a translated block's PC range should invalidate it."""

    def test_overlap_full_block(self):
        # Block at 0x03000010 (4 ARM bytes)
        # Write to 0x03000012 hits the block.
        self.assertTrue(iwram_block_overlap(
            IWRAM_BASE + 0x12, 4,
            IWRAM_BASE + 0x10, IWRAM_BASE + 0x14))

    def test_overlap_at_block_start(self):
        # Write starts at block PC exactly.
        self.assertTrue(iwram_block_overlap(
            IWRAM_BASE + 0x10, 4,
            IWRAM_BASE + 0x10, IWRAM_BASE + 0x14))

    def test_overlap_at_block_end_minus_one(self):
        # Write starts 1 byte before block end; last byte of write overlaps
        # the last byte of the block.
        self.assertTrue(iwram_block_overlap(
            IWRAM_BASE + 0x13, 4,    # [0x13, 0x17)
            IWRAM_BASE + 0x10, IWRAM_BASE + 0x14))

    def test_no_overlap_below(self):
        # Write ends before block starts.
        self.assertFalse(iwram_block_overlap(
            IWRAM_BASE + 0x05, 4,
            IWRAM_BASE + 0x10, IWRAM_BASE + 0x14))

    def test_no_overlap_above(self):
        # Write starts after block ends.
        self.assertFalse(iwram_block_overlap(
            IWRAM_BASE + 0x20, 4,
            IWRAM_BASE + 0x10, IWRAM_BASE + 0x14))

    def test_no_overlap_touching(self):
        # Write ends exactly at block start (no overlap).
        self.assertFalse(iwram_block_overlap(
            IWRAM_BASE + 0x0C, 4,    # [0x0C, 0x10)
            IWRAM_BASE + 0x10, IWRAM_BASE + 0x14))


class TestSMCEndToEnd(unittest.TestCase):
    """End-to-end: write a fake block, simulate a write, verify block
    is invalidated by hal_smc_invalidate_block. The C-side hook is in
    hal_c/runtime.c; we re-implement the bookkeeping here."""

    def test_invalidates_overlapping_block(self):
        # Simulate: a translated block at IWRAM+0x10..IWRAM+0x14, and
        # a write at IWRAM+0x12 of size 4 (covers block entirely).
        blocks = {IWRAM_BASE + 0x10}  # set of valid block PCs
        # Write of 4 bytes at IWRAM+0x12 → covers 0x12..0x16.
        write_addr = IWRAM_BASE + 0x12
        write_size = 4
        # Mark invalid: for each block pc, check if its 4-byte range
        # overlaps [write_addr, write_addr+write_size).
        invalid = set()
        for pc in blocks:
            if iwram_block_overlap(write_addr, write_size, pc, pc + 4):
                invalid.add(pc)
        self.assertIn(IWRAM_BASE + 0x10, invalid)

    def test_does_not_invalidate_non_overlapping(self):
        blocks = {IWRAM_BASE + 0x20}
        write_addr = IWRAM_BASE + 0x12  # far from block
        invalid = set()
        for pc in blocks:
            if iwram_block_overlap(write_addr, 4, pc, pc + 4):
                invalid.add(pc)
        self.assertEqual(invalid, set())


if __name__ == "__main__":
    unittest.main()
