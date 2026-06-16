# SMC (Self-Modifying Code) — Design Notes

## Why SMC matters for an AOT GBA compiler

The GBA lets games write THUMB instructions to **IWRAM** (0x03000000..0x03007FFF, 32 KB)
at runtime, then branch to them. Many real games (and several BIOS routines like
`CpuSet`/`CpuFastSet`) do this for code that has to be generated dynamically, for
self-modifying trampolines, or to switch between two instruction sequences based
on a runtime flag.

A pure offline-AOT compiler can't see these writes — they're at runtime, long
after the AOT pass has produced the ELF. So the AOT-compiled blocks whose guest
PCs fall inside the modified range will execute stale (or wrong) instructions
if nothing else is done.

## Design choice: detect + invalidate, fall back to interpreter

We chose **detect + invalidate + interpreter fallback** over more invasive
alternatives (e.g. always-interpret IWRAM, or hash-the-region-and-retranslate
at runtime). The trade-offs:

| Approach | Pro | Con |
| --- | --- | --- |
| **detect + invalidate + interp fallback** *(chosen)* | Zero overhead on the hot path (the SMC hook is one `if (REG_IWRAM)` per store); falls back to a known-correct path | Once SMC fires, performance drops to interpreter speed until recompile |
| Always-interpret IWRAM | Simpler | Every IWRAM access is slow, even for data |
| Re-translate at runtime | Stays in AOT after the second compile | Adds a runtime GBA-to-RV32 translator; ~6–10 KB of code; needs its own AOT-RT API surface |
| Memory-map traps (page protection) | Precise | GBA HAL doesn't have mmap; the underlying device has no MMU |

The chosen approach is the simplest one that produces correct behavior: if a
write lands in IWRAM, we invalidate any AOT block that contains that range; the
dispatch loop then runs the block through `hal_interp_one_insn` (a per-instruction
interpreter) until an SMC-stable recompile is triggered. Games that never write
IWRAM (the common case) pay nothing.

## Components

### 1. C-side: `hal_c/runtime.c::smc_invalidate_range`

A static helper that walks `block_table[]` (emitted by the ELF writer at link
time) and replaces any `fn` pointer in entries whose `[pc, pc_end)` range
overlaps the dirty window. The block_table itself is writable (the linker
places it in a `.data`-style section); the `fn = 0` write is a plain store.

`hal_sw` / `hal_sb` / `hal_sh` call this helper when the destination is in
`REG_IWRAM` (see `decode_region`). The check is one range comparison and is
inlined into the store helpers.

`hal_dispatch_block(state, pc)` looks the block up by `pc`; if the entry's
`fn` is 0 (invalidated) it falls through to `hal_interp_one_insn` for that PC
and continues interpreting until it reaches an AOT block again.

### 2. Python-side: `gba_aot/translate.py::Translator`

A small in-process block cache that mirrors the C-side bookkeeping so that
the AOT compiler itself can detect and respect invalidations at *build* time
(e.g. when shipping a partially-overlaid ROM image, or when the AOT tool
itself wants to reason about which PCs are safe to skip).

```
Translator.invalidate_range(lo: int, hi: int) -> int
Translator.invalidate_block_at(pc: int) -> bool
Translator.is_valid(pc: int) -> bool
```

The block cache stores `Block` entries with a `last_guest_pc` field that
captures the byte-after-last-instruction. `invalidate_range` marks a block
invalid iff `block.last_guest_pc > lo and block.pc < hi` — half-open
overlap, the same convention the C side uses.

### 3. AOT integration: dispatch path

The top-level `block_entry()` (emitted by `Translator._emit_dispatch`) calls
`hal_dispatch_block(state, next_pc)` rather than the old `hal_jump_to`. The
new helper either:

- runs the AOT block directly if `block_table[i].fn != 0`, or
- calls `hal_interp_one_insn` in a loop until either `state.halt` is set
  (game wants to exit) or `next_pc` lands on a still-valid AOT block.

## SMC-stable recompile (future work)

The current interpreter is a halt-on-unknown stub. A real interpreter would
be needed for the SMC path to be useful; the alternative is a "SMC-stable
recompile" pass that re-runs the AOT pipeline on the current ROM-with-overlay
state once SMC settles. This is out of scope for the current task but the
cache API and the dispatch entry point are designed to make the swap-in
mechanical.

## Edge cases

1. **Cross-page writes** — `smc_invalidate_range` is called per-store, so
   a 16-byte aligned `STRD` that crosses a block boundary will invalidate
   both neighbors (the loop iterates all blocks).

2. **Self-modifying BIOS stub** — the BIOS HLE for `CpuSet` (SWI 0x0B) calls
   `hal_lw`/`hal_sw` directly, so SMC detection still triggers. This is
   the *correct* behavior: a `CpuSet` that copies a small instruction
   sequence into IWRAM and then jumps to it will run via the interpreter
   path until the next recompile.

3. **Cache-line granularity** — we invalidate on a single store, not on
   a cache-line. For 1-byte/2-byte/4-byte stores this is precise; for
   larger block writes (e.g. `CpuFastSet` at SWI 0x0C) the helper still
   walks every block, which is O(N) but N is small (tens to a few hundred
   blocks for a real game).

4. **Threading / re-entrancy** — single-threaded HAL; no concurrency
   concerns.

## Test coverage (`tests/test_smc.py`)

- `TestIWRAMDetection` (6 cases): boundary checks for the IWRAM window
  (low, mid, top, above, below, and an EWRAM address that must NOT
  trigger SMC).
- `TestBlockOverlap` (6 cases): the half-open overlap predicate at all
  four edges (full block, start, end-1, below, above, touching).
- `TestSMCEndToEnd` (2 cases): the full invalidation walk over a
  `blocks` set, including a non-overlap case that must leave the
  block valid.

These tests re-implement the C predicates in Python to keep the
`unittest` runner self-contained — the C side is verified at
integration time by the build tests.
