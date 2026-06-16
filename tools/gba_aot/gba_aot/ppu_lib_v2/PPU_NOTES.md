# PPU Integration Notes (ppu_lib_v2)

## Goal

Integrate the **real** mGBA software renderer (vendored verbatim from
upstream) as a static library `libppu.a` for the AOT runtime. The
runtime's `hal_ppu_render()` in `hal_c/runtime.c` drives the renderer
over the live GBA memory state and writes RGB565 LE to
`gba_framebuf[]`.

## Why `ppu_lib_v2/` (not `ppu_lib/`)

The original `ppu_lib/` directory contains a phantom 186-byte file
named `NUL` (Windows reserved device name; a `cmd /c mkdir` artifact
from earlier experimentation). This blocks `mavis-trash` from
recursively removing the directory. We work in a fresh
`ppu_lib_v2/` directory to side-step that legacy issue. The v2
directory contains the same vendored mGBA source files, the same
`mgba_shim.h`, the same `Makefile`, the same `test_ppu_standalone.c`,
and the same `PPU_NOTES.md` (rewritten for Phase 2). There is no
NUL phantom in v2.

## What's in the directory

- `video-software.c` — upstream mGBA software renderer (real one,
  not a simplified reimplementation).
- `software-mode0.c` — mGBA mode-0 (text/tiled BG) renderer.
- `software-bg.c` — mGBA tiled BG renderer.
- `software-obj.c` — mGBA OBJ/sprite renderer.
- `common.c` — mGBA renderer-common helpers.
- `cache-set.c` — mGBA cache-set allocator (referenced by the above).
- `software-private.h` — internal renderer types shared by the .c files.
- `Makefile` — builds `libppu.a` from the mGBA-derived sources via a
  `mgba_shim.h` force-include header. `make test` compiles + runs a
  small standalone C harness.
- `mgba_shim.h` — self-contained header that defines every type / enum
  / macro / symbol the renderer actually touches, so the mGBA sources
  compile in isolation (without dragging in the rest of the mGBA core).
- `test_ppu_standalone.c` — host harness that instantiates a
  `GBAVideoSoftwareRenderer`, drives it with hand-built state, and
  checks known pixel outputs (9 checks total: 3 forced-blank, 3
  mode 5, 3 mode 3).
- `libppu.a` — produced by `make` (build artifact; not in VCS).

## shim architecture (mgba_shim.h)

The mGBA software renderer transitively depends on ~30 files of
the mGBA core (ARM CPU, GBACore, mCacheSet, mTimingEvent, util).
We do NOT pull all of that in. Instead, every mGBA-derived .c file
is force-pre-included with `mgba_shim.h`, a self-contained header
that defines the small subset of types, enums, bitfield macros, and
helper functions the renderer actually touches. The corresponding
system `<mgba/...>` include paths are satisfied by empty stub
headers in matching subdirectories (`mgba/`, `mgba-util/`, `gba/`).

The shim uses the upstream-style `DECL_BITFIELD` / `DECL_BITS` pattern
(typedef uint16_t + inline Is/Get/Set functions). An earlier attempt
used struct types, which didn't match the upstream sources.

The shim also provides no-op stubs for the mGBA tile/bitmap/map
cache system (which is huge in upstream — the renderer's writes
invalidate the cache, but the cache itself is never read during
render in this integration).

## Driving the renderer from `hal_ppu_render()`

`hal_ppu_render()` in `hal_c/runtime.c` is the runtime's frame
callback. It:

1. Allocates a static `mColor gba_mcolor_buf[240*160]` (75 KB, in
   IWRAM) for the renderer's output.
2. Creates a static `GBAVideoSoftwareRenderer` lazily on first
   call, wires its `vram`/`palette`/`oam`/`outputBuffer` pointers
   to the runtime's globals, calls `init()`.
3. Sets `dispcnt` from `gba_io[0]`, marks all scanlines dirty.
4. Sets `bg[2].enabled = -2` before each `drawScanline()` so the
   renderer's 4-state BG enable machine transitions
   `wasActive < 0 && active → ENABLED_MAX` and the BG layer
   actually paints pixels.
5. Calls `drawScanline()` 160 times, then `finishFrame()`.
6. Converts the mColor buffer to RGB565 LE and writes to
   `gba_framebuf[]`.

## Driving the renderer from a test harness — gotchas

The mGBA renderer has subtle invariants that matter for unit testing
(it doesn't matter for real games, which drive the renderer through
the normal GBA IO register write path):

1. **Palette[0] controls the backdrop's mColor value.** The backdrop
   pixel is `FLAG_UNWRITTEN | FLAG_PRIORITY | FLAG_IS_BACKGROUND |
   normalPalette[0]`. The renderer's `_compositeBlendObjwin` uses
   a 32-bit mColor comparison (`color >= current`) to decide layer
   ordering. For a BG2 pixel to "win" the comparison against the
   backdrop, `palette[0]` must be set to a value whose
   `mColorFrom555` is greater than the BG2 pixel — i.e. `0x7FFF`
   (max 15-bit, mColor = 0xFFFFFFFF). With `palette[0] = 0` the
   backdrop's mColor 0xFF000000 is LESS than the BG2 blue's
   0xFF1F0000, so the backdrop "wins" and the output is 0. This is
   correct mGBA semantics; the test driver just needs the right
   `palette[0]`.

2. **BG enable state machine.** The renderer uses `ENABLED_MAX=4,
   0, 2, -2` to track newly-enabled vs. stable vs. ramping-down
   BGs. Setting `bg[2].enabled = -2` before each `drawScanline`
   triggers the `wasActive < 0 && active` branch in `_enableBg`
   (since DISPCNT bit 10 asserts BG2 enable), setting it back to
   `ENABLED_MAX=4`.

3. **mColor is 5-bit per channel.** Not 8-bit. The mColor buffer
   uses 5-bit RGB (and an 8-bit alpha/composition-flag byte in the
   high byte). Test expectations should be 5-bit values, not 8-bit.

4. **mColorFrom555(0) = 0xFF000000** (alpha=0xFF, R=G=B=0). This is
   NOT a transparent pixel; it's an opaque black. The renderer's
   `Reset()` calls `_updatePalettes` which builds `normalPalette[]`
   from `palette[]`, so `palette[0]=0` produces
   `normalPalette[0]=0xFF000000`.

## Phase 2 plan

Pull in the rest of the mGBA core (~30 files: GBA ARM CPU, GBACore,
mCacheSet, mTimingEvent, util), replace `mgba_shim.h` with real
`<mgba/...>` includes, wire `GBAVideo.vram/oam/palette` to the
runtime's global arrays via a minimal `GBAVideo` struct, and
validate against `mgba-suite` / `scribbltests` / `armwrestler`. The
current integration (v2) is a step along that path: we have a
working real renderer in the AOT runtime, but the rest of mGBA
core is still shimmed out.

## Linker wiring

The runtime symbol references (`GBAVideoSoftwareRendererCreate`,
`GBAVideoSoftwareRendererDrawBackgroundMode0`, etc.) will resolve
once `libppu.a` is added to the final link line (e.g.
`-Lppu_lib_v2 -lppu`). The `esp-idf-integration` worker owns the
linker script and the build pipeline, so we haven't touched that
here.
