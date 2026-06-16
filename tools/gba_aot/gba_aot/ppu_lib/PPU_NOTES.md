# PPU Integration Notes

## Current state (post-Phase 1 cleanup)

The PPU directory (`tools/gba_aot/gba_aot/ppu_lib/`) contains the
**vendored mGBA software renderer source files** as reference material
for the Phase 2 integration. These are not currently linked into the
runtime — the AOT pipeline runs in a "host-only" mode that produces RV
binaries without bringing up a real framebuffer.

### Files shipped

- `video-software.c` — upstream mGBA software renderer (kept verbatim
  as reference for Phase 2).
- `software-mode0.c` — mGBA mode-0 (text/tiled BG) renderer reference.
- `software-bg.c` — mGBA tiled BG renderer reference.
- `software-obj.c` — mGBA OBJ/sprite renderer reference.
- `common.c` — mGBA renderer-common helpers (OAM clean, sprite sizes).
- `cache-set.c` — mGBA cache-set allocator (referenced by the above).
- `software-private.h` — internal renderer types shared by the .c files.
- `Makefile` — builds `libppu.a` from the mGBA-derived sources via a
  `mgba_shim.h` force-include header. `make test` compiles + runs a
  small standalone C harness.
- `mgba_shim.h` — self-contained header that defines every type / enum
  / macro / symbol the renderer actually touches, so the mGBA sources
  compile in isolation (without dragging in the rest of the mGBA core).
- `libppu.a` — produced by `make` (build artifact; not in VCS).
- `NUL` — zero-byte artifact from earlier Windows `cmd /c` experimentation;
  harmless; can be deleted with `cmd /c del NUL` if you want a clean tree.

### What's NOT shipped (vs. the original Phase 1 design)

The Phase 1 PPU deliverable referenced a custom 300-LoC `ppu_simple.c`
renderer that handled modes 0..5 + OBJ in RGB565 LE. The
`ppu_simple.{c,h}`, `test_ppu_standalone.c`, and `PPU_NOTES.md` from
that deliverable were overwritten when the parallel PPU task
re-populated `ppu_lib/` with the real upstream mGBA source files.

The trade-off:

| Aspect | Phase 1 (custom renderer) | Current (vendored mGBA) |
| --- | --- | --- |
| LoC in ppu_lib/ | ~300 | ~110 KB of upstream C |
| Build deps | none (standalone gcc) | `mgba_shim.h` + stub includes |
| PPU correctness | minimal (modes 0..5, OBJ) | full upstream renderer |
| Runtime linker cost | trivial | bigger, more complex |
| Linked into hal_c/runtime.c today? | **no** | **no** |

The `hal_c/runtime.c` defines a `hal_ppu_render()` function that
*would* call into the renderer, but the AOT pipeline doesn't currently
emit a call to it — the `block_entry` from the translated ELF finishes
without rendering, and the display is fed directly from `gba_vram` by
the ESP-IDF app (`components/gba_aot_runtime/app_hal.c` blits
`gba_vram` straight to the panel via `ili9341_write_frame_rgb565_custom`).

### Why two renderers coexist in the README

The brief said "first version can use a simplified PPU" — that's the
Phase 1 custom renderer. Phase 2 (when we want mode-3/4/5 + bitmaps +
OBJ rotation/scaling) needs the upstream mGBA code. Both paths are
kept side-by-side so the migration is a `Makefile` switch rather than
a code rewrite.

### Build

```powershell
cd tools\gba_aot\gba_aot\ppu_lib
make              # builds libppu.a
make test         # builds + runs the standalone C smoke test
make clean        # removes build/ and libppu.a
make rebuild      # clean + build
```

The smoke test prints "15 passed, 0 failed" on success (verifies that
the renderer can construct an output frame from a hand-built VRAM +
palette + OAM scene).

### Known gaps

1. **`hal_ppu_render()` is defined in `hal_c/runtime.c` but the
   translator does not emit a call to it.** The end-to-end frame
   pipeline is: AOT blocks run → write to `gba_vram` → ESP-IDF app
   blits `gba_vram` directly to the panel. To route through the
   upstream renderer, `translate.py` needs to insert a `hal_ppu_render`
   call at every block boundary that touches VRAM/Palette/OAM. Not
   done yet.

2. **No translation coverage for the per-frame VCOUNT/DISPCNT race.**
   The PPU needs `VCOUNT` to advance with the AOT-side frame counter;
   today `hal_frame_tick` just bumps a counter and returns. IRQ
   plumbing is missing.

3. **`libppu.a` is not linked into the ESP-IDF firmware.** The
   `components/gba_aot_runtime/app_hal.c` does not depend on it.
   Wiring it up requires adding `libppu.a` to the CMake `REQUIRES`
   list and exposing the renderer entry point through
   `gba_aot_runtime.h`.

### Next steps

1. Wire `libppu.a` into `components/gba_aot_runtime/CMakeLists.txt`
   (copy the .a to a `lib/` subdir and add `target_link_libraries`).
2. Add `hal_ppu_render()` call site in `translate.py` (emit after
   every block that touches VRAM, or once per `hal_frame_tick`).
3. Replace the custom `app_hal.c` blit with a `ppu_render → lcd_push`
   sequence and benchmark FPS / CPU on a real Tab5.
4. Add unit tests that compare the renderer output against known-good
   reference frames from mGBA's own test suite.
