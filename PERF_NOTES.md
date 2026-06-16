# tab5-gba performance notes — can the ESP32-P4's two cores help?

Short answer: **yes, the P4 is genuinely dual-core and we can use the second
core — but not the way "pre-translate ahead on one core" implies.** That idea
doesn't apply to this emulator. The real dual-core win is *pipelining the
display/audio work*, not parallelizing CPU translation.

## 1. The hardware

The ESP32-P4 has **two high-performance RISC-V cores** (RV32IMAFC), running at
up to 400 MHz (this build uses 360 MHz), under SMP FreeRTOS. You can pin a task
to a specific core with `xTaskCreatePinnedToCore(..., core_id)`. So splitting
work across the two cores is fully supported.

## 2. Why "one core translates ahead, the other executes" does NOT apply here

The user's idea describes a **threaded dynamic recompiler (JIT)**: core 1
translates blocks of GBA ARM code into native RISC-V ahead of time, core 0 runs
the translated code. Three independent reasons this is the wrong lever:

1. **mGBA has no recompiler at all.** The GBA CPU (ARM7TDMI) is emulated by a
   *pure interpreter* (`components/mgba/upstream/src/arm/isa-arm.c`,
   `isa-thumb.c`, `arm.c`). There is nothing to "pre-translate" — to translate
   you would first have to *write* a full ARM→RISC-V dynamic recompiler and
   graft it into mGBA. That is the single hardest component of any emulator
   (months of work). Existing GBA dynarecs (gpSP, ReGBA) translate ARM→ARM on
   ARM hosts; there is no drop-in ARM→RISC-V GBA JIT, and the P4's small fast
   RAM makes one especially hard.

2. **Even with a JIT, parallel translation is barely worth a core.** A JIT's
   speed comes from *executing* cached native code ("translate once, run a
   million times"), not from how fast translation happens. Translation is a
   tiny one-time cost per code block. Dedicating a whole core to it would
   recover almost nothing.

3. **A single emulated CPU can't be split across two host cores.** The GBA is
   one CPU tightly coupled to its memory bus, DMA, timers and PPU, all driven
   off the same cycle clock. Emulating an in-order CPU + its bus is inherently
   sequential — core 1 cannot "run ahead" on the same instruction stream
   without speculative execution and rollback, which costs far more than it
   saves.

## 3. What the second core CAN do here — pipeline the frame

Look at the per-frame work in `components/gba_run/gba_run.c`. Each frame runs
sequentially on one core:

| step | work | cost |
|------|------|------|
| 1 | `core->runFrame()` — CPU + PPU + APU emulation | **dominant, CPU-bound** |
| 2 | `ili9341_write_frame_rgb565_custom()` — PPA scale/rotate + DSI blit | ~7–12 ms |
| 3 | audio drain → `odroid_audio_submit()` (I2S DMA) | small |
| 4 | input poll | tiny |

Steps 2–4 don't need core 0. So:

> **Core 0 emulates frame N+1 while Core 1 blits frame N to the panel and
> pushes its audio.**

This overlaps the ~7–12 ms display cost with the next frame's emulation,
hiding it almost entirely.

### Implementation sketch

- **Double-buffer** the 240×160 framebuffer (`s_fb[0]`, `s_fb[1]`, ping-pong).
- Spawn a **display task pinned to core 1**
  (`xTaskCreatePinnedToCore(disp_task, "gba_disp", 4096, NULL, 5, NULL, 1)`).
  It owns the PPA client, the DSI panel handle and audio submit — nothing else
  touches them, which keeps the SMP ownership clean.
- After `runFrame()`, core 0 posts the just-finished buffer to the display task
  via a 1-deep queue, then immediately starts the next `runFrame()` on the
  *other* buffer.
- Two buffers + a binary semaphore ("buffer free") keep emulation from
  overwriting a frame still being displayed; if emulation gets a frame ahead it
  blocks on the semaphore (natural frame pacing).

### Expected effect

- A game running e.g. CPU 14 ms + VID 8 ms = 22 ms/frame (~45 fps) serial
  becomes `max(14, 8) = 14 ms` → ~60 fps (panel-capped). It lifts
  borderline-50fps games to full speed.
- It does **not** speed up `runFrame()` itself. Games already CPU-bound past
  16.6 ms/frame (VID fully hidden) see no gain from the pipeline.

## 4. The bigger lever for CPU-bound games (single-core)

When `runFrame()` alone exceeds ~16.6 ms, the bottleneck is the ARM interpreter,
which the pipeline can't help. Those gains come from memory/clock, not a second
core:

- **Keep hot code/data in internal SRAM, not PSRAM.** PSRAM at 200 MHz is far
  slower than the P4's internal SRAM, and flash-cached instruction fetches miss.
  Placing the interpreter hot paths (`-O3` already set) and the GBA's 32 KB
  IWRAM in internal RAM is usually the biggest single win. (The 256 KB EWRAM and
  the ROM are too big for internal RAM and stay in PSRAM.)
- **Idle-loop skipping is already on** (`idleOptimization=remove` in
  `gba_run.c`) — a large speedup for many games; keep it.
- **CPU clock**: 360 MHz today; 400 MHz if board/PSRAM timing proves stable.

## Status — the pipeline split is implemented

§3 is now in `components/gba_run/gba_run.c`, behind the `GBA_PIPELINE` macro
(default `1`). Set it to `0` for the original single-core serial loop to A/B
compare on the same ROM.

- Two PSRAM framebuffers + two internal-RAM audio buffers ping-pong.
- A display task pinned to **core 1** (`gba_display_task`) owns the PPA client,
  the DSI panel and audio submit; it consumes `s_disp_q` and returns buffers via
  `s_free_q`. Core 0 emulates and blocks on `s_free_q` only when it gets a full
  frame ahead (natural pacing).
- The 60-frame log line now prints `FPS / CPU / WAIT / VID(core1)`:
  - **CPU** = `runFrame()` + audio drain on core 0 (the emulation cost).
  - **WAIT** = time core 0 blocked waiting for a free buffer. High WAIT ⇒
    display-bound: core 1 can't keep up and is the limiter.
  - **VID(core1)** = blit + audio-submit time measured on core 1, now overlapped
    with core 0's next frame instead of adding to it.

How to read it: if `CPU` < 16.6 ms and `WAIT` ≈ 0 you're at full speed. If `CPU`
> 16.6 ms the game is CPU-bound and needs §4 (the second core can't help). If
`WAIT` is large while `CPU` is small, the display path itself is the limiter.

Not yet measured on hardware — flash and read the log to confirm the win per
game.
