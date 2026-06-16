/*
 * test_ppu_standalone.c — host smoke test for the mGBA software
 *                         renderer (libppu.a).
 *
 * We instantiate a GBAVideoSoftwareRenderer directly, drive it with
 * hand-built state, and check known pixel outputs.
 *
 * What we test:
 *   - forced blank (DISPCNT bit 7): every pixel is white.
 *   - mode 5 (160x128 15bpp): top half blue, bottom half green,
 *     and pixels outside 160x128 fall back to backdrop.
 *   - mode 3 (240x160 15bpp): full-screen red.
 *
 * Build via `make test` in this directory.
 *
 * Notes on driving the renderer from a test harness:
 *
 *   1. The renderer's 4-state BG enable machine
 *      (ENABLED_MAX=4, 0, 2, -2) is engaged via
 *      `PreprocessBuffer` -> `UpdateDISPCNT` -> `_enableBg`. Setting
 *      `bg[2].enabled = -2` before each `drawScanline` triggers
 *      the `wasActive < 0 && active` branch (since DISPCNT bit 10
 *      asserts BG2 enable), setting it back to ENABLED_MAX=4.
 *
 *   2. The renderer compares 32-bit mColor values
 *      (`color >= current`) to decide which layer wins. The
 *      backdrop is `FLAG_UNWRITTEN | FLAG_PRIORITY |
 *      FLAG_IS_BACKGROUND | normalPalette[0]`, so to make BG2
 *      pixels "win" the comparison, `palette[0]` must be set to
 *      a value whose mColorFrom555 is greater than any BG2 pixel
 *      (i.e. 0x7FFF = max 15-bit). With palette[0]=0 the backdrop
 *      becomes mColor 0xFF000000, which is LESS than any BG2
 *      pixel (e.g. blue 0xFF1F0000) and the backdrop "wins",
 *      returning zero. This is correct mGBA semantics; the test
 *      just needs the right palette[0].
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#include "mgba_shim.h"

#define PPU_W GBA_VIDEO_HORIZONTAL_PIXELS
#define PPU_H GBA_VIDEO_VERTICAL_PIXELS

/* "Matches" if all three RGB channels of got are within ±1 of the
   target 5-bit values (the renderer uses 5-bit per channel mColor;
   callers pass 5-bit values). The high byte of mColor carries
   composition flags (FLAG_PRIORITY etc.) which don't affect the
   visible pixel. */
static int approx_rgb(mColor got, int r, int g, int b) {
    int dr = ((int)got & 0x1F) - r;
    int dg = (((int)got >> 8) & 0x1F) - g;
    int db = (((int)got >> 16) & 0x1F) - b;
    if (dr < 0) dr = -dr;
    if (dg < 0) dg = -dg;
    if (db < 0) db = -db;
    return (dr <= 1 && dg <= 1 && db <= 1);
}

static int g_failed = 0;
static int g_passed = 0;

static void expect_pixel(const char *label, mColor got, int r, int g, int b) {
    if (approx_rgb(got, r, g, b)) {
        printf("  [PASS] %-30s  got=0x%08x\n", label, got);
        g_passed++;
    } else {
        printf("  [FAIL] %-30s  got=0x%08x expected=(%3d,%3d,%3d)\n",
               label, got, r, g, b);
        g_failed++;
    }
}

static void palette_write15(uint16_t *pal, int idx, uint16_t gba15) {
    pal[idx] = gba15;
}

/* Initialize a fresh renderer with our host-side state arrays. */
static void renderer_init(struct GBAVideoSoftwareRenderer *r,
                          uint16_t *vram, uint16_t *palette,
                          union GBAOAM *oam, mColor *outputBuffer) {
    GBAVideoSoftwareRendererCreate(r);
    r->d.vram = vram;
    r->d.palette = palette;
    r->d.oam = oam;
    r->outputBuffer = outputBuffer;
    r->outputBufferStride = PPU_W;
    r->d.init((struct GBAVideoRenderer *)r);
    /* Force every scanline to render (mGBA's drawScanline has an
       early-return path keyed off scanlineDirty). The cleanest way
       to ensure rendering is to also force nextIo to differ from
       cache, but marking all dirty is sufficient for the first
       frame. */
    for (int i = 0; i < 5; i++) r->scanlineDirty[i] = 0xFFFFFFFFu;
}

/* Render one full frame. The renderer uses a 4-state BG enable
   machine (ENABLED_MAX=4, 0, 2, -2). To keep BG2 in the "stable
   enabled" state across all 160 scanlines, we set `enabled = -2`
   before each call so `_enableBg`'s `wasActive < 0 && active`
   branch sets it back to ENABLED_MAX. */
static void render_full_frame(struct GBAVideoSoftwareRenderer *r) {
    for (int y = 0; y < PPU_H; y++) {
        r->bg[2].enabled = -2;
        r->bg[2].priority = 0;
        r->d.drawScanline((struct GBAVideoRenderer *)r, y);
    }
    r->d.finishFrame((struct GBAVideoRenderer *)r);
}

/* ---- Test cases ---- */

static void test_forced_blank(void) {
    static uint16_t vram[96 * 1024 / 2];
    static uint16_t palette[512];
    static union GBAOAM oam;
    static mColor output[PPU_W * PPU_H];

    memset(vram, 0, sizeof(vram));
    memset(&oam, 0, sizeof(oam));
    memset(output, 0, sizeof(output));
    memset(palette, 0, sizeof(palette));

    struct GBAVideoSoftwareRenderer r;
    renderer_init(&r, vram, palette, &oam, output);

    r.dispcnt = (1 << 7);  /* forced blank only */

    render_full_frame(&r);

    printf("Forced blank test:\n");
    expect_pixel("forced-blank top-left",  output[0 * PPU_W + 0],   31, 31, 31);
    expect_pixel("forced-blank center",    output[80 * PPU_W + 120], 31, 31, 31);
    expect_pixel("forced-blank bottom-r",  output[159 * PPU_W + 239], 31, 31, 31);
}

static void test_mode_5(void) {
    static uint16_t vram[96 * 1024 / 2];
    static uint16_t palette[512];
    static union GBAOAM oam;
    static mColor output[PPU_W * PPU_H];

    memset(vram, 0, sizeof(vram));
    memset(&oam, 0, sizeof(oam));
    memset(output, 0, sizeof(output));
    memset(palette, 0, sizeof(palette));

    /* The renderer's `_compositeBlendObjwin` compares 32-bit mColor
       values to decide which layer wins. The backdrop is computed
       as `FLAG_UNWRITTEN | FLAG_PRIORITY | FLAG_IS_BACKGROUND |
       normalPalette[0]`, so to make the BG2 pixel "win" the
       comparison (i.e. appear on top of the backdrop), we need
       normalPalette[0]'s mColor to be GREATER than the BG2 pixel's
       mColor. Setting palette[0] = 0x7FFF makes
       mColorFrom555(palette[0]) = 0xFFFFFFFF, which is greater
       than any 15bpp framebuffer pixel (max 0xFF1F1F1F). */
    palette[0] = 0x7FFF;

    struct GBAVideoSoftwareRenderer r;
    renderer_init(&r, vram, palette, &oam, output);

    r.dispcnt = 0x0005 | (1 << 10);

    /* Top half (rows 0..63): blue; bottom half (rows 64..127): green. */
    for (int y = 0; y < 128; y++) {
        uint16_t c = (y < 64) ? 0x7C00 : 0x03E0;
        for (int x = 0; x < 160; x++) {
            vram[(y * 160 + x)] = c;
        }
    }

    render_full_frame(&r);

    printf("Mode 5 test:\n");
    expect_pixel("mode5 top-left blue",   output[5 * PPU_W + 5],   0, 0, 31);
    expect_pixel("mode5 bot-left green",  output[100 * PPU_W + 5], 0, 31, 0);
    /* Outside the 160x128 framebuffer (y>=128) the renderer should
       fall back to the backdrop (palette[0] = 0x7FFF -> white). */
    expect_pixel("mode5 outside-screen",  output[130 * PPU_W + 5], 31, 31, 31);
}

static void test_mode_3(void) {
    static uint16_t vram[96 * 1024 / 2];
    static uint16_t palette[512];
    static union GBAOAM oam;
    static mColor output[PPU_W * PPU_H];

    memset(vram, 0, sizeof(vram));
    memset(&oam, 0, sizeof(oam));
    memset(output, 0, sizeof(output));
    memset(palette, 0, sizeof(palette));

    /* See test_mode_5 for why palette[0] must be 0x7FFF. */
    palette[0] = 0x7FFF;

    struct GBAVideoSoftwareRenderer r;
    renderer_init(&r, vram, palette, &oam, output);

    /* Mode 3: 240x160, BG2 framebuffer (15bpp). */
    r.dispcnt = 0x0003 | (1 << 10);

    /* Fill VRAM with red (0x001F in BGR555 -> 15-bit). */
    for (int i = 0; i < PPU_W * PPU_H; i++) {
        vram[i] = 0x001F;
    }

    render_full_frame(&r);

    printf("Mode 3 test:\n");
    expect_pixel("mode3 top-left red",    output[0 * PPU_W + 0],     31, 0, 0);
    expect_pixel("mode3 center red",      output[80 * PPU_W + 120],  31, 0, 0);
    expect_pixel("mode3 bottom-right red",output[159 * PPU_W + 239], 31, 0, 0);
}

int main(void) {
    test_forced_blank();
    test_mode_5();
    test_mode_3();
    printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
