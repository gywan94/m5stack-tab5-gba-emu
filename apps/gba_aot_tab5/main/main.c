/*
 * gba_aot_tab5 — ESP-IDF demo app for AOT-compiled GBA ROMs.
 *
 * Boot flow:
 *   1. app_init()                 — NVS, bsp, PPA engine, audio codec,
 *                                   ST7701 panel, SD card, input.
 *   2. aot_runtime_init()         — clears IWRAM/EWRAM/VRAM/OAM/Palette,
 *                                   installs the AOT ELF blob symbols.
 *   3. aot_main_loop()            — drives the AOT block dispatcher:
 *                                   for each frame: tick → run entry block
 *                                   → hal_jump_to() → repeat. Between
 *                                   frames, blits VRAM[0..160x160] through
 *                                   ili9341_write_frame_rgb565_custom()
 *                                   and reads USB gamepad for input.
 *
 * The AOT ELF blob (the translated RV32 game code) is expected to be
 * linked in via the auto-generated `gba_aot_blob.c` file under main/.
 * tools/build_aot.ps1 produces it from the Python AOT compiler:
 *     .gba ROM → python -m gba_aot → game.elf
 *                            → riscv32-esp-elf-objcopy -O binary .text .rodata .data
 *                            → xxd -i → gba_aot_blob.c
 *
 * If the blob file is missing, aot_runtime exposes weak stubs that return
 * NULL/0 from the entry symbol, and main.c falls back to a "No AOT payload"
 * splash screen with build instructions on the LCD (still useful as a
 * bring-up smoke test for the display + input + audio chain).
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "app_common.h"
#include "odroid_audio.h"
#include "odroid_display.h"
#include "odroid_input.h"
#include "odroid_vpad.h"
#include "ppa_engine.h"
#include "gba_aot_runtime.h"

static const char *TAG = "gba_aot_tab5";

/* Defined by gba_aot_blob.c when tools/build_aot.ps1 has produced an embedded
 * ELF. When missing, the runtime provides weak stubs that leave `aot_blob_*`
 * zero, and we detect that via aot_runtime_is_ready() to fall back to the
 * "no payload" splash. */
extern const uint8_t  aot_blob_data[];
extern const uint32_t aot_blob_size;

/* ────────────────────────────────────────────────────────────────────── */
/* No-payload splash: 320x240 RGB565 LE, drawn directly into the virtual fb */
/* ────────────────────────────────────────────────────────────────────── */
static const uint16_t k_white = 0xFFFF;
static const uint16_t k_red   = 0xF800;
static const uint16_t k_blue  = 0x001F;

/* Minimal 5x7 ASCII subset (A-Z, 0-9, space, ':', '/') — just enough to
 * render a build-help message. One bit per pixel, row-major. */
#define FONT_W 5
#define FONT_H 7
static const uint8_t k_font5x7[][FONT_H] = {
    [' '-32] = {0,0,0,0,0,0,0},
    ['0'-32] = {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},
    ['1'-32] = {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
    ['2'-32] = {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},
    ['3'-32] = {0x0E,0x11,0x01,0x06,0x01,0x11,0x0E},
    ['4'-32] = {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},
    ['5'-32] = {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
    ['6'-32] = {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E},
    ['7'-32] = {0x1F,0x01,0x02,0x04,0x04,0x04,0x04},
    ['8'-32] = {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},
    ['9'-32] = {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},
    ['A'-32] = {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},
    ['B'-32] = {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
    ['C'-32] = {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},
    ['D'-32] = {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C},
    ['E'-32] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},
    ['F'-32] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
    ['G'-32] = {0x0E,0x11,0x10,0x17,0x11,0x11,0x0E},
    ['H'-32] = {0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
    ['I'-32] = {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},
    ['J'-32] = {0x07,0x02,0x02,0x02,0x02,0x12,0x0C},
    ['K'-32] = {0x11,0x12,0x14,0x18,0x14,0x12,0x11},
    ['L'-32] = {0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
    ['M'-32] = {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},
    ['N'-32] = {0x11,0x11,0x19,0x15,0x13,0x11,0x11},
    ['O'-32] = {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},
    ['P'-32] = {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
    ['Q'-32] = {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},
    ['R'-32] = {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
    ['S'-32] = {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},
    ['T'-32] = {0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
    ['U'-32] = {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},
    ['V'-32] = {0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
    ['W'-32] = {0x11,0x11,0x11,0x15,0x15,0x15,0x0A},
    ['X'-32] = {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
    ['Y'-32] = {0x11,0x11,0x11,0x0A,0x04,0x04,0x04},
    ['Z'-32] = {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},
    [':'-32] = {0x00,0x04,0x04,0x00,0x04,0x04,0x00},
    ['/'-32] = {0x01,0x02,0x02,0x04,0x08,0x08,0x10},
};

static void font_put(uint16_t *fb, int fbw, int fbh, int x0, int y0, int scale,
                     char c, uint16_t color)
{
    if (c < 32 || c > 90) return;
    const uint8_t *g = k_font5x7[c - 32];
    for (int r = 0; r < FONT_H; r++)
        for (int col = 0; col < FONT_W; col++)
            if (g[r] & (1 << (FONT_W - 1 - col)))
                for (int dy = 0; dy < scale; dy++)
                    for (int dx = 0; dx < scale; dx++) {
                        int px = x0 + col * scale + dx;
                        int py = y0 + r * scale + dy;
                        if (px >= 0 && px < fbw && py >= 0 && py < fbh)
                            fb[py * fbw + px] = color;
                    }
}

static void font_text(uint16_t *fb, int fbw, int fbh, int x0, int y0, int scale,
                      const char *s, uint16_t color)
{
    int x = x0;
    while (*s) {
        font_put(fb, fbw, fbh, x, y0, scale, *s++, color);
        x += (FONT_W + 1) * scale;
    }
}

static void draw_no_payload_splash(void)
{
    /* Clear the on-screen gamepad (we draw full screen). */
    odroid_vpad_disable();
    display_set_emu_portrait(false);

    uint16_t *fb = display_get_framebuffer();
    const int fbw = 320, fbh = 240;
    if (!fb) {
        ESP_LOGE(TAG, "no framebuffer; cannot draw splash");
        return;
    }
    /* Solid black background. */
    for (int i = 0; i < fbw * fbh; i++) fb[i] = 0x0000;

    /* Header band. */
    for (int y = 0; y < 36; y++)
        for (int x = 0; x < fbw; x++) fb[y * fbw + x] = k_red;
    font_text(fb, fbw, fbh, 8, 12, 2, "GBA AOT TAB5", k_white);

    /* Multi-line help. */
    int y = 60;
    const char *lines[] = {
        "NO AOT PAYLOAD FOUND",
        "",
        "BUILD INSTRUCTIONS:",
        "1 PYTHON TOOLS/GBA AOT/GBA AOT",
        "  PATH/TO/GAME.GBA -O GAME.ELF",
        "2 RISCV32-ESP-ELF-OBJCOPY",
        "  -O BINARY GAME.ELF GAME.BIN",
        "3 XXD -I GAME.BIN >",
        "  APPS/GBA AOT TAB5/MAIN/",
        "  GBA AOT BLOB.C",
        "4 IDF.PY BUILD FLASH",
        "",
        "PRESS MENU TO EXIT",
        NULL,
    };
    int row = 0;
    while (lines[row]) {
        uint16_t col = k_white;
        if (row == 0) col = k_red;
        else if (row == 2 || row == 11) col = k_blue;
        font_text(fb, fbw, fbh, 8, y, 1, lines[row], col);
        y += 10;
        row++;
    }
    ili9341_write_frame_rgb565(fb);
    display_flush();

    /* Block on MENU so the user can read. */
    odroid_gamepad_state gp_prev;
    odroid_input_gamepad_read(&gp_prev);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(50));
        odroid_gamepad_state gp;
        odroid_input_gamepad_read(&gp);
        if (gp.values[ODROID_INPUT_MENU] && !gp_prev.values[ODROID_INPUT_MENU]) break;
        gp_prev = gp;
    }
}

/* ────────────────────────────────────────────────────────────────────── */
/* AOT main loop ─────────────────────────────────────────────────────── */
/* ────────────────────────────────────────────────────────────────────── */

#define GBA_W 240
#define GBA_H 160
#define SCREEN_SCALE 3.0f   /* 240*3=720, 160*3=480 — fills 480x800 portrait */

static void render_loop(void)
{
    ESP_LOGI(TAG, "Entering AOT render loop");

    int frame = 0;
    int64_t t_fps = esp_timer_get_time();
    while (!aot_runtime_is_halted()) {
        aot_runtime_run_one_frame();

        /* Blit GBA VRAM[0] (240x160 RGB565) → display. The runtime exposes
         * aot_runtime_get_vram() so we don't need to know the address. */
        const uint16_t *vram = aot_runtime_get_vram();
        if (vram) {
            /* Refresh the local cache from the runtime's view. We copy out
             * because PPA wants a DMA-capable buffer — the runtime already
             * places gba_vram in PSRAM with cache-capable allocation, so we
             * can read directly without copy. */
            ili9341_write_frame_rgb565_custom(vram, GBA_W, GBA_H,
                                              SCREEN_SCALE, false);
        }

        /* Drain input from the USB gamepad into the GBA KEYINPUT register
         * (memory-mapped at 0x04000130). aot_runtime_set_keys() writes the
         * register and clears the IRQ status. */
        odroid_gamepad_state gp;
        odroid_input_gamepad_read(&gp);
        uint32_t keys = 0;
        if (gp.values[ODROID_INPUT_A])      keys |= 0x0001;  /* A */
        if (gp.values[ODROID_INPUT_B])      keys |= 0x0002;  /* B */
        if (gp.values[ODROID_INPUT_SELECT]) keys |= 0x0004;
        if (gp.values[ODROID_INPUT_START])  keys |= 0x0008;
        if (gp.values[ODROID_INPUT_RIGHT])  keys |= 0x0010;
        if (gp.values[ODROID_INPUT_LEFT])   keys |= 0x0020;
        if (gp.values[ODROID_INPUT_UP])     keys |= 0x0040;
        if (gp.values[ODROID_INPUT_DOWN])   keys |= 0x0080;
        if (gp.values[ODROID_INPUT_R])      keys |= 0x0100;
        if (gp.values[ODROID_INPUT_L])      keys |= 0x0200;
        aot_runtime_set_keys(keys);

        /* MENU → quit back to launcher. */
        if (gp.values[ODROID_INPUT_MENU]) {
            ESP_LOGI(TAG, "MENU pressed — halting AOT loop");
            break;
        }

        if (++frame >= 60) {
            int64_t now = esp_timer_get_time();
            int fps = (int)(frame * 1000000LL / (now - t_fps));
            ESP_LOGI(TAG, "AOT FPS=%d", fps);
            frame = 0; t_fps = now;
        }
        /* Frame pacing: ~60 fps. The translated code itself isn't real-time
         * yet — when PPU + IRQ scheduling land, hal_frame_tick() will pace
         * itself and we drop this sleep. */
        vTaskDelay(pdMS_TO_TICKS(16));
    }
}

/* ────────────────────────────────────────────────────────────────────── */
/* app_main ──────────────────────────────────────────────────────────── */

void app_main(void)
{
    ESP_LOGI(TAG, "=== GBA Tab5 (AOT) Starting ===");

    app_init();

    /* If no AOT blob is embedded, draw a help screen. The runtime still
     * initializes its memory regions, so a developer can poke at them via
     * a debugger. */
    if (!aot_runtime_is_ready()) {
        ESP_LOGW(TAG, "No AOT payload linked (aot_blob_size=%u). Showing splash.",
                 (unsigned)aot_blob_size);
        draw_no_payload_splash();
        ESP_LOGI(TAG, "Returning to launcher (no AOT payload)");
        app_return_to_launcher();
        return;
    }

    ESP_LOGI(TAG, "AOT payload: %u bytes", (unsigned)aot_blob_size);

    /* Audio: 48 kHz, mono → stereo via runtime's hal_apu_submit. The runtime
     * installs the APU hook; we just initialize the codec here. */
    odroid_audio_init(48000);

    if (aot_runtime_init() != ESP_OK) {
        ESP_LOGE(TAG, "aot_runtime_init failed — bailing out");
        app_return_to_launcher();
        return;
    }

    /* Portrait layout (matches gba_tab5). */
    odroid_input_xy_menu_disable = true;
    display_set_emu_portrait(true);
    ili9341_write_frame_rgb565_custom(NULL, GBA_W, GBA_H, SCREEN_SCALE, false);

    render_loop();

    ESP_LOGI(TAG, "AOT run finished, returning to launcher");
    aot_runtime_shutdown();
    odroid_audio_terminate();
    odroid_input_xy_menu_disable = false;
    odroid_vpad_disable();
    display_set_emu_portrait(false);
    app_return_to_launcher();
}