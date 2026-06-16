/*
 * gba_run.c — mGBA glue for M5Stack Tab5.
 *
 * Loads a .gba ROM into PSRAM, runs the mGBA core, shows the 240x160 frame
 * upright in the top region (portrait) with the on-screen gamepad below, and
 * returns to the launcher on exit.
 *
 * Dual-core pipeline (GBA_PIPELINE=1): core 0 (this task) runs core->runFrame()
 * for frame N+1 while a task pinned to core 1 blits frame N to the panel
 * (PPA scale/rotate + DSI) and pushes its audio. Two framebuffers ping-pong;
 * a free-buffer queue provides backpressure so emulation never overruns the
 * display by more than one frame. This hides the ~7-12 ms display cost behind
 * emulation; it does NOT speed up runFrame() itself (see PERF_NOTES.md).
 */
#include "gba_run.h"
#include "gba_jit.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "odroid_audio.h"
#include "odroid_input.h"
#include "odroid_display.h"
#include "odroid_sdcard.h"
#include "odroid_settings.h"
#include "odroid_vpad.h"

#include <mgba/core/core.h>
#include <mgba/core/config.h>
#include <mgba/core/log.h>
#include <mgba/gba/core.h>
#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/video.h>
#include "gba_video_proxy.h"
#include <mgba-util/vfs.h>
#include <mgba-util/audio-buffer.h>

#include "miniz.h"   /* ESP-IDF bundles tinfl (raw deflate) in esp_rom */

static const char *TAG = "GBA_RUN";

/* tab5 profiler (defined in mgba arm.c) — instruction mix + memory region split. */
extern int g_gba_prof;
extern unsigned g_prof_cat[4];
extern unsigned g_prof_rgn[16];
extern unsigned g_jit_instrs;
extern unsigned g_disp_notrom, g_disp_nocode, g_disp_nofit;
extern unsigned g_disp_pc[16];

#define GBA_W 240
#define GBA_H 160
#define AUDIO_SAMPLE_RATE 48000   /* match the ES8388 hardware rate */

/* 1 = dual-core pipeline (emulate on core 0, display+audio on core 1).
 * 0 = original single-core serial loop (for A/B comparison). */
#define GBA_PIPELINE 1

/* 1 = offload PPU pixel rendering to core 1 via the log/replay proxy
 * (gba_video_proxy): core 0's runFrame only LOGS render commands (no pixels),
 * core 1 replays them into the real software renderer + does PPA/DSI + audio.
 * Requires GBA_PIPELINE. 0 = core 0 renders inline (original). */
#define GBA_PROXY_RENDER 1

/* 1 = normal audio. 0 = no audio at all (skip codec init/submit). With audio
 * off there is no I2S real-time back-pressure, so the loop free-runs at the CPU
 * ceiling — useful to measure how much of the slowdown was audio pacing. NOTE:
 * with audio off and no frame cap the game logic runs faster than real time. */
#define GBA_AUDIO 1

/* Per-frame stereo-frame capacity of each audio buffer. 48 kHz / 60 fps ~= 800
 * frames; 2048 leaves generous headroom. Each buffer holds 2048*2 int16. */
#define AUDIO_FRAMES_CAP 2048

/* GBA key bit positions (mgba/internal/gba/input.h). */
enum { K_A=0, K_B=1, K_SELECT=2, K_START=3, K_RIGHT=4, K_LEFT=5, K_UP=6, K_DOWN=7, K_R=8, K_L=9 };

static uint16_t *s_fb[2]    = { NULL, NULL };  /* ping-pong 240x160 RGB565       */
static uint16_t *s_render_fb = NULL;           /* persistent backend output (proxy) */
static volatile int s_cur_fps = 0;             /* latest measured FPS, for overlay  */
static volatile int s_cur_cpu0 = 0;            /* latest emulation ms/frame (core0) */
static volatile int s_cur_snd = 0;             /* latest audio handoff+pacing ms     */
static volatile bool s_show_fps = true;        /* draw the on-screen FPS counter    */
static volatile int s_frameskip = 0;           /* 0=draw every frame, N=skip N of N+1 */

/* 3x5 bitmap font, digits 0-9 (rows top→bottom, bits 2..0 = left→right column). */
static const uint8_t k_font3x5[10][5] = {
    {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
    {7,4,7,1,7},{7,4,7,5,7},{7,1,2,2,2},{7,5,7,5,7},{7,5,7,1,7},
};

/* Draw a 0-999 number at (x0,y0) in colour `fg`, scale `sc`. Returns nothing. */
static void draw_num(uint16_t *fb, int fbw, int fbh, int x0, int y0, int val, int sc, uint16_t fg)
{
    char buf[4]; int nd = 0;
    if (val < 0) val = 0;
    if (val > 999) val = 999;
    if (val >= 100) buf[nd++] = '0' + (val / 100) % 10;
    if (val >= 10)  buf[nd++] = '0' + (val / 10) % 10;
    buf[nd++] = '0' + val % 10;
    int ox = x0;
    for (int i = 0; i < nd; i++) {
        const uint8_t *g = k_font3x5[buf[i] - '0'];
        for (int r = 0; r < 5; r++)
            for (int col = 0; col < 3; col++)
                if (g[r] & (1 << (2 - col)))
                    for (int dy = 0; dy < sc; dy++)
                        for (int dx = 0; dx < sc; dx++) {
                            int px = ox + col * sc + dx, py = y0 + r * sc + dy;
                            if (px >= 0 && px < fbw && py >= 0 && py < fbh) fb[py * fbw + px] = fg;
                        }
        ox += 3 * sc + sc;
    }
}

/* Top-left HUD into the 240x160 buffer (then upscaled 3x by the display path):
 * row1 FPS (white), row2 emulation ms/frame=CPU0 (cyan), row3 audio ms (yellow).
 * Reading it: low FPS + big CPU0 = CPU-bound; low FPS + small CPU0 + big audio
 * = audio/pacing-bound. */
static void draw_fps_overlay(uint16_t *fb, int fbw, int fbh, int fps, int cpu0, int snd)
{
    const int sc = 2, gh = 5 * sc, pad = 2, line = gh + 2;
    int boxw = pad * 2 + 3 * (3 * sc) + 2 * sc + sc;   /* fits 3 digits */
    int boxh = pad + 3 * line;
    for (int y = 0; y < boxh && y < fbh; y++)
        for (int x = 0; x < boxw && x < fbw; x++) fb[y * fbw + x] = 0x0000;  /* black box */
    draw_num(fb, fbw, fbh, pad, pad,            fps,  sc, 0xFFFF);  /* white  */
    draw_num(fb, fbw, fbh, pad, pad + line,     cpu0, sc, 0x07FF);  /* cyan   */
    draw_num(fb, fbw, fbh, pad, pad + 2 * line, snd,  sc, 0xFFE0);  /* yellow */
}
static int16_t  *s_audio[2] = { NULL, NULL };  /* ping-pong stereo audio frames  */
static int16_t  *s_audio_rs = NULL;            /* resampled-to-48k output (PSRAM) */
static uint8_t  *s_rom = NULL;                 /* whole ROM in PSRAM (SD/zip path) */
static volatile bool s_quit = false;

/* Pipeline plumbing (only used when GBA_PIPELINE). */
typedef struct { int idx; int frames; int render; } frame_msg_t;
static QueueHandle_t     s_free_q   = NULL;    /* buffer indices ready to render */
static QueueHandle_t     s_disp_q   = NULL;    /* frames ready to display        */
static SemaphoreHandle_t s_disp_done = NULL;   /* display task finished           */
/* Dedicated audio path: core 0 drains samples into this stream, a core-1 audio
 * task blocks on the I2S write so it overlaps render/draw instead of stalling
 * them. The stream's back-pressure (full → core 0 blocks) is also what paces
 * emulation to real time now that audio no longer gates the display task. */
static StreamBufferHandle_t s_aud_stream = NULL;
static SemaphoreHandle_t s_aud_done   = NULL;
static volatile bool        s_aud_run   = false;
static volatile int64_t  s_disp_us = 0;        /* display task: accumulated us    */
static volatile int64_t  s_aud_us  = 0;        /* display task: audio submit us   */
static volatile int64_t  s_ppu_us  = 0;        /* display task: proxy replay/render us */
static volatile int64_t  s_aud_frames = 0;     /* display task: audio frames sent */
static volatile int      s_disp_frames = 0;
static int               s_sample_rate_dbg = 0;  /* I2S rate, for the FPS log */

/* mGBA logger. Without one registered, mLog() printf()s EVERY message to UART
 * unconditionally — the INFO-level "Starting DMA"/SWI/BIOS spam stalls
 * emulation on the 115200 serial line (thousands of blocking writes/sec). Drop
 * everything below WARN; forward the rest to ESP_LOG. Levels are bit flags with
 * increasing value (FATAL=1,ERROR=2,WARN=4,INFO=8,...), so `> mLOG_WARN` filters
 * out INFO/DEBUG/STUB/GAME_ERROR. */
static void gba_log_cb(struct mLogger *logger, int category, enum mLogLevel level,
                       const char *format, va_list args)
{
    (void)logger;
    if (level > mLOG_WARN) return;
    /* Rate-limit: a crashed/odd game can emit thousands of identical WARNs per
     * second (e.g. "Illegal opcode" when the PC runs into garbage). Each blocking
     * 115200-baud UART write stalls emulation, dragging the WHOLE system to a crawl.
     * Cap forwarded messages to ~20/sec so a log storm can never throttle us. */
    static int64_t win_start = 0;
    static int win_count = 0, dropped = 0;
    int64_t now = esp_timer_get_time();
    if (now - win_start > 1000000) {
        if (dropped) ESP_LOGW(TAG, "mgba: suppressed %d flood log msgs", dropped);
        win_start = now; win_count = 0; dropped = 0;
    }
    if (win_count >= 20) { dropped++; return; }
    win_count++;
    char buf[160];
    vsnprintf(buf, sizeof(buf), format, args);
    ESP_LOGW(TAG, "mgba[%s]: %s", mLogCategoryName(category), buf);
}
static struct mLogger s_gba_logger = { .log = gba_log_cb };

static uint32_t read_keys(void)
{
    odroid_gamepad_state gp;
    odroid_input_gamepad_read(&gp);
    uint32_t k = 0;
    if (gp.values[ODROID_INPUT_A])      k |= 1 << K_A;
    if (gp.values[ODROID_INPUT_B])      k |= 1 << K_B;
    if (gp.values[ODROID_INPUT_SELECT]) k |= 1 << K_SELECT;
    if (gp.values[ODROID_INPUT_START])  k |= 1 << K_START;
    if (gp.values[ODROID_INPUT_RIGHT])  k |= 1 << K_RIGHT;
    if (gp.values[ODROID_INPUT_LEFT])   k |= 1 << K_LEFT;
    if (gp.values[ODROID_INPUT_UP])     k |= 1 << K_UP;
    if (gp.values[ODROID_INPUT_DOWN])   k |= 1 << K_DOWN;
    if (gp.values[ODROID_INPUT_R])      k |= 1 << K_R;
    if (gp.values[ODROID_INPUT_L])      k |= 1 << K_L;
    return k;
}

/* The GBA produces audio at a GAME-CONTROLLED rate (32768 Hz default, but games
 * raise it via SOUNDBIAS — e.g. Pokémon runs at 65536 Hz). The BSP I2S is fixed
 * at 48000 Hz, so without resampling the audio plays at the wrong pitch AND the
 * producer/consumer rate mismatch wrecks the frame pacing. Resample (stereo,
 * linear) from the core's current rate to 48000, carrying phase across frames. */
static double s_rs_phase = 0.0;
static int audio_resample_48k(int16_t *dst, int dstcap, const int16_t *src, int n, unsigned srcrate)
{
    if (srcrate == 0) srcrate = 48000;
    double step = (double)srcrate / 48000.0;
    double p = s_rs_phase;
    int out = 0;
    while (p < n && out < dstcap) {
        int i = (int)p, i2 = (i + 1 < n) ? i + 1 : i;
        double f = p - i;
        dst[out * 2]     = (int16_t)(src[i * 2]     + (int)((src[i2 * 2]     - src[i * 2])     * f));
        dst[out * 2 + 1] = (int16_t)(src[i * 2 + 1] + (int)((src[i2 * 2 + 1] - src[i * 2 + 1]) * f));
        out++; p += step;
    }
    s_rs_phase = p - n;
    if (s_rs_phase < 0) s_rs_phase = 0;
    return out;
}

/* Drain the core's resampled audio into the codec, in <=1024-frame chunks. */
static void audio_flush(const int16_t *frames, int n)
{
    int off = 0;
    while (n > 0) {
        int c = n > 1024 ? 1024 : n;
        odroid_audio_submit((int16_t *)(frames + (size_t)off * 2), c);
        off += c;
        n   -= c;
    }
}

#if GBA_PIPELINE && GBA_AUDIO
/* Dedicated audio consumer: drains the stream and does the blocking I2S write.
 * Runs on core 1 at high priority so it can keep the I2S DMA fed between the
 * display task's render bursts; it spends almost all its time blocked on DMA, so
 * it doesn't starve rendering. */
static void gba_audio_task(void *arg)
{
    /* static: 4KB is too big for the task stack (caused a stack-protection fault).
     * Only this task touches it. */
    static int16_t buf[1024 * 2];   /* up to 1024 stereo frames per chunk */
    while (s_aud_run) {
        size_t got = xStreamBufferReceive(s_aud_stream, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (got >= 4) {
            int64_t t = esp_timer_get_time();
            audio_flush(buf, (int)(got / 4));        /* got bytes / 4 = stereo frames */
            s_aud_us += esp_timer_get_time() - t;
            s_aud_frames += (int)(got / 4);
        }
    }
    xSemaphoreGive(s_aud_done);
    vTaskDelete(NULL);
}
#endif

#if GBA_PIPELINE
/* Core-1 task: replay+blit the finished frame. Owns the PPA client and the DSI
 * panel for the duration of the run, so no other task touches them. */
static void gba_display_task(void *arg)
{
    frame_msg_t m;
    while (xQueueReceive(s_disp_q, &m, portMAX_DELAY) == pdTRUE) {
        if (m.idx < 0) break;   /* sentinel */
        int64_t t = esp_timer_get_time();
#if GBA_PROXY_RENDER
        /* Replay frame idx's logged render commands into the real renderer here
         * on core 1 (this is the PPU pixel work that used to run on core 0),
         * producing pixels in s_render_fb, then blit that. */
        if (!m.render) {
            /* Frame-skipped: keep renderer state current (cheap) but skip the
             * per-scanline pixel work AND the panel blit. */
            gba_proxy_replay_norender(m.idx);
            s_ppu_us += esp_timer_get_time() - t;
            int free_skip = m.idx;
            xQueueSend(s_free_q, &free_skip, portMAX_DELAY);
            continue;
        }
        gba_proxy_replay(m.idx);
        int64_t tr = esp_timer_get_time();
        s_ppu_us += tr - t;
        if (s_show_fps) draw_fps_overlay(s_render_fb, GBA_W, GBA_H, s_cur_fps, s_cur_cpu0, s_cur_snd);
        ili9341_write_frame_rgb565_custom(s_render_fb, GBA_W, GBA_H, 3.0f, false);
        int64_t t2 = esp_timer_get_time();
        s_disp_us += t2 - tr;                         /* PPA + DSI draw only */
#else
        ili9341_write_frame_rgb565_custom(s_fb[m.idx], GBA_W, GBA_H, 3.0f, false);
        int64_t t2 = esp_timer_get_time();
        s_disp_us += t2 - t;                          /* PPA + DSI draw only */
#endif
        /* Audio is handled by the dedicated gba_audio_task (core 1), overlapping
         * this render+draw instead of serializing after it. */
        (void)m.frames;
        s_disp_frames++;
        int free_idx = m.idx;
        xQueueSend(s_free_q, &free_idx, portMAX_DELAY);  /* hand buffer back */
    }
    xSemaphoreGive(s_disp_done);
    vTaskDelete(NULL);
}
#endif

/* Pull all available audio frames out of the core into dst (cap AUDIO_FRAMES_CAP),
 * discarding any overflow so the core's audio buffer doesn't back up. Returns the
 * number of frames stored in dst. */
static int drain_audio(struct mCore *core, int16_t *dst)
{
    struct mAudioBuffer *ab = core->getAudioBuffer(core);
    size_t avail = mAudioBufferAvailable(ab);
    int total = 0;
    while (avail > 0) {
        if (total < AUDIO_FRAMES_CAP) {
            size_t room = AUDIO_FRAMES_CAP - total;
            size_t want = avail < room ? avail : room;
            size_t got  = mAudioBufferRead(ab, dst + (size_t)total * 2, want);
            if (got == 0) break;
            total += (int)got;
            avail -= got;
        } else {
            int16_t scratch[256];   /* overflow: read and discard */
            size_t want = avail > 128 ? 128 : avail;
            size_t got  = mAudioBufferRead(ab, scratch, want);
            if (got == 0) break;
            avail -= got;
        }
    }
    return total;
}

/* ─── Minimal in-memory ZIP extractor ───────────────────────────────
 * ESP-IDF's bundled miniz has the ZIP archive API compiled out, but the raw
 * deflate decoder (tinfl) is available. Parse the ZIP central directory by
 * hand, pick the first .gba entry (else the largest entry), and inflate it
 * into a freshly-allocated PSRAM buffer. On success returns the buffer (caller
 * frees) and writes its size to *out_size; returns NULL on failure. */
static inline uint16_t zrd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t zrd32(const uint8_t *p) {
    return (uint32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
}

static uint8_t *gba_unzip_rom(const uint8_t *zip, size_t zlen, long *out_size)
{
    if (zlen < 22) return NULL;
    long eocd = -1, scan_start = (long)zlen - 22, scan_min = scan_start - 65536;
    if (scan_min < 0) scan_min = 0;
    for (long i = scan_start; i >= scan_min; i--) {
        if (zrd32(zip + i) == 0x06054b50UL) { eocd = i; break; }   /* EOCD sig */
    }
    if (eocd < 0) { ESP_LOGE(TAG, "zip: EOCD not found"); return NULL; }

    uint16_t total  = zrd16(zip + eocd + 10);
    uint32_t cd_ofs = zrd32(zip + eocd + 16);
    if (cd_ofs >= zlen) { ESP_LOGE(TAG, "zip: bad CD offset"); return NULL; }

    uint32_t best_lho = 0, best_csize = 0, best_usize = 0;
    uint16_t best_method = 0;
    bool found = false, found_rom_ext = false;
    char name[128];

    long p = cd_ofs;
    for (uint16_t i = 0; i < total && p + 46 <= (long)zlen; i++) {
        if (zrd32(zip + p) != 0x02014b50UL) break;     /* central dir header sig */
        uint16_t method = zrd16(zip + p + 10);
        uint32_t csize  = zrd32(zip + p + 20);
        uint32_t usize  = zrd32(zip + p + 24);
        uint16_t fnlen  = zrd16(zip + p + 28);
        uint16_t exlen  = zrd16(zip + p + 30);
        uint16_t cmlen  = zrd16(zip + p + 32);
        uint32_t lho    = zrd32(zip + p + 42);

        size_t n = fnlen < sizeof(name) - 1 ? fnlen : sizeof(name) - 1;
        memcpy(name, zip + p + 46, n);
        name[n] = '\0';

        const char *e = strrchr(name, '.');
        bool is_rom_ext = e && strcasecmp(e, ".gba") == 0;

        if ((is_rom_ext && !found_rom_ext) || (!found_rom_ext && usize > best_usize)) {
            best_lho = lho; best_csize = csize; best_usize = usize;
            best_method = method; found = true;
            if (is_rom_ext) { found_rom_ext = true; ESP_LOGI(TAG, "zip: ROM entry '%s'", name); }
        }
        p += 46 + fnlen + exlen + cmlen;
    }

    if (!found || best_usize == 0) { ESP_LOGE(TAG, "zip: no usable entry"); return NULL; }

    if (best_lho + 30 > zlen || zrd32(zip + best_lho) != 0x04034b50UL) {
        ESP_LOGE(TAG, "zip: bad local header"); return NULL;
    }
    uint16_t l_fnlen = zrd16(zip + best_lho + 26);
    uint16_t l_exlen = zrd16(zip + best_lho + 28);
    size_t data_ofs = best_lho + 30 + l_fnlen + l_exlen;
    if (data_ofs + best_csize > zlen) { ESP_LOGE(TAG, "zip: truncated data"); return NULL; }

    uint8_t *out = heap_caps_malloc(best_usize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!out) { ESP_LOGE(TAG, "zip: ROM alloc failed (%lu)", (unsigned long)best_usize); return NULL; }

    if (best_method == 0) {                 /* stored, no compression */
        memcpy(out, zip + data_ofs, best_usize);
    } else if (best_method == 8) {          /* raw deflate */
        size_t got = tinfl_decompress_mem_to_mem(out, best_usize, zip + data_ofs, best_csize,
                                                 TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
        if (got == TINFL_DECOMPRESS_MEM_TO_MEM_FAILED) {
            ESP_LOGE(TAG, "zip: inflate failed"); heap_caps_free(out); return NULL;
        }
        best_usize = got;
    } else {
        ESP_LOGE(TAG, "zip: unsupported method %u", best_method); heap_caps_free(out); return NULL;
    }
    *out_size = (long)best_usize;
    return out;
}

void gba_run(const char *rom_path)
{
    ESP_LOGI(TAG, "Starting GBA emulator, ROM=%s", rom_path);
    s_quit = false;
    /* g_gba_prof: set to 1 to log instruction-mix + memory-region profiling. */

    /* Silence mGBA's per-event UART spam before anything in the core can log. */
    mLogSetDefaultLogger(&s_gba_logger);

    s_fb[0]    = heap_caps_calloc(1, GBA_W * GBA_H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_fb[1]    = heap_caps_calloc(1, GBA_W * GBA_H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_audio[0] = heap_caps_malloc(AUDIO_FRAMES_CAP * 2 * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_audio[1] = heap_caps_malloc(AUDIO_FRAMES_CAP * 2 * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_audio_rs = heap_caps_malloc(AUDIO_FRAMES_CAP * 2 * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_fb[0] || !s_fb[1] || !s_audio[0] || !s_audio[1]) {
        ESP_LOGE(TAG, "fb/audio alloc failed"); goto cleanup;
    }

    if (odroid_sdcard_open("/sd") != ESP_OK) { ESP_LOGE(TAG, "SD open failed"); goto cleanup; }

    /* Read the ROM into PSRAM (avoids per-access SD reads). A .zip is read into
     * a temporary buffer and the contained .gba is inflated into s_rom. */
    long rom_size = 0;
    {
        FILE *f = fopen(rom_path, "rb");
        if (!f) { ESP_LOGE(TAG, "open ROM failed: %s", rom_path); goto cleanup; }
        fseek(f, 0, SEEK_END); long file_size = ftell(f); fseek(f, 0, SEEK_SET);

        const char *ext = strrchr(rom_path, '.');
        bool is_zip = ext && strcasecmp(ext, ".zip") == 0;

        if (is_zip) {
            uint8_t *zip_buf = heap_caps_malloc(file_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!zip_buf) { fclose(f); ESP_LOGE(TAG, "zip buf alloc failed (%ld)", file_size); goto cleanup; }
            size_t zread = fread(zip_buf, 1, file_size, f);
            fclose(f);
            s_rom = gba_unzip_rom(zip_buf, zread, &rom_size);
            heap_caps_free(zip_buf);
            if (!s_rom) { ESP_LOGE(TAG, "zip: failed to extract .gba"); goto cleanup; }
            ESP_LOGI(TAG, "ROM extracted from zip: %ld bytes", rom_size);
        } else {
            rom_size = file_size;
            s_rom = heap_caps_malloc(rom_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!s_rom) { fclose(f); ESP_LOGE(TAG, "ROM PSRAM alloc failed (%ld)", rom_size); goto cleanup; }
            size_t got = fread(s_rom, 1, rom_size, f);
            fclose(f);
            ESP_LOGI(TAG, "ROM loaded: %u bytes", (unsigned)got);
        }
    }

    struct mCore *core = GBACoreCreate();
    if (!core) { ESP_LOGE(TAG, "GBACoreCreate failed"); goto cleanup; }
    /* Free the JIT's 64KB exec arena + cache (allocated by the boot selftest) BEFORE
     * the core allocs its 32KB IWRAM, so IWRAM can claim a contiguous block of fast
     * INTERNAL SRAM instead of falling back to slow PSRAM. Re-init the JIT right after
     * (no blocks cached yet) — IWRAM is interpreter-hot, so this is a net win. */
    gba_jit_release();
    core->init(core);
    gba_jit_init();

    mCoreConfigInit(&core->config, "tab5");
    mCoreConfigSetUIntValue(&core->config, "sampleRate", AUDIO_SAMPLE_RATE);
    /* Detect and skip CPU idle loops — large speedup for many games. */
    mCoreConfigSetValue(&core->config, "idleOptimization", "remove");
    /* CRITICAL: _GBACoreLoadConfig sets gba->audio.masterVolume = core->opts.volume,
     * and we call loadConfig directly (without mCoreConfigMap populating opts), so
     * opts.volume defaults to 0 → the mixer multiplies every sample by 0 → SILENCE.
     * Set the volume (0x100 = GBA_AUDIO_VOLUME_MAX) and unmute before loadConfig. */
    core->opts.volume = 0x100;
    core->opts.mute = false;
    core->loadConfig(core, &core->config);
    core->setVideoBuffer(core, s_fb[0], GBA_W);
    core->setAudioBufferSize(core, 1024);

    struct VFile *romvf = VFileFromMemory(s_rom, rom_size);
    if (!core->loadROM(core, romvf)) { ESP_LOGE(TAG, "loadROM failed"); goto cleanup; }

    /* s_rom is a writable PSRAM buffer, so mark the ROM NON-pristine: this disables
     * mGBA's copy-on-write (_pristineCow) and lets ROM writes (RTC/save-detect) land
     * in s_rom in place; hand the buffer's lifetime to mGBA (frees on unloadROM) and
     * drop our copy to avoid a double free. */
    if (s_rom) {
        struct GBA *gbacore = (struct GBA *)core->board;
        if ((void *)gbacore->memory.rom == (void *)s_rom) {
            gbacore->isPristine = false;
            s_rom = NULL;
        }
    }

    /* Save file next to the ROM (.sav). */
    {
        char save[300];
        snprintf(save, sizeof(save), "%s", rom_path);
        char *dot = strrchr(save, '.');
        if (dot) strcpy(dot, ".sav"); else strcat(save, ".sav");
        struct VFile *savevf = VFileOpen(save, O_RDWR | O_CREAT);
        if (savevf) core->loadSave(core, savevf);
    }

    core->reset(core);

#if GBA_PROXY_RENDER
    /* Install the record/replay proxy so PPU rendering can run on core 1.
     * (After reset: the software renderer is associated by now.) */
    s_render_fb = heap_caps_calloc(1, GBA_W * GBA_H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_render_fb || !gba_proxy_install(core, s_render_fb)) {
        ESP_LOGE(TAG, "proxy install failed"); goto cleanup;
    }
#endif

    unsigned rate = core->audioSampleRate(core);
    ESP_LOGI(TAG, "GBA core audio rate %u Hz (codec fixed at %d, resampled per frame)", rate, AUDIO_SAMPLE_RATE);
    s_sample_rate_dbg = AUDIO_SAMPLE_RATE;
#if GBA_AUDIO
    /* Pin the codec at a fixed rate; the GBA rate is game-controlled (32768 /
     * 65536 / …) and changes mid-game, so we resample to this in audio_resample_48k. */
    odroid_audio_init(AUDIO_SAMPLE_RATE);
#else
    ESP_LOGW(TAG, "AUDIO DISABLED (GBA_AUDIO=0) — measuring CPU ceiling, free-running");
#endif

    /* Portrait layout: game upright top, on-screen gamepad bottom. */
    odroid_input_xy_menu_disable = true;
    display_set_emu_portrait(true);
    ili9341_write_frame_rgb565_custom(NULL, GBA_W, GBA_H, 3.0f, false);
    odroid_vpad_draw();

    odroid_gamepad_state gp_prev;
    odroid_input_gamepad_read(&gp_prev);

    int frame = 0;
    unsigned skip_ctr = 0;
    int64_t fps_t = esp_timer_get_time();
    int64_t acc_cpu = 0, acc_wait = 0, acc_snd = 0;
    long acc_aframes = 0;   /* audio frames drained per 60-frame window (diagnose pacing) */

#if GBA_PIPELINE
    /* Spin up the display/audio consumer on core 1. */
    s_disp_us = 0; s_disp_frames = 0;
    s_free_q    = xQueueCreate(2, sizeof(int));
    s_disp_q    = xQueueCreate(3, sizeof(frame_msg_t));
    s_disp_done = xSemaphoreCreateBinary();
    if (!s_free_q || !s_disp_q || !s_disp_done) { ESP_LOGE(TAG, "pipeline alloc failed"); goto cleanup; }
    for (int i = 0; i < 2; i++) { int idx = i; xQueueSend(s_free_q, &idx, 0); }
    BaseType_t ok = xTaskCreatePinnedToCore(gba_display_task, "gba_disp", 4096,
                                            NULL, 5, NULL, 1 /* core 1 */);
    if (ok != pdPASS) { ESP_LOGE(TAG, "display task create failed"); goto cleanup; }

#if GBA_AUDIO
    /* Dedicated audio task on core 1 (higher prio than display so it keeps the
     * I2S DMA fed; ~16KB stream ≈ a few frames of slack). */
    s_aud_stream = xStreamBufferCreate(16384, 4);
    s_aud_done   = xSemaphoreCreateBinary();
    if (!s_aud_stream || !s_aud_done) { ESP_LOGE(TAG, "audio stream alloc failed"); goto cleanup; }
    s_aud_run = true;
    if (xTaskCreatePinnedToCore(gba_audio_task, "gba_audio", 6144, NULL, 6, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "audio task create failed"); goto cleanup;
    }
#endif
    ESP_LOGI(TAG, "dual-core pipeline: emulate@core0, render+display@core1, audio@core1-task");

    while (!s_quit) {
        int idx;
        int64_t t0 = esp_timer_get_time();
        xQueueReceive(s_free_q, &idx, portMAX_DELAY);     /* wait for a free buffer */
        int64_t t1 = esp_timer_get_time();
        acc_wait += t1 - t0;

#if GBA_PROXY_RENDER
        gba_proxy_begin(idx);                             /* log frame into buffer idx  */
        core->setKeys(core, read_keys());
        core->runFrame(core);                             /* no pixels: just logs       */
        gba_proxy_end(idx);                               /* snapshot VRAM/OAM for core1 */
#else
        core->setVideoBuffer(core, s_fb[idx], GBA_W);     /* render into this buffer */
        core->setKeys(core, read_keys());
        core->runFrame(core);
#endif
        acc_cpu += esp_timer_get_time() - t1;             /* emulation only            */

        /* Drain this frame's audio and push it to the audio task. The stream's
         * back-pressure (blocks when full) paces emulation to real time. */
        int64_t t_snd = esp_timer_get_time();
        int frames = drain_audio(core, s_audio[idx]);
        acc_aframes += frames;
#if GBA_AUDIO
        if (frames > 0 && s_audio_rs) {
            int rsn = audio_resample_48k(s_audio_rs, AUDIO_FRAMES_CAP * 2, s_audio[idx], frames,
                                         core->audioSampleRate(core));
            if (rsn > 0) xStreamBufferSend(s_aud_stream, s_audio_rs, (size_t)rsn * 4, portMAX_DELAY);
        }
#endif
        acc_snd += esp_timer_get_time() - t_snd;          /* audio handoff + pacing     */

        /* Frame-skip: render 1 of every (skip+1) frames; emulation runs every
         * frame so game speed/audio are unaffected — only displayed frames drop. */
        int render = (s_frameskip == 0) || (skip_ctr % (s_frameskip + 1) == 0);
        skip_ctr++;
        frame_msg_t m = { idx, 0, render };
        xQueueSend(s_disp_q, &m, portMAX_DELAY);          /* hand off to core 1 (render) */

        odroid_gamepad_state gp;
        odroid_input_gamepad_read(&gp);
        if (gp.values[ODROID_INPUT_MENU] && !gp_prev.values[ODROID_INPUT_MENU]) { s_quit = true; }
        /* SELECT+R cycles frame-skip 0→1→2 (edge-detected on R while SELECT held). */
        if (gp.values[ODROID_INPUT_SELECT] && gp.values[ODROID_INPUT_R] && !gp_prev.values[ODROID_INPUT_R]) {
            s_frameskip = (s_frameskip + 1) % 3;
            ESP_LOGW(TAG, "frameskip = %d", s_frameskip);
        }
        gp_prev = gp;

        if (++frame >= 60) {
            int64_t now = esp_timer_get_time();
            int df = s_disp_frames ? s_disp_frames : 1;
            s_cur_fps = (int)(frame * 1000000LL / (now - fps_t));
            s_cur_cpu0 = (int)(acc_cpu / frame / 1000);
            s_cur_snd = (int)(acc_snd / frame / 1000);
            if (g_gba_prof) {
                unsigned long ti = g_prof_cat[0] + g_prof_cat[1] + g_prof_cat[2] + g_prof_cat[3];
                unsigned long tm = 0; for (int r = 0; r < 16; r++) tm += g_prof_rgn[r];
                if (ti == 0) ti = 1;
                if (tm == 0) tm = 1;
                unsigned long total_i = ti + g_jit_instrs;     /* JIT + interpreter instrs */
                if (total_i == 0) total_i = 1;
                ESP_LOGW(TAG, "PROF split: JIT=%lu%% INTERP=%lu%% | total %luK instr/frame (JIT %luK + interp %luK)",
                         (unsigned long)g_jit_instrs * 100 / total_i, ti * 100 / total_i,
                         total_i / 1000 / (unsigned)frame,
                         (unsigned long)g_jit_instrs / 1000 / (unsigned)frame, ti / 1000 / (unsigned)frame);
                ESP_LOGW(TAG, "PROF interp-mix: ALU=%lu%% LDST=%lu%% BR=%lu%% OTH=%lu%%",
                         g_prof_cat[0]*100/ti, g_prof_cat[1]*100/ti, g_prof_cat[2]*100/ti, g_prof_cat[3]*100/ti);
                ESP_LOGW(TAG, "PROF mem-region: IWRAM=%lu%% EWRAM=%lu%% ROM=%lu%% PAL/VRAM/OAM=%lu%% IO=%lu%% other=%lu%% | %luK acc/frame",
                         g_prof_rgn[3]*100/tm, g_prof_rgn[2]*100/tm,
                         (g_prof_rgn[8]+g_prof_rgn[9]+g_prof_rgn[10]+g_prof_rgn[11]+g_prof_rgn[12]+g_prof_rgn[13])*100/tm,
                         (g_prof_rgn[5]+g_prof_rgn[6]+g_prof_rgn[7])*100/tm,
                         g_prof_rgn[4]*100/tm, (g_prof_rgn[0]+g_prof_rgn[1]+g_prof_rgn[14]+g_prof_rgn[15])*100/tm,
                         tm/1000/(unsigned)frame);
                ESP_LOGW(TAG, "PROF dispatch: notROM/IWRAM=%u noCode(untranslatable)=%u noFit=%u | PC region: 0x00=%u 0x02EWRAM=%u 0x03IWRAM=%u 0x08ROM=%u",
                         g_disp_notrom, g_disp_nocode, g_disp_nofit,
                         g_disp_pc[0], g_disp_pc[2], g_disp_pc[3], g_disp_pc[8]);
                for (int i = 0; i < 4; i++) g_prof_cat[i] = 0;
                for (int r = 0; r < 16; r++) g_prof_rgn[r] = 0;
                g_jit_instrs = 0; g_disp_notrom = 0; g_disp_nocode = 0; g_disp_nofit = 0;
                for (int r = 0; r < 16; r++) g_disp_pc[r] = 0;
            }
            ESP_LOGI(TAG, "FPS=%d aframes=%ld  CPU0=%lldms WAIT=%lldms SND=%lldms | core1 render=%lld draw=%lld aud=%lld",
                     (int)(frame * 1000000LL / (now - fps_t)), acc_aframes,
                     acc_cpu / frame / 1000, acc_wait / frame / 1000, acc_snd / frame / 1000,
                     s_ppu_us / df / 1000, s_disp_us / df / 1000, s_aud_us / df / 1000);
            frame = 0; fps_t = now; acc_cpu = 0; acc_wait = 0; acc_snd = 0; acc_aframes = 0;
            s_disp_us = 0; s_aud_us = 0; s_aud_frames = 0; s_disp_frames = 0;
            s_ppu_us = 0;
        }
    }

    /* Drain the pipeline: sentinel stops the display task; wait for it to exit. */
    frame_msg_t stop = { -1, 0 };
    xQueueSend(s_disp_q, &stop, portMAX_DELAY);
    xSemaphoreTake(s_disp_done, portMAX_DELAY);

#if GBA_AUDIO
    /* Stop the audio task (it wakes on the receive timeout, sees the flag, exits). */
    s_aud_run = false;
    if (s_aud_done) xSemaphoreTake(s_aud_done, portMAX_DELAY);
#endif
#else /* serial single-core path */
    int64_t acc_vid = 0, acc_aud = 0;
    (void)acc_wait;
    while (!s_quit) {
        int64_t t = esp_timer_get_time();

        core->setVideoBuffer(core, s_fb[0], GBA_W);
        core->setKeys(core, read_keys());
        core->runFrame(core);
        int64_t t_cpu = esp_timer_get_time();

        ili9341_write_frame_rgb565_custom(s_fb[0], GBA_W, GBA_H, 3.0f, false);
        int64_t t_vid = esp_timer_get_time();
        acc_vid += t_vid - t_cpu;
        acc_cpu += t_cpu - t;

        int frames = drain_audio(core, s_audio[0]);
#if GBA_AUDIO
        audio_flush(s_audio[0], frames);
#endif
        acc_aud += esp_timer_get_time() - t_vid;

        odroid_gamepad_state gp;
        odroid_input_gamepad_read(&gp);
        if (gp.values[ODROID_INPUT_MENU] && !gp_prev.values[ODROID_INPUT_MENU]) { s_quit = true; break; }
        gp_prev = gp;

        if (++frame >= 60) {
            int64_t now = esp_timer_get_time();
            ESP_LOGI(TAG, "FPS=%d  CPU=%lldms VID=%lldms AUD=%lldms",
                     (int)(frame * 1000000LL / (now - fps_t)),
                     acc_cpu / frame / 1000, acc_vid / frame / 1000, acc_aud / frame / 1000);
            frame = 0; fps_t = now; acc_cpu = 0; acc_vid = 0; acc_aud = 0;
        }
    }
#endif

#if GBA_PROXY_RENDER
    gba_proxy_uninstall(core);
#endif
    core->unloadROM(core);
    mCoreConfigDeinit(&core->config);
    core->deinit(core);

#if GBA_AUDIO
    odroid_audio_terminate();
#endif
    odroid_input_xy_menu_disable = false;
    odroid_vpad_disable();
    display_set_emu_portrait(false);

cleanup:
#if GBA_PIPELINE && GBA_AUDIO
    /* If we bailed via goto before the normal stop, make sure the audio task is
     * gone before deleting its stream. */
    if (s_aud_run) { s_aud_run = false; if (s_aud_done) xSemaphoreTake(s_aud_done, pdMS_TO_TICKS(300)); }
    if (s_aud_stream) { vStreamBufferDelete(s_aud_stream); s_aud_stream = NULL; }
    if (s_aud_done)   { vSemaphoreDelete(s_aud_done); s_aud_done = NULL; }
#endif
#if GBA_PIPELINE
    if (s_disp_q)    { vQueueDelete(s_disp_q);    s_disp_q = NULL; }
    if (s_free_q)    { vQueueDelete(s_free_q);    s_free_q = NULL; }
    if (s_disp_done) { vSemaphoreDelete(s_disp_done); s_disp_done = NULL; }
#endif
    if (s_fb[0])    { heap_caps_free(s_fb[0]);    s_fb[0] = NULL; }
    if (s_fb[1])    { heap_caps_free(s_fb[1]);    s_fb[1] = NULL; }
    if (s_render_fb){ heap_caps_free(s_render_fb); s_render_fb = NULL; }
    if (s_audio[0]) { heap_caps_free(s_audio[0]); s_audio[0] = NULL; }
    if (s_audio[1]) { heap_caps_free(s_audio[1]); s_audio[1] = NULL; }
    if (s_audio_rs) { heap_caps_free(s_audio_rs); s_audio_rs = NULL; }
    if (s_rom)      { heap_caps_free(s_rom);      s_rom = NULL; }
    ESP_LOGI(TAG, "GBA emulator shutdown complete");
}
