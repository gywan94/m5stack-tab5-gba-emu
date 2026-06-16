/* See gba_video_proxy.h for the design. */
#include "gba_video_proxy.h"

#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"

#include <mgba/core/core.h>
#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/video.h>
#include <mgba/internal/gba/memory.h>   /* GBA_SIZE_VRAM / GBA_SIZE_OAM */

static const char *TAG = "GBA_PROXY";

/* One logged renderer call. 8 bytes, kept small so a frame's worth fits in a
 * modest PSRAM ring. */
enum { PX_REG = 0, PX_PAL, PX_VRAM, PX_OAM, PX_LINE };
typedef struct {
    uint8_t  op;
    uint8_t  _pad;
    uint16_t addr;   /* PX_REG/PX_PAL: register/palette addr; PX_LINE: y */
    uint16_t val;    /* PX_REG/PX_PAL: value */
} px_cmd_t;

/* Plenty for raster-heavy frames: registers + 160 scanlines + palette + markers.
 * 16384 * 8B = 128KB per buffer. */
#define PX_MAX_OPS 16384

/* The proxy renderer: sits at gba->video.renderer, forwards setup calls to the
 * real backend and logs the per-frame hot calls. */
struct proxy_renderer {
    struct GBAVideoRenderer d;          /* must be first */
    struct GBAVideoRenderer *backend;
};

static struct proxy_renderer s_px;
static struct GBA          *s_gba       = NULL;
static uint16_t            *s_orig_vram = NULL;   /* backend's live pointers     */
static union GBAOAM        *s_orig_oam  = NULL;

static px_cmd_t  *s_log[GBA_PROXY_BUFS]   = { NULL, NULL };
static int        s_log_n[GBA_PROXY_BUFS] = { 0, 0 };
static uint16_t  *s_vram[GBA_PROXY_BUFS]  = { NULL, NULL };  /* VRAM snapshots */
static uint8_t   *s_oam[GBA_PROXY_BUFS]   = { NULL, NULL };  /* OAM snapshots  */

static int        s_cur = 0;      /* buffer core0 is currently logging into */
static bool       s_overflow = false;
static int        s_last_ops = 0;

/* Dirty-block VRAM tracking, so gba_proxy_end() copies only the 4KB blocks that
 * actually changed instead of the whole 96KB every frame. */
#define VRAM_BLOCK     0x1000                       /* 4KB */
#define VRAM_NBLOCKS   (GBA_SIZE_VRAM / VRAM_BLOCK) /* 24 */
static uint32_t   s_vram_frame_dirty = 0;  /* blocks written this frame      */
static uint32_t   s_vram_prev_dirty  = 0;  /* blocks written the prev frame  */
static bool       s_buf_inited[GBA_PROXY_BUFS] = { false, false };

static inline void px_push(uint8_t op, uint16_t addr, uint16_t val) {
    int n = s_log_n[s_cur];
    if (n >= PX_MAX_OPS) { s_overflow = true; return; }
    px_cmd_t *c = &s_log[s_cur][n];
    c->op = op; c->_pad = 0; c->addr = addr; c->val = val;
    s_log_n[s_cur] = n + 1;
}

/* ── Proxy renderer callbacks (run on core0 during runFrame) ───────────── */

static void px_init(struct GBAVideoRenderer *r) { (void)r; }
static void px_deinit(struct GBAVideoRenderer *r) { (void)r; }
static void px_reset(struct GBAVideoRenderer *r) {
    /* Forward reset to the backend (rare: soft reset). Safe because the caller
     * only resets while the pipeline is drained. */
    s_px.backend->reset(s_px.backend);
}

static uint32_t px_rendererId(const struct GBAVideoRenderer *r) {
    (void)r; return s_px.backend->rendererId(s_px.backend);
}
static bool px_loadState(struct GBAVideoRenderer *r, const void *st, size_t s) {
    (void)r; return s_px.backend->loadState(s_px.backend, st, s);
}
static void px_saveState(struct GBAVideoRenderer *r, void **st, size_t *s) {
    (void)r; s_px.backend->saveState(s_px.backend, st, s);
}
static void px_getPixels(struct GBAVideoRenderer *r, size_t *stride, const void **px) {
    (void)r; s_px.backend->getPixels(s_px.backend, stride, px);
}
static void px_putPixels(struct GBAVideoRenderer *r, size_t stride, const void *px) {
    (void)r; s_px.backend->putPixels(s_px.backend, stride, px);
}

static uint16_t px_writeVideoRegister(struct GBAVideoRenderer *r, uint32_t address, uint16_t value) {
    (void)r;
    px_push(PX_REG, (uint16_t)address, value);
    /* Like mGBA's threaded proxy, return the raw value (the backend's per-reg
     * masking is applied at replay; the unmasked value stored to IO is an
     * inaccuracy mGBA itself tolerates in threaded mode). */
    return value;
}

static void px_writePalette(struct GBAVideoRenderer *r, uint32_t address, uint16_t value) {
    (void)r;
    px_push(PX_PAL, (uint16_t)address, value);
}

static void px_writeVRAM(struct GBAVideoRenderer *r, uint32_t address) {
    (void)r;
    /* Track which 4KB block changed (handle the 0x18000+ VRAM mirror). */
    uint32_t off = address;
    if (off >= GBA_SIZE_VRAM) off -= 0x8000;
    if (off < GBA_SIZE_VRAM) s_vram_frame_dirty |= (1u << (off / VRAM_BLOCK));
    /* For replay, all VRAM writes are equivalent (mark-all-dirty); coalesce. */
    int n = s_log_n[s_cur];
    if (n > 0 && s_log[s_cur][n - 1].op == PX_VRAM) return;
    px_push(PX_VRAM, 0, 0);
}

static void px_writeOAM(struct GBAVideoRenderer *r, uint32_t oam) {
    (void)r; (void)oam;
    int n = s_log_n[s_cur];
    if (n > 0 && s_log[s_cur][n - 1].op == PX_OAM) return;
    px_push(PX_OAM, 0, 0);
}

static void px_drawScanline(struct GBAVideoRenderer *r, int y) {
    (void)r;
    px_push(PX_LINE, (uint16_t)y, 0);
}

static void px_finishFrame(struct GBAVideoRenderer *r) {
    (void)r;
    /* finishFrame is replayed implicitly at the end of gba_proxy_replay(). */
}

/* ── Public API ────────────────────────────────────────────────────────── */

bool gba_proxy_install(struct mCore *core, uint16_t *out_fb) {
    s_gba = (struct GBA *)core->board;
    struct GBAVideoRenderer *backend = s_gba->video.renderer;

    for (int i = 0; i < GBA_PROXY_BUFS; i++) {
        s_log[i]  = heap_caps_malloc(sizeof(px_cmd_t) * PX_MAX_OPS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        s_vram[i] = heap_caps_malloc(GBA_SIZE_VRAM, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        s_oam[i]  = heap_caps_malloc(GBA_SIZE_OAM,  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        s_log_n[i] = 0;
        if (!s_log[i] || !s_vram[i] || !s_oam[i]) {
            ESP_LOGE(TAG, "proxy buffer alloc failed");
            return false;
        }
    }

    memset(&s_px, 0, sizeof(s_px));
    s_px.backend = backend;
    s_px.d.init               = px_init;
    s_px.d.reset              = px_reset;
    s_px.d.deinit             = px_deinit;
    s_px.d.rendererId         = px_rendererId;
    s_px.d.loadState          = px_loadState;
    s_px.d.saveState          = px_saveState;
    s_px.d.writeVideoRegister = px_writeVideoRegister;
    s_px.d.writeVRAM          = px_writeVRAM;
    s_px.d.writePalette       = px_writePalette;
    s_px.d.writeOAM           = px_writeOAM;
    s_px.d.drawScanline       = px_drawScanline;
    s_px.d.finishFrame        = px_finishFrame;
    s_px.d.getPixels          = px_getPixels;
    s_px.d.putPixels          = px_putPixels;
    /* Mirror the data fields the core/AssociateRenderer set on the backend. */
    s_px.d.palette = backend->palette;
    s_px.d.vram    = backend->vram;
    s_px.d.oam     = backend->oam;
    s_px.d.cache   = backend->cache;

    /* Remember the backend's live memory pointers so replay can swap to
     * snapshots and uninstall can restore them. */
    s_orig_vram = backend->vram;
    s_orig_oam  = backend->oam;

    /* The backend renders into the persistent output buffer. */
    core->setVideoBuffer(core, out_fb, GBA_VIDEO_HORIZONTAL_PIXELS);

    /* Swap the proxy in front. */
    s_gba->video.renderer = &s_px.d;

    s_cur = 0;
    s_overflow = false;
    s_vram_frame_dirty = 0;
    s_vram_prev_dirty = 0;
    for (int i = 0; i < GBA_PROXY_BUFS; i++) s_buf_inited[i] = false;
    ESP_LOGI(TAG, "proxy installed (%d-buf log, %dKB VRAM snap each)",
             GBA_PROXY_BUFS, (int)(GBA_SIZE_VRAM / 1024));
    return true;
}

void gba_proxy_uninstall(struct mCore *core) {
    (void)core;
    if (!s_gba) return;
    s_gba->video.renderer = s_px.backend;
    s_px.backend->vram = s_orig_vram;
    s_px.backend->oam  = s_orig_oam;
    for (int i = 0; i < GBA_PROXY_BUFS; i++) {
        if (s_log[i])  { heap_caps_free(s_log[i]);  s_log[i] = NULL; }
        if (s_vram[i]) { heap_caps_free(s_vram[i]); s_vram[i] = NULL; }
        if (s_oam[i])  { heap_caps_free(s_oam[i]);  s_oam[i] = NULL; }
    }
    s_gba = NULL;
}

void gba_proxy_begin(int idx) {
    s_cur = idx;
    s_log_n[idx] = 0;
    s_overflow = false;
    s_vram_frame_dirty = 0;
}

void gba_proxy_end(int idx) {
    /* Copy only the VRAM blocks that changed. Buffer idx was last filled two
     * frames ago, so it must absorb this frame's AND the previous frame's dirty
     * blocks (the previous frame went into the other buffer). First fill of a
     * buffer copies everything. */
    uint32_t copy_set;
    if (!s_buf_inited[idx]) { copy_set = 0xFFFFFFFFu; s_buf_inited[idx] = true; }
    else                    { copy_set = s_vram_frame_dirty | s_vram_prev_dirty; }

    const uint8_t *src = (const uint8_t *)s_gba->video.vram;
    uint8_t *dst = (uint8_t *)s_vram[idx];
    for (int b = 0; b < VRAM_NBLOCKS; b++) {
        if (copy_set & (1u << b)) {
            memcpy(dst + b * VRAM_BLOCK, src + b * VRAM_BLOCK, VRAM_BLOCK);
        }
    }
    s_vram_prev_dirty = s_vram_frame_dirty;

    /* OAM is only 1KB — always copy. */
    memcpy(s_oam[idx], &s_gba->video.oam, GBA_SIZE_OAM);

    s_last_ops = s_log_n[idx];
    if (s_overflow) ESP_LOGW(TAG, "log overflow (>%d ops) — frame may glitch", PX_MAX_OPS);
}

void gba_proxy_replay(int idx) {
    struct GBAVideoRenderer *b = s_px.backend;
    /* Point the backend at this frame's VRAM/OAM snapshot. */
    b->vram = s_vram[idx];
    b->oam  = (union GBAOAM *)s_oam[idx];

    const px_cmd_t *log = s_log[idx];
    int n = s_log_n[idx];
    for (int i = 0; i < n; i++) {
        const px_cmd_t *c = &log[i];
        switch (c->op) {
        case PX_REG:  b->writeVideoRegister(b, c->addr, c->val); break;
        case PX_PAL:  b->writePalette(b, c->addr, c->val);       break;
        case PX_VRAM: b->writeVRAM(b, 0);                        break;
        case PX_OAM:  b->writeOAM(b, 0);                         break;
        case PX_LINE: b->drawScanline(b, c->addr);              break;
        default: break;
        }
    }
    b->finishFrame(b);
}

/* Frame-skip replay: apply this frame's register/palette/VRAM/OAM writes so the
 * backend's state and the VRAM/OAM snapshots stay current for the NEXT rendered
 * frame, but skip the per-scanline pixel rendering (the expensive part) and the
 * caller skips the panel blit. Same semantics as a normal emulator frameskip. */
void gba_proxy_replay_norender(int idx) {
    struct GBAVideoRenderer *b = s_px.backend;
    b->vram = s_vram[idx];
    b->oam  = (union GBAOAM *)s_oam[idx];
    const px_cmd_t *log = s_log[idx];
    int n = s_log_n[idx];
    for (int i = 0; i < n; i++) {
        const px_cmd_t *c = &log[i];
        switch (c->op) {
        case PX_REG:  b->writeVideoRegister(b, c->addr, c->val); break;
        case PX_PAL:  b->writePalette(b, c->addr, c->val);       break;
        case PX_VRAM: b->writeVRAM(b, 0);                        break;
        case PX_OAM:  b->writeOAM(b, 0);                         break;
        default: break;                                          /* skip PX_LINE */
        }
    }
    b->finishFrame(b);
}

int gba_proxy_last_ops(void) { return s_last_ops; }
