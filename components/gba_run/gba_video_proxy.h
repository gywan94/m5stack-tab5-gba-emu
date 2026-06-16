/*
 * gba_video_proxy — record/replay shim for mGBA's GBA software renderer so the
 * pixel rendering (PPU work) can run on a different core than ARM emulation.
 *
 * Modeled on mGBA's own GBVideoProxyRenderer (src/gb/extra/proxy.c), but with a
 * self-contained double-buffered command log instead of mGBA's mVideoLogger
 * (whose source isn't vendored here), and full per-frame VRAM/OAM snapshots
 * instead of dirty-block streaming.
 *
 * Flow:
 *   core0:  gba_proxy_begin(idx); core->runFrame();  gba_proxy_end(idx);
 *           runFrame's renderer calls are LOGGED into buffer idx (no pixels
 *           drawn on core0); end() snapshots VRAM+OAM for that frame.
 *   core1:  gba_proxy_replay(idx);
 *           replays the log into the real software renderer (which now reads the
 *           snapshot VRAM/OAM) → pixels land in the persistent output buffer.
 *
 * The backend renderer is driven ONLY by replay (always core1, in frame order),
 * so its per-scanline register cache stays consistent frame to frame.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

struct mCore;

#define GBA_PROXY_BUFS 2

/* Install the proxy in front of core's GBA software renderer. The backend will
 * render into out_fb (persistent w*h=240*160 RGB565, owned by caller). */
bool gba_proxy_install(struct mCore *core, uint16_t *out_fb);
void gba_proxy_uninstall(struct mCore *core);

/* core0: select the log buffer to fill, then run the frame, then snapshot. */
void gba_proxy_begin(int idx);
void gba_proxy_end(int idx);

/* core1 (or core0 in validation mode): replay log[idx] into the backend. */
void gba_proxy_replay(int idx);
void gba_proxy_replay_norender(int idx);   /* frameskip: apply state, skip pixels */

/* Number of render ops logged for the last begin()'d buffer (diagnostics). */
int gba_proxy_last_ops(void);
