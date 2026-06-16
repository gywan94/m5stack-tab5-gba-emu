/* Platform memory glue for ESP32-P4: route mGBA's large allocations to PSRAM
 * (the GBA needs 256KB EWRAM + 32KB IWRAM + VRAM + the ROM mirror). */
#include <mgba-util/memory.h>
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *MEMGLUE_TAG = "GBA_MEM";

void* anonymousMemoryMap(size_t size) {
    /* Hot, smaller regions (IWRAM 32KB, VRAM 96KB, palette/oam, renderer
     * scanline buffers) go to fast internal RAM; the big EWRAM (256KB) and
     * anything large goes to PSRAM. Falls back to PSRAM if internal is full. */
    void *p = NULL;
    bool internal = false;
    if (size <= 0x40000) {   /* EWRAM 256KB, IWRAM 32KB, VRAM 96KB → internal */
        p = heap_caps_calloc(1, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (p) internal = true;
    }
    if (!p) {
        p = heap_caps_calloc(1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    /* Diagnostic: where did each large mGBA region land? PSRAM for EWRAM/IWRAM
     * is the biggest single CPU-bound slowdown — confirm placement on hardware.
     * Internal free shown so we can see headroom for tuning the 0x40000 cutoff. */
    ESP_LOGI(MEMGLUE_TAG, "alloc %7u B -> %-8s (internal free now %u B)",
             (unsigned)size, internal ? "INTERNAL" : "PSRAM",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    return p;
}

void mappedMemoryFree(void* memory, size_t size) {
    (void) size;
    heap_caps_free(memory);
}
