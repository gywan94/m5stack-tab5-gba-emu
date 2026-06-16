#include <stdio.h>
#include "app_common.h"
#include "file_browser.h"
#include "gba_run.h"
#include "gba_jit.h"
#include "esp_log.h"

static const char *TAG = "gba_tab5";

void app_main(void)
{
    ESP_LOGI(TAG, "=== GBA Tab5 (mGBA) Starting ===");

    app_init();

    /* Bring up the dynamic recompiler (allocates the exec arena + block cache and
     * arms the runtime JIT config). Also self-checks codegen on this hardware. */
    gba_jit_selftest();

    file_browser_init("/sd");

    /* Pick a .gba/.zip from /sd, play it, and return to the picker when the game
     * exits (MENU). Backing out of the picker returns to the OTA launcher. */
    for (;;) {
        char rom_path[256];
        if (file_browser_run(rom_path, sizeof(rom_path)) != 0) {
            ESP_LOGW(TAG, "No ROM selected, returning to launcher");
            app_return_to_launcher();
            break;
        }
        ESP_LOGI(TAG, "Selected ROM: %s", rom_path);
        gba_run(rom_path);
        ESP_LOGI(TAG, "Game exited, back to file browser");
    }
}
