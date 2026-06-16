idf_component_register(
    SRCS "gba_run.c" "gba_video_proxy.c" "gba_jit.c"
    INCLUDE_DIRS "."
    REQUIRES mgba odroid bsp gamepad ppa_engine audio esp_timer freertos esp_rom hal esp_mm esp_partition)
