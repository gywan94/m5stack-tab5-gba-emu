idf_component_register(
    SRCS "app_hal.c"
    INCLUDE_DIRS "include"
    # esp_timer.h lives in components/esp_timer — needs to be a REQUIRES.
    # esp_log / freertos / heap_caps are part of IDF core in v5.5.
    REQUIRES esp_timer
)