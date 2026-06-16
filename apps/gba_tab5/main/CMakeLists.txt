idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES app_common gba_run bsp gamepad ppa_engine file_browser
)
