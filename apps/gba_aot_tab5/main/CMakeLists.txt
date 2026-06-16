idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES app_common gba_aot_runtime odroid bsp ppa_engine
)

# Optional: if tools/build_aot.ps1 has dropped gba_aot_blob.c into this
# directory, include it so the AOT ELF bytes get linked into .rodata.
# The blob file is intentionally NOT checked in — it must be generated
# locally for each game. Without it the app builds fine (the runtime
# exposes weak stubs) and shows a "no AOT payload" splash on boot.
set(blob "${CMAKE_CURRENT_LIST_DIR}/gba_aot_blob.c")
if (EXISTS "${blob}")
    message(STATUS "[gba_aot_tab5] Including AOT blob: ${blob}")
    target_sources(${COMPONENT_LIB} PRIVATE "${blob}")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE GBA_AOT_BLOB_PRESENT=1)
else()
    message(STATUS "[gba_aot_tab5] No gba_aot_blob.c — splash screen fallback")
endif()