# mGBA GBA core as an ESP-IDF component (minimal, software renderer, RGB565).
set(UP ${CMAKE_CURRENT_SOURCE_DIR}/upstream)

file(GLOB_RECURSE MGBA_SRCS
    ${UP}/src/arm/*.c
    ${UP}/src/core/*.c
    ${UP}/src/gba/*.c
    ${UP}/src/util/*.c
    ${UP}/src/third-party/inih/*.c)

# GBA audio pulls in the GB audio unit; nothing else from the GB core is built.
list(APPEND MGBA_SRCS ${UP}/src/gb/audio.c)

# Drop pieces we don't build on the Tab5 (GL renderer, PNG/ELF, zip/lzma vfs,
# the sqlite-backed game library, and any leftover test files).
list(FILTER MGBA_SRCS EXCLUDE REGEX "/renderers/gl\\.c$")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/image/(png-io|export)\\.c$")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/elf-read\\.c$")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/vfs/vfs-(zip|lzma|fd|dirent|devlist)\\.c$")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/core/library\\.c$")
# our glue/memory-glue.c provides anonymousMemoryMap (PSRAM); drop the stock one
list(FILTER MGBA_SRCS EXCLUDE REGEX "/util/memory\\.c$")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/test/")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/util/gui/")
list(FILTER MGBA_SRCS EXCLUDE REGEX "/util/gui\\.c$")

# Platform glue (version stamp + PSRAM-backed anonymousMemoryMap).
list(APPEND MGBA_SRCS
    ${CMAKE_CURRENT_SOURCE_DIR}/glue/version.c
    ${CMAKE_CURRENT_SOURCE_DIR}/glue/memory-glue.c)

idf_component_register(
    SRCS ${MGBA_SRCS}
    INCLUDE_DIRS "${UP}/include" "${UP}/src"
    REQUIRES heap esp_timer)

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    M_CORE_GBA
    COLOR_16_BIT
    COLOR_5_6_5
    DISABLE_THREADING
    MINIMAL_CORE=2
    ENABLE_VFS
    ENABLE_VFS_FILE
    MGBA_STANDALONE
    HAVE_STRDUP
    HAVE_STRNDUP
    HAVE_LOCALTIME_R
    HAVE_LOCALE
    HAVE_STRTOF_L
    HAVE_USELOCALE
    GBA_IWRAM_INTERNAL)   # tab5: 32KB IWRAM in fast internal SRAM (EWRAM stays PSRAM)

# mGBA is warning-heavy; don't let it fail the build. -O3 for the interpreter.
target_compile_options(${COMPONENT_LIB} PRIVATE
    -w
    -Wno-error=all
    -Wno-implicit-function-declaration
    -O3)
