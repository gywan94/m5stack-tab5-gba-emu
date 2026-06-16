#
# Makefile — build libppu.a (PPU static library for the AOT runtime).
#
# Builds the mGBA software renderer (the real one from the upstream
# tree, not a simplified reimplementation) as a static library. The
# renderer is driven by hal_ppu_render() in hal_c/runtime.c at frame
# tick time.
#
# The mGBA source files transitively depend on a large slice of the
# mGBA core (GBA ARM CPU, GBACore, mTimingEvent, mCacheSet, util).
# We do NOT pull all of that in. Instead, every mGBA-derived .c file
# is force-pre-included with `mgba_shim.h`, a self-contained header
# that defines the small subset of types, enums, bitfield macros, and
# helper functions the renderer actually touches. The corresponding
# system <mgba/...> include paths are satisfied by empty stub
# headers in matching subdirectories.
#
# Targets:
#   make              -> libppu.a
#   make test         -> compile + run the standalone C smoke test
#   make clean        -> remove build artifacts
#   make rebuild      -> clean + build
#

CC      ?= gcc
AR      ?= ar
RANLIB  ?= ranlib
ifeq ($(OS),Windows_NT)
# Use PowerShell's `New-Item -ItemType Directory -Force` for
# directory creation and `Remove-Item -Recurse -Force` for
# removal. These DO NOT create the phantom NUL file that the
# Windows `cmd /c mkdir` and `cmd /c rmdir` invocations would
# create (a well-known Win32 command-shell quirk when the args
# are unquoted). PowerShell is invoked via `powershell -NoProfile
# -Command ...`.
MKDIR_P  = powershell -NoProfile -Command "New-Item -ItemType Directory -Force -Path '$(BUILD_DIR)' | Out-Null"
RMDIR_R  = powershell -NoProfile -Command "if (Test-Path '$(BUILD_DIR)') { Remove-Item -Recurse -Force '$(BUILD_DIR)' }"
RM_FILE  = powershell -NoProfile -Command "if (Test-Path '$1') { Remove-Item -Force '$1' }"
else
MKDIR_P ?= mkdir -p
RMDIR_R ?= rm -rf
RM_FILE ?= rm -f
endif
CFLAGS  ?= -O2 -g -std=c99 -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable -Wno-unused-function -Wno-unused-but-set-variable
CPPFLAGS = -I.

BUILD_DIR = build
LIB       = libppu.a

# Force-include the shim before any system header. The shim defines
# every type/macro/symbol the renderer references, so the mGBA source
# files compile in isolation.
MGBA_SHIM_FLAGS = -include mgba_shim.h

# Real mGBA source files (the renderer we are vendoring).
MGBA_SRCS = video-software.c software-mode0.c software-bg.c \
            software-obj.c common.c cache-set.c

# Common object directory.
MGBA_OBJS = $(addprefix $(BUILD_DIR)/, $(MGBA_SRCS:.c=.o))

# Test binary — uses a tiny custom C harness that constructs a
# GBAVideoSoftwareRenderer, feeds it a hand-built VRAM/palette/OAM
# scene, and checks known pixel outputs. This is what tests whether
# the renderer actually works.
TEST_SRCS = test_ppu_standalone.c
TEST_OBJS = $(addprefix $(BUILD_DIR)/, $(TEST_SRCS:.c=.o))
TEST_BIN  = $(BUILD_DIR)/test_ppu_standalone.exe

.PHONY: all test clean rebuild
all: $(LIB)

# Create the build directory.
$(BUILD_DIR):
	@$(MKDIR_P)

# Build the mGBA renderer objects with the shim pre-included.
$(BUILD_DIR)/%.o: %.c mgba_shim.h | $(BUILD_DIR)
	@echo "CC  $<"
	@$(CC) $(CPPFLAGS) $(CFLAGS) $(MGBA_SHIM_FLAGS) -c $< -o $@

# Archive.
$(LIB): $(MGBA_OBJS) | $(BUILD_DIR)
	@$(AR) rcs $@ $(MGBA_OBJS)
	@$(RANLIB) $@
	@echo "Built $@ ($^)" 

# Test object.
$(BUILD_DIR)/test_ppu_standalone.o: test_ppu_standalone.c mgba_shim.h | $(BUILD_DIR)
	@echo "CC  $<"
	@$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

# Test binary — links the renderer + test harness into a host exe.
$(TEST_BIN): $(TEST_OBJS) $(MGBA_OBJS) | $(BUILD_DIR)
	@echo "LD  $@"
	@$(CC) $(CFLAGS) -o $@ $^

test: $(TEST_BIN)
	@echo "Running standalone PPU test..."
	@./$(TEST_BIN)

clean:
	-@$(RMDIR_R)
	-@$(call RM_FILE,$(LIB))

rebuild: clean all
