all: gdbtest.z64
.PHONY: all

BUILD_DIR = build
LIBDRAGON_PREVIEW = 2
include $(N64_INST)/include/n64.mk

# Build with -O0 -g3 for crisp source-level stepping and local variable inspection
N64_CFLAGS += -O0 -g3

OBJS = $(BUILD_DIR)/gdbtest.o

gdbtest.z64: N64_ROM_TITLE = "N64cart GDB Test"

$(BUILD_DIR)/gdbtest.elf: $(OBJS)

clean:
	rm -rf $(BUILD_DIR) *.z64
.PHONY: clean

-include $(wildcard $(BUILD_DIR)/*.d)
