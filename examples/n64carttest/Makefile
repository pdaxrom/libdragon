all: n64carttest.z64
.PHONY: all

BUILD_DIR = build
LIBDRAGON_PREVIEW = 2
include $(N64_INST)/include/n64.mk

OBJS = $(BUILD_DIR)/n64carttest.o

n64carttest.z64: N64_ROM_TITLE = "N64cart Test"
n64carttest.z64: N64_ROM_RTC = true

$(BUILD_DIR)/n64carttest.elf: $(OBJS)

clean:
	rm -rf $(BUILD_DIR) *.z64
.PHONY: clean

-include $(wildcard $(BUILD_DIR)/*.d)
