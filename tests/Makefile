# SPDX-License-Identifier: AGPL-3.0-or-later
ifeq ($(origin CC),default)
CC := gcc
endif
ARM64_CC ?= aarch64-linux-gnu-gcc
QEMU_ARM64 ?= qemu-aarch64

CFLAGS := -std=c11 -Wall -Wextra -Werror
BUILD_DIR := build

HISI0181_NATIVE_BIN := $(BUILD_DIR)/test_hisi0181
HISI0181_ARM64_BIN := $(BUILD_DIR)/test_hisi0181_arm64
HISI02A2_NATIVE_BIN := $(BUILD_DIR)/test_hisi02a2
HISI02A2_ARM64_BIN := $(BUILD_DIR)/test_hisi02a2_arm64
HISI0173_NATIVE_BIN := $(BUILD_DIR)/test_hisi0173
HISI0173_ARM64_BIN := $(BUILD_DIR)/test_hisi0173_arm64
HISI0351_NATIVE_BIN := $(BUILD_DIR)/test_hisi0351
HISI0351_ARM64_BIN := $(BUILD_DIR)/test_hisi0351_arm64
HISI0343_NATIVE_BIN := $(BUILD_DIR)/test_hisi0343
HISI0343_ARM64_BIN := $(BUILD_DIR)/test_hisi0343_arm64

.PHONY: all test test-arm64 clean

all: test

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(HISI0181_NATIVE_BIN): test_hisi0181.c test_framework.h ../hisi0181/hisi0181_logic.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I../hisi0181 -o $@ test_hisi0181.c

$(HISI02A2_NATIVE_BIN): test_hisi02a2.c test_framework.h ../hisi02a2/hisi02a2_logic.h ../../platctl/include/plat_i2c_ioctl.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I../hisi02a2 -I../../platctl/include -o $@ test_hisi02a2.c

$(HISI0173_NATIVE_BIN): test_hisi0173.c test_framework.h ../hisi0173/hisi0173_logic.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I../hisi0173 -o $@ test_hisi0173.c

$(HISI0351_NATIVE_BIN): test_hisi0351.c test_framework.h ../hisi0351/hisi0351_proto.h ../../platctl/include/plat_scmi_ioctl.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I../hisi0351 -I../../platctl/include -o $@ test_hisi0351.c

$(HISI0343_NATIVE_BIN): test_hisi0343.c test_framework.h ../hisi0343/hisi0343_logic.h ../../platctl/include/plat_sfc_ioctl.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I../hisi0343 -I../../platctl/include -o $@ test_hisi0343.c

test: $(HISI0181_NATIVE_BIN) $(HISI02A2_NATIVE_BIN) $(HISI0173_NATIVE_BIN) $(HISI0351_NATIVE_BIN) $(HISI0343_NATIVE_BIN)
	./$(HISI0181_NATIVE_BIN)
	./$(HISI02A2_NATIVE_BIN)
	./$(HISI0173_NATIVE_BIN)
	./$(HISI0351_NATIVE_BIN)
	./$(HISI0343_NATIVE_BIN)

$(HISI0181_ARM64_BIN): test_hisi0181.c test_framework.h ../hisi0181/hisi0181_logic.h | $(BUILD_DIR)
	$(ARM64_CC) $(CFLAGS) -I../hisi0181 -static -o $@ test_hisi0181.c

$(HISI02A2_ARM64_BIN): test_hisi02a2.c test_framework.h ../hisi02a2/hisi02a2_logic.h ../../platctl/include/plat_i2c_ioctl.h | $(BUILD_DIR)
	$(ARM64_CC) $(CFLAGS) -I../hisi02a2 -I../../platctl/include -static -o $@ test_hisi02a2.c

$(HISI0173_ARM64_BIN): test_hisi0173.c test_framework.h ../hisi0173/hisi0173_logic.h | $(BUILD_DIR)
	$(ARM64_CC) $(CFLAGS) -I../hisi0173 -static -o $@ test_hisi0173.c

$(HISI0351_ARM64_BIN): test_hisi0351.c test_framework.h ../hisi0351/hisi0351_proto.h ../../platctl/include/plat_scmi_ioctl.h | $(BUILD_DIR)
	$(ARM64_CC) $(CFLAGS) -I../hisi0351 -I../../platctl/include -static -o $@ test_hisi0351.c

$(HISI0343_ARM64_BIN): test_hisi0343.c test_framework.h ../hisi0343/hisi0343_logic.h ../../platctl/include/plat_sfc_ioctl.h | $(BUILD_DIR)
	$(ARM64_CC) $(CFLAGS) -I../hisi0343 -I../../platctl/include -static -o $@ test_hisi0343.c

test-arm64: $(HISI0181_ARM64_BIN) $(HISI02A2_ARM64_BIN) $(HISI0173_ARM64_BIN) $(HISI0351_ARM64_BIN) $(HISI0343_ARM64_BIN)
	$(QEMU_ARM64) ./$(HISI0181_ARM64_BIN)
	$(QEMU_ARM64) ./$(HISI02A2_ARM64_BIN)
	$(QEMU_ARM64) ./$(HISI0173_ARM64_BIN)
	$(QEMU_ARM64) ./$(HISI0351_ARM64_BIN)
	$(QEMU_ARM64) ./$(HISI0343_ARM64_BIN)

clean:
	rm -rf $(BUILD_DIR)
