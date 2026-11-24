# Host unit tests for the portable safety core. Linux/WSL: `make -C firmware/tests run`
# Two builds of the same sources (docs/firmware-design.md 13):
#   test_core     ORC_PHASE=2  arm + shears (tests written before the 2026-11-19 scope change)
#   test_core_p1  ORC_PHASE=1  side weeder, transport, patrol (SF-15)
CC ?= gcc
BUILD ?= build
CFLAGS ?= -std=c99 -O1 -g -Wall -Wextra -Wpedantic -Wshadow -Werror
SAN ?= -fsanitize=address,undefined -fno-omit-frame-pointer
SRC := $(wildcard ../core/src/*.c) test_core.c
DEPS := $(SRC) $(wildcard ../core/include/*.h) sim.h

$(BUILD)/test_core: $(DEPS)
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -DORC_PHASE=2 -I../core/include -I. $(SRC) -lm -o $@

$(BUILD)/test_core_p1: $(DEPS)
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -DORC_PHASE=1 -I../core/include -I. $(SRC) -lm -o $@

run: $(BUILD)/test_core $(BUILD)/test_core_p1
	$(BUILD)/test_core
	$(BUILD)/test_core_p1

clean:
	rm -rf $(BUILD)

.PHONY: run clean
