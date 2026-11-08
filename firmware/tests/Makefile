# Host unit tests for the portable safety core. Linux/WSL: `make -C firmware/tests run`
CC ?= gcc
BUILD ?= build
CFLAGS ?= -std=c99 -O1 -g -Wall -Wextra -Wpedantic -Wshadow -Werror
SAN ?= -fsanitize=address,undefined -fno-omit-frame-pointer
SRC := $(wildcard ../core/src/*.c) test_core.c

$(BUILD)/test_core: $(SRC) $(wildcard ../core/include/*.h) sim.h
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -I../core/include -I. $(SRC) -lm -o $@

run: $(BUILD)/test_core
	$(BUILD)/test_core

clean:
	rm -rf $(BUILD)

.PHONY: run clean
