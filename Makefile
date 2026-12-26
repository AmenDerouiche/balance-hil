# Tests that run without the board (on the PC and in GitHub CI).
#
#   make test        run all PC tests
#   make arm-check   compile the shared firmware code for the Cortex-M4
#   make clean

FW_INC := firmware/hil_controller/Core/Inc
FW_SRC := firmware/hil_controller/Core/Src
BUILD  := build

CC     ?= gcc
CFLAGS := -std=gnu11 -Wall -Wextra -Werror -I$(FW_INC)

ARM_CC     := arm-none-eabi-gcc
ARM_CFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
              -std=gnu11 -O2 -Wall -Wextra -Wdouble-promotion -Werror -I$(FW_INC)

.PHONY: test test-c test-py arm-check clean

test: test-c test-py

test-c: $(BUILD)/test_pid $(BUILD)/test_protocol
	$(BUILD)/test_pid
	$(BUILD)/test_protocol

test-py:
	python3 tests/test_protocol.py

$(BUILD)/test_pid: tests/test_pid.c $(FW_SRC)/pid.c $(FW_INC)/pid.h | $(BUILD)
	$(CC) $(CFLAGS) tests/test_pid.c $(FW_SRC)/pid.c -lm -o $@

$(BUILD)/test_protocol: tests/test_protocol.c $(FW_SRC)/protocol.c $(FW_INC)/protocol.h | $(BUILD)
	$(CC) $(CFLAGS) tests/test_protocol.c $(FW_SRC)/protocol.c -lm -o $@

# pid.c and protocol.c run on the STM32: make sure they build there with no warnings
arm-check: | $(BUILD)
	$(ARM_CC) $(ARM_CFLAGS) -c $(FW_SRC)/pid.c -o $(BUILD)/pid.o
	$(ARM_CC) $(ARM_CFLAGS) -c $(FW_SRC)/protocol.c -o $(BUILD)/protocol.o

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD)
