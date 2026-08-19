# Build and run the embedded C unit tests, or build the shared library
# used by the Python<->C equivalence tests.
#
#   make test     - build + run all C unit tests
#   make shared   - build build/librjc.so for tests/python/test_equivalence.py
#   make clean

CC      ?= cc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -pedantic -O2
INC      = -Iinclude
SRC      = src/rjc_pid.c src/rjc_fsm.c src/rjc_fault_monitor.c
TESTDIR  = ../tests/c
BUILD    = build

TESTS = $(BUILD)/test_pid $(BUILD)/test_fsm $(BUILD)/test_fault_monitor

.PHONY: test shared clean

test: $(TESTS)
	$(BUILD)/test_pid
	$(BUILD)/test_fsm
	$(BUILD)/test_fault_monitor

$(BUILD)/test_%: $(TESTDIR)/test_%.c $(SRC) | $(BUILD)
	$(CC) $(CFLAGS) $(INC) -I$(TESTDIR) $(TESTDIR)/test_$*.c $(SRC) -o $@ -lm

shared: | $(BUILD)
	$(CC) $(CFLAGS) $(INC) -shared -fPIC $(SRC) -o $(BUILD)/librjc.so -lm

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD)
