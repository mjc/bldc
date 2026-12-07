CC := gcc
CFLAGS := -O2 -g -Wall -Wextra -Werror -std=gnu99 -pthread \
	-fsanitize=address,undefined -fno-omit-frame-pointer \
	-ffunction-sections -fdata-sections \
	-Istubs -I../.. -I../../motor -I../../util -MMD -MP
LDFLAGS := -pthread -fsanitize=address,undefined -Wl,--gc-sections -lm

TARGETS := test_interlock_single test_interlock_dual
DEPS := $(TARGETS:=.d)

.PHONY: all run clean

all: $(TARGETS)

test_interlock_single: main.c
	$(CC) $(CFLAGS) -MF $@.d main.c -o $@ $(LDFLAGS)

test_interlock_dual: main.c
	$(CC) $(CFLAGS) -DHW_HAS_DUAL_MOTORS -MF $@.d main.c -o $@ $(LDFLAGS)

run: all
	./test_interlock_single
	./test_interlock_dual

clean:
	rm -f $(TARGETS) $(DEPS)

-include $(DEPS)
