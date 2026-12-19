TARGET_CAN_ON = test_wdt_can_on
TARGET_CAN_OFF = test_wdt_can_off
CC ?= cc
TOP = ../..
BASE_CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fno-omit-frame-pointer -Istubs -I$(TOP)
CFLAGS ?= $(BASE_CFLAGS)
LDFLAGS ?= -lm

DEPS = $(TARGET_CAN_ON).d $(TARGET_CAN_OFF).d

.PHONY: default all clean run check sanitize

default: $(TARGET_CAN_ON) $(TARGET_CAN_OFF)
all: default

$(TARGET_CAN_ON): main.c Makefile
	$(CC) $(CFLAGS) -DCAN_ENABLE=1 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

$(TARGET_CAN_OFF): main.c Makefile
	$(CC) $(CFLAGS) -DCAN_ENABLE=0 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

run: $(TARGET_CAN_ON) $(TARGET_CAN_OFF)
	./$(TARGET_CAN_ON)
	./$(TARGET_CAN_OFF)

check: run

sanitize: clean
	$(MAKE) CFLAGS="$(BASE_CFLAGS) -fsanitize=address,undefined" LDFLAGS="-fsanitize=address,undefined -lm" run

clean:
	rm -rf $(TARGET_CAN_ON) $(TARGET_CAN_OFF) *.d *.dSYM

-include $(DEPS)
