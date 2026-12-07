TARGET_CAN_ON = test_wdt_can_on
TARGET_CAN_OFF = test_wdt_can_off
TARGET_CONCURRENCY = test_wdt_concurrency
CC = gcc
TOP = ../..
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -fno-omit-frame-pointer -Istubs -I$(TOP)
LDFLAGS = -fsanitize=address,undefined -lm

DEPS = $(TARGET_CAN_ON).d $(TARGET_CAN_OFF).d $(TARGET_CONCURRENCY).d

.PHONY: default all clean run

default: $(TARGET_CAN_ON) $(TARGET_CAN_OFF) $(TARGET_CONCURRENCY)
all: default

$(TARGET_CAN_ON): main.c
	$(CC) $(CFLAGS) -DCAN_ENABLE=1 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

$(TARGET_CAN_OFF): main.c
	$(CC) $(CFLAGS) -DCAN_ENABLE=0 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

$(TARGET_CONCURRENCY): test_concurrency.c
	$(CC) $(CFLAGS) -pthread -DCAN_ENABLE=1 -DWDT_TEST_USE_PTHREAD_MUTEX -MMD -MP -MF $@.d $< $(LDFLAGS) -pthread -o $@

run: $(TARGET_CAN_ON) $(TARGET_CAN_OFF) $(TARGET_CONCURRENCY)
	./$(TARGET_CAN_ON)
	./$(TARGET_CAN_OFF)
	./$(TARGET_CONCURRENCY)

clean:
	rm -f $(TARGET_CAN_ON) $(TARGET_CAN_OFF) $(TARGET_CONCURRENCY) *.d

-include $(DEPS)
