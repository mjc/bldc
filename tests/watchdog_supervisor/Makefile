TARGET_CAN_ON = test_wdt_can_on
TARGET_CAN_OFF = test_wdt_can_off
TARGET_CONCURRENCY = test_wdt_concurrency
TARGET_CONCURRENCY_TSAN = test_wdt_concurrency_tsan
TARGET_SHUTDOWN = test_wdt_shutdown
CC = gcc
TOP = ../..
BASE_CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fno-omit-frame-pointer -Istubs -I$(TOP)
CFLAGS = $(BASE_CFLAGS) -fsanitize=address,undefined
LDFLAGS = -fsanitize=address,undefined -lm
TSAN_CFLAGS = $(BASE_CFLAGS) -fsanitize=thread
TSAN_LDFLAGS = -fsanitize=thread -lm

DEPS = $(TARGET_CAN_ON).d $(TARGET_CAN_OFF).d $(TARGET_CONCURRENCY).d $(TARGET_CONCURRENCY_TSAN).d $(TARGET_SHUTDOWN).d

.PHONY: default all clean run run-tsan

default: $(TARGET_CAN_ON) $(TARGET_CAN_OFF) $(TARGET_CONCURRENCY) $(TARGET_CONCURRENCY_TSAN) $(TARGET_SHUTDOWN)
all: default

$(TARGET_CAN_ON): main.c Makefile
	$(CC) $(CFLAGS) -DCAN_ENABLE=1 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

$(TARGET_CAN_OFF): main.c Makefile
	$(CC) $(CFLAGS) -DCAN_ENABLE=0 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

$(TARGET_CONCURRENCY): test_concurrency.c Makefile
	$(CC) $(CFLAGS) -pthread -DCAN_ENABLE=1 -DWDT_TEST_USE_PTHREAD_MUTEX -MMD -MP -MF $@.d $< $(LDFLAGS) -pthread -o $@

$(TARGET_CONCURRENCY_TSAN): test_concurrency.c Makefile
	$(CC) $(TSAN_CFLAGS) -pthread -DCAN_ENABLE=1 -DWDT_TEST_USE_PTHREAD_MUTEX -MMD -MP -MF $@.d $< $(TSAN_LDFLAGS) -pthread -o $@

$(TARGET_SHUTDOWN): test_shutdown.c Makefile
	$(CC) $(subst -Istubs,-Ishutdown_stubs -Istubs,$(CFLAGS)) -DCAN_ENABLE=0 -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

run: $(TARGET_CAN_ON) $(TARGET_CAN_OFF) $(TARGET_CONCURRENCY) $(TARGET_SHUTDOWN)
	./$(TARGET_CAN_ON)
	./$(TARGET_CAN_OFF)
	./$(TARGET_CONCURRENCY)
	./$(TARGET_SHUTDOWN)

run-tsan: $(TARGET_CONCURRENCY_TSAN)
	./$(TARGET_CONCURRENCY_TSAN)

clean:
	rm -f $(TARGET_CAN_ON) $(TARGET_CAN_OFF) $(TARGET_CONCURRENCY) $(TARGET_CONCURRENCY_TSAN) $(TARGET_SHUTDOWN) *.d

-include $(DEPS)
