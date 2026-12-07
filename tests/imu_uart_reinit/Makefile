TARGET = test
LIBS = -lm
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined
CFLAGS += -MMD -MP
CFLAGS += -DNO_STM32 -DHW_SOURCE=\"hw_stub.c\" -DHW_HEADER=\"hw_stub.h\"
CFLAGS += -I. -I$(TOP) -I$(TOP)/applications -I$(TOP)/comm -I$(TOP)/util
CFLAGS += -I$(TOP)/imu -I$(TOP)/motor -I$(TOP)/driver -I$(TOP)/driver/nrf -I$(TOP)/hwconf
CFLAGS += -include test_stubs.h
LDFLAGS = -fsanitize=address,undefined

BUILD_DIR = .build
SOURCES = \
	main.c \
	$(TOP)/applications/app.c \
	$(TOP)/applications/app_uartcomm.c \
	$(TOP)/comm/packet.c \
	$(TOP)/util/crc.c

OBJECTS = $(patsubst %.c,$(BUILD_DIR)/%.o,$(notdir $(SOURCES)))
DEPS = $(OBJECTS:.o=.d)

VPATH = .:$(TOP)/applications:$(TOP)/comm:$(TOP)/util

.PHONY: default all clean run

default: $(TARGET)
all: default

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) $(LIBS) -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -rf $(BUILD_DIR) $(TARGET)

-include $(DEPS)
