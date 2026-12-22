TARGET = test_eeprom_bulk
TARGET_DUAL = test_eeprom_bulk_dual
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -pthread -fsanitize=address,undefined
CFLAGS += -MMD -MP -ffunction-sections -fdata-sections -DNO_STM32 -D_GNU_SOURCE
CFLAGS += -DHW_HEADER=\"hw_test.h\" -DHW_SOURCE=\"hw_test.c\"
CFLAGS += -I. -I$(TOP) -I$(TOP)/driver -I$(TOP)/motor -I$(TOP)/util
CFLAGS += -I$(TOP)/comm -I$(TOP)/encoder -I$(TOP)/applications
CFLAGS += -I$(TOP)/imu -I$(TOP)/lispBM -I$(TOP)/lispBM/c_libs

ifeq ($(shell uname -s),Darwin)
GC_LDFLAGS = -Wl,-dead_strip
else
GC_LDFLAGS = -Wl,--gc-sections
endif

LDFLAGS = -pthread -fsanitize=address,undefined $(GC_LDFLAGS)
LIBS = -lm

SRCS = main.c test_c_if_abi.c $(TOP)/conf_general.c
OBJS = $(notdir $(SRCS:.c=.o))
DEPS = $(OBJS:.o=.d)

.PHONY: default all clean run

default: $(TARGET) $(TARGET_DUAL)
all: default

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/%.c
	$(CC) $(CFLAGS) -c $< -o $@

%_dual.o: %.c
	$(CC) $(CFLAGS) -DHW_HAS_DUAL_MOTORS -c $< -o $@

%_dual.o: $(TOP)/%.c
	$(CC) $(CFLAGS) -DHW_HAS_DUAL_MOTORS -c $< -o $@

DUAL_OBJS = $(OBJS:.o=_dual.o)
DUAL_DEPS = $(DUAL_OBJS:.o=.d)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) $(LIBS) -o $@

$(TARGET_DUAL): $(DUAL_OBJS)
	$(CC) $(DUAL_OBJS) $(LDFLAGS) $(LIBS) -o $@

run: $(TARGET) $(TARGET_DUAL)
	./$(TARGET)
	./$(TARGET_DUAL)

clean:
	rm -rf $(OBJS) $(DEPS) $(DUAL_OBJS) $(DUAL_DEPS) $(TARGET) $(TARGET_DUAL) $(TARGET).dSYM $(TARGET_DUAL).dSYM

-include $(DEPS) $(DUAL_DEPS)
