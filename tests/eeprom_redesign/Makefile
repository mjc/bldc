TARGET = test_eeprom_redesign
TARGET_CONF = test_conf_general
CC = gcc
TOP = ../..
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -fno-omit-frame-pointer -Istubs -I$(TOP)/driver
CONF_CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -pthread -fsanitize=address,undefined -fno-omit-frame-pointer \
	-ffunction-sections -fdata-sections -DNO_STM32 -D_GNU_SOURCE \
	-DHW_HEADER=\"hw_test.h\" -DHW_SOURCE=\"hw_test.c\" \
	-Iconf_stubs -I$(TOP) -I$(TOP)/driver -I$(TOP)/motor -I$(TOP)/util \
	-I$(TOP)/comm -I$(TOP)/encoder -I$(TOP)/applications -I$(TOP)/imu -I$(TOP)/lispBM
ifeq ($(shell uname -s),Darwin)
GC_LDFLAGS = -Wl,-dead_strip
else
GC_LDFLAGS = -Wl,--gc-sections
endif

LDFLAGS = -fsanitize=address,undefined
CONF_LDFLAGS = -pthread -fsanitize=address,undefined $(GC_LDFLAGS) -lm

CONF_SRCS = test_conf_general.c $(TOP)/conf_general.c $(TOP)/driver/eeprom.c
CONF_OBJS = $(notdir $(CONF_SRCS:.c=.o))
CONF_DEPS = $(CONF_OBJS:.o=.d)

.PHONY: default all clean run

default: $(TARGET) $(TARGET_CONF)
all: default

$(TARGET): main.c
	$(CC) $(CFLAGS) -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

test_conf_general.o: test_conf_general.c
	$(CC) $(CONF_CFLAGS) -MMD -MP -MF $@.d -c $< -o $@

conf_general.o: $(TOP)/conf_general.c
	$(CC) $(CONF_CFLAGS) -MMD -MP -MF $@.d -c $< -o $@

eeprom.o: $(TOP)/driver/eeprom.c
	$(CC) $(CONF_CFLAGS) -MMD -MP -MF $@.d -c $< -o $@

$(TARGET_CONF): $(CONF_OBJS)
	$(CC) $(CONF_OBJS) $(CONF_LDFLAGS) -o $@

run: $(TARGET) $(TARGET_CONF)
	./$(TARGET)
	./$(TARGET_CONF)

clean:
	rm -rf $(TARGET) $(TARGET_CONF) $(CONF_OBJS) *.d *.dSYM

-include $(TARGET).d $(CONF_DEPS)
