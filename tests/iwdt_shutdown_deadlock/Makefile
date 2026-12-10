TARGET = test
CC = gcc
TOP = ../..
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -DNO_STM32
CFLAGS += -DHW_SOURCE=\"hw_stub.c\" -DHW_HEADER=\"hw_stub.h\" -DCAN_ENABLE=0
CFLAGS += -I. -I$(TOP) -I$(TOP)/hwconf -I$(TOP)/util -I$(TOP)/motor -I$(TOP)/applications
LDFLAGS = -lm

SOURCES = main.c $(TOP)/timeout.c $(TOP)/hwconf/shutdown.c $(TOP)/util/utils_sys.c $(TOP)/flash_helper.c
HEADERS = ch.h hal.h stm32f4xx_conf.h mc_interface.h app.h hw.h crc.h buffer.h lispif.h utils.h

.PHONY: default all clean run

default: $(TARGET)
all: default

$(TARGET): $(SOURCES) $(HEADERS)
	$(CC) $(CFLAGS) $(SOURCES) $(LDFLAGS) -o $@

clean:
	rm -rf $(TARGET) $(TARGET).dSYM

run: $(TARGET)
	./$(TARGET)
