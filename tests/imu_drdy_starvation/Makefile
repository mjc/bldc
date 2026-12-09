CC = gcc
TOP = ../..
SANITIZE ?= 0
TARGET = test$(if $(filter 1,$(SANITIZE)),_san,)
SAN = $(if $(filter 1,$(SANITIZE)),-fsanitize=address -fsanitize=undefined -fno-omit-frame-pointer,)
CFLAGS = -O2 -g -Wall -Wextra -Werror -Wno-pointer-to-int-cast -std=gnu99 -MMD -MP $(SAN) -I. -I$(TOP) -I$(TOP)/driver -I$(TOP)/imu -I$(TOP)/util
SOURCES = main.c $(TOP)/imu/drdy.c $(TOP)/imu/imu_thread.c
OBJS = $(addprefix $(TARGET).obj/,$(notdir $(SOURCES:.c=.o)))
DEPS = $(OBJS:.o=.d)

.PHONY: default all clean run
default: $(TARGET)
all: default

$(TARGET): $(SOURCES) ch.h hal.h stm32f4xx_conf.h timer.h commands.h terminal.h
	$(CC) $(CFLAGS) -MF $(TARGET).d $(SOURCES) $(SAN) -lm -pthread -o $@

-include $(TARGET).d

clean:
	rm -f test test_san *.o *.d
	rm -rf test.obj test_san.obj
run: $(TARGET)
	./$(TARGET)
