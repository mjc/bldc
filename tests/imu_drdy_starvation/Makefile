TARGET = test
CC = gcc
TOP = ../..
SANITIZE ?= 0
SAN = $(if $(filter 1,$(SANITIZE)),-fsanitize=address -fsanitize=undefined -fno-omit-frame-pointer,)
CFLAGS = -O2 -g -Wall -Wextra -Werror -Wno-pointer-to-int-cast -std=gnu99 $(SAN) -I. -I$(TOP) -I$(TOP)/driver -I$(TOP)/imu -I$(TOP)/util
SOURCES = main.c $(TOP)/imu/drdy.c $(TOP)/imu/imu_thread.c

.PHONY: default all clean run
default: $(TARGET)
all: default
$(TARGET): $(SOURCES) ch.h hal.h stm32f4xx_conf.h timer.h commands.h terminal.h
	$(CC) $(CFLAGS) $(SOURCES) $(SAN) -lm -pthread -o $@
clean:
	rm -f $(TARGET) *.o
run: $(TARGET)
	./$(TARGET)
