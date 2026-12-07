TARGET = test
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -fsanitize=address,undefined -pthread -std=gnu11
CFLAGS += -I. -I$(TOP) -I$(TOP)/lispBM -I$(TOP)/lispBM/c_libs -I$(TOP)/lispBM/lispBM/include
CFLAGS += -I$(TOP)/hwconf -I$(TOP)/comm -I$(TOP)/motor -I$(TOP)/util -I$(TOP)/applications -I$(TOP)/imu -I$(TOP)/encoder -I$(TOP)/driver

.PHONY: default all clean run

default: $(TARGET)
all: default

$(TARGET): main.c ch.h hal.h $(TOP)/lispBM/lispif_c_lib.c $(TOP)/lispBM/lispif.h
	$(CC) $(CFLAGS) main.c -o $@

clean:
	rm -f $(TARGET)

run: $(TARGET)
	./$(TARGET)
