CC = gcc
TOP = ../..

SANITIZE ?= asan
TARGET = test-$(SANITIZE)
ifeq ($(SANITIZE),tsan)
SAN_FLAGS = -fsanitize=thread
else ifeq ($(SANITIZE),none)
SAN_FLAGS =
else
SAN_FLAGS = -fsanitize=address,undefined -fno-omit-frame-pointer
endif

CFLAGS = -O2 -g -Wall -Wextra -Werror $(SAN_FLAGS) -pthread -std=gnu11 -MMD -MP
CFLAGS += -I. -I$(TOP) -I$(TOP)/lispBM -I$(TOP)/lispBM/c_libs -I$(TOP)/lispBM/lispBM/include
CFLAGS += -I$(TOP)/hwconf -I$(TOP)/comm -I$(TOP)/motor -I$(TOP)/util -I$(TOP)/applications -I$(TOP)/imu -I$(TOP)/encoder -I$(TOP)/driver

.PHONY: default all clean run tsan

default: $(TARGET)
all: default

$(TARGET): main.c ch.h hal.h $(TOP)/lispBM/lispif_c_lib.c $(TOP)/lispBM/lispif.h
	$(CC) $(CFLAGS) main.c -o $@

-include $(TARGET).d

clean:
	rm -f test test-asan test-tsan test-none *.o *.d

run: $(TARGET)
	./$(TARGET)

tsan:
	$(MAKE) SANITIZE=tsan run
