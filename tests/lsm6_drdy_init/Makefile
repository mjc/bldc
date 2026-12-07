TARGET = test
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -I. -I$(TOP) -I$(TOP)/imu
LDFLAGS = -fsanitize=address,undefined

SOURCES = main.c ../../imu/lsm6ds3.c ../../imu/lsm6dsv32x.c ../../imu/imu_thread.c
OBJECTS = $(notdir $(SOURCES:.c=.o))
DEPS = $(OBJECTS:.o=.d)

.PHONY: default all clean run

default: $(TARGET)
all: default

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: ../../imu/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

clean:
	rm -f $(OBJECTS) $(DEPS) $(TARGET)

run: $(TARGET)
	./$(TARGET)

-include $(DEPS)
