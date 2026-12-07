TARGET = test
CC = gcc
TOP = ../..
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -pthread -I. -I$(TOP)/imu -I$(TOP)/util
LDFLAGS = -fsanitize=address,undefined -pthread -lm

SOURCES = main.c $(TOP)/imu/imu_thread.c
OBJECTS = $(notdir $(SOURCES:.c=.o))
DEPS = $(OBJECTS:.o=.d)

.PHONY: default all clean run

default: $(TARGET)
all: default

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/imu/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

-include $(DEPS)

clean:
	rm -f $(OBJECTS) $(DEPS) $(TARGET)

run: $(TARGET)
	./$(TARGET)
