TARGET = test
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -I. -I$(TOP)/imu -I$(TOP)/driver
LDFLAGS = -fsanitize=address,undefined

SOURCES = main.c \
	$(TOP)/imu/transport_spi_bb.c \
	$(TOP)/imu/transport_spi_hw.c \
	$(TOP)/imu/transport_i2c_bb.c \
	$(TOP)/driver/spi_bb.c \
	$(TOP)/driver/i2c_bb.c

OBJECTS = $(notdir $(SOURCES:.c=.o))
DEPS = $(OBJECTS:.o=.d)

.PHONY: default all clean run

default: $(TARGET)
all: default

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/imu/%.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/driver/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(LDFLAGS) $(OBJECTS) -o $@

-include $(DEPS)

clean:
	rm -f $(OBJECTS) $(DEPS) $(TARGET)

run: $(TARGET)
	./$(TARGET)
