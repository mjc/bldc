TARGET = test
CC = gcc
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -Istubs -I../../imu -I../..
LDFLAGS = -fsanitize=address,undefined

SRCS = main.c stubs/stubs.c ../../imu/drdy.c ../../irq_handlers.c
OBJS = $(addprefix build/,$(notdir $(SRCS:.c=.o)))
DEPS = $(OBJS:.o=.d)

.PHONY: default all clean run

default: $(TARGET)
all: default

build:
	mkdir -p build

build/main.o: main.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/stubs.o: stubs/stubs.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/drdy.o: ../../imu/drdy.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/irq_handlers.o: ../../irq_handlers.c | build
	$(CC) $(CFLAGS) -include stubs/encoder/encoder.h -c $< -o $@

$(TARGET): $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -rf build $(TARGET)

-include $(DEPS)
