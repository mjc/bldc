TARGET = test
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -I. -I$(TOP)/imu -I$(TOP)/ChibiOS_3.0.5/os/hal/include -I$(TOP)/ChibiOS_3.0.5/os/hal/ports/STM32/LLD/SPIv1
LDFLAGS = -fsanitize=address,undefined -lpthread

SRCS = main.c \
	$(TOP)/imu/transport_spi_hw.c \
	$(TOP)/ChibiOS_3.0.5/os/hal/ports/STM32/LLD/SPIv1/spi_lld.c \
	$(TOP)/ChibiOS_3.0.5/os/hal/src/spi.c

OBJS = $(notdir $(SRCS:.c=.o))
DEPS = $(OBJS:.o=.d)

.PHONY: default all clean run

default: $(TARGET)
all: default

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/imu/%.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/ChibiOS_3.0.5/os/hal/ports/STM32/LLD/SPIv1/%.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/ChibiOS_3.0.5/os/hal/src/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

clean:
	rm -f $(OBJS) $(DEPS) $(TARGET)

run: $(TARGET)
	./$(TARGET)

-include $(DEPS)
