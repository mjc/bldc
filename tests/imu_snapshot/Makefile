TARGET = test
CC = gcc
TOP = ../..
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -pthread -Istubs -I$(TOP) -I$(TOP)/imu -I$(TOP)/imu/BMI160_driver -I$(TOP)/imu/Fusion -I$(TOP)/util
LDFLAGS = -fsanitize=address,undefined -pthread -lm

SRCS = main.c \
	stubs/stubs.c \
	$(TOP)/imu/imu.c \
	$(TOP)/imu/ahrs.c \
	$(TOP)/imu/Fusion/FusionAhrs.c \
	$(TOP)/util/digital_filter.c \
	$(TOP)/util/utils_math.c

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

build/imu.o: $(TOP)/imu/imu.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/ahrs.o: $(TOP)/imu/ahrs.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/FusionAhrs.o: $(TOP)/imu/Fusion/FusionAhrs.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/digital_filter.o: $(TOP)/util/digital_filter.c | build
	$(CC) $(CFLAGS) -c $< -o $@

build/utils_math.o: $(TOP)/util/utils_math.c | build
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -rf build $(TARGET)

-include $(DEPS)
