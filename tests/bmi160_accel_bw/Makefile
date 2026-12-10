TARGET = test
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP \
	-I. -I$(TOP) -I$(TOP)/driver -I$(TOP)/imu -I$(TOP)/imu/BMI160_driver
LDFLAGS = -fsanitize=address,undefined

SOURCES = main.c $(TOP)/imu/bmi160_wrapper.c $(TOP)/imu/BMI160_driver/bmi160.c
OBJECTS = $(notdir $(SOURCES:.c=.o))
DEPS = $(OBJECTS:.o=.d)

.PHONY: default all clean run

default: $(TARGET)
all: default

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/imu/%.c
	$(CC) $(CFLAGS) -c $< -o $@

%.o: $(TOP)/imu/BMI160_driver/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

clean:
	rm -f $(OBJECTS) $(DEPS) $(TARGET)

run: $(TARGET)
	./$(TARGET)

-include $(DEPS)
