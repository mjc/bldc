TARGET = test
CC = gcc
TOP = ../..

CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -MMD -MP
CFLAGS += -I. -I$(TOP) -I$(TOP)/imu -I$(TOP)/imu/BMI160_driver -I$(TOP)/imu/Fusion -I$(TOP)/driver -I$(TOP)/util
LDFLAGS = -fsanitize=address,undefined -Wl,--wrap=biquad_config -Wl,--wrap=biquad_process
LIBS = -lm -lpthread

SOURCES = \
	main.c \
	stubs.c \
	$(TOP)/imu/imu.c \
	$(TOP)/imu/imu_thread.c \
	$(TOP)/imu/transport_i2c_bb.c \
	$(TOP)/imu/transport_spi_bb.c \
	$(TOP)/imu/transport_spi_hw.c \
	$(TOP)/imu/ahrs.c \
	$(TOP)/imu/Fusion/FusionAhrs.c \
	$(TOP)/imu/Fusion/FusionBias.c \
	$(TOP)/imu/Fusion/FusionCompass.c \
	$(TOP)/util/digital_filter.c \
	$(TOP)/util/utils_math.c

OBJDIR = build
OBJECTS = $(patsubst %.c,$(OBJDIR)/%.o,$(notdir $(SOURCES)))
DEPS = $(OBJECTS:.o=.d)

VPATH = .:$(TOP)/imu:$(TOP)/imu/Fusion:$(TOP)/util

.PHONY: default all clean run

default: $(TARGET)
all: default

$(OBJDIR):
	mkdir -p $(OBJDIR)

$(OBJDIR)/%.o: %.c | $(OBJDIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) $(LIBS) -o $@

clean:
	rm -rf $(OBJDIR) $(TARGET)

run: $(TARGET)
	./$(TARGET)

-include $(DEPS)
