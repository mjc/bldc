TARGET = test_eeprom_redesign
CC = gcc
TOP = ../..
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu99 -fsanitize=address,undefined -fno-omit-frame-pointer -Istubs -I$(TOP)/driver
LDFLAGS = -fsanitize=address,undefined

.PHONY: default all clean run

default: $(TARGET)
all: default

$(TARGET): main.c
	$(CC) $(CFLAGS) -MMD -MP -MF $@.d $< $(LDFLAGS) -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET) *.d

-include $(TARGET).d
