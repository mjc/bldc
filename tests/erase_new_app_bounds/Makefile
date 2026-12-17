TARGET = test
CC ?= gcc
CFLAGS = -O2 -g -Wall -Wextra -Werror -Wno-unknown-pragmas -std=gnu99 -DNO_STM32 -include stubs/conf_general.h -include stubs/timeout.h -Istubs -I../.. -I../../util
SOURCES = main.c ../../flash_helper.c ../../util/crc.c ../../util/buffer.c
OBJECTS = $(notdir $(SOURCES:.c=.o))

.PHONY: default all clean run

default: $(TARGET)
all: default

main.o: main.c stubs/*.h ../../flash_helper.h ../../util/crc.h ../../util/buffer.h
	$(CC) $(CFLAGS) -c main.c -o $@

flash_helper.o: ../../flash_helper.c ../../flash_helper.h stubs/*.h
	$(CC) $(CFLAGS) -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -D'__attribute__(x)=' -c ../../flash_helper.c -o $@

crc.o: ../../util/crc.c ../../util/crc.h
	$(CC) $(CFLAGS) -c ../../util/crc.c -o $@

buffer.o: ../../util/buffer.c ../../util/buffer.h
	$(CC) $(CFLAGS) -c ../../util/buffer.c -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) -o $@

clean:
	rm -f $(TARGET) $(OBJECTS)

run: $(TARGET)
	./$(TARGET)
