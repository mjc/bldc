TARGET = test
CC ?= gcc
CFLAGS = -O2 -g -Wall -Wextra -Werror -Wno-unknown-pragmas -std=gnu99 -DNO_STM32 -DUSE_LISPBM -include stubs/conf_general.h -include stubs/timeout.h -Istubs -I../.. -I../../util
SOURCES = main.c ../../flash_helper.c ../../util/crc.c
OBJECTS = $(notdir $(SOURCES:.c=.o))

.PHONY: default all clean run

default: $(TARGET)
all: default

main.o: main.c stubs/*.h ../../flash_helper.h ../../util/crc.h
	$(CC) $(CFLAGS) -c main.c -o $@

flash_helper.o: ../../flash_helper.c ../../flash_helper.h ../../util/crc.h stubs/*.h
	$(CC) $(CFLAGS) -Wno-int-to-pointer-cast -c ../../flash_helper.c -o $@

crc.o: ../../util/crc.c ../../util/crc.h
	$(CC) $(CFLAGS) -c ../../util/crc.c -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(CFLAGS) $(OBJECTS) -o $@

clean:
	rm -f $(TARGET) $(OBJECTS)

run: $(TARGET)
	./$(TARGET)
