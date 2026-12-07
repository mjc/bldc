TARGET = test
CC ?= gcc
CFLAGS = -O2 -g -Wall -Wextra -Werror -std=gnu11 -fsanitize=address,undefined -I. -I../.. -I../../util -I../../comm
LDFLAGS = -fsanitize=address,undefined -pthread

SOURCES = main.c ../../util/mempools.c

.PHONY: default all clean run

default: $(TARGET)
all: default

$(TARGET): $(SOURCES) ../../util/mempools.h ch.h
	$(CC) $(CFLAGS) $(SOURCES) $(LDFLAGS) -o $@

clean:
	rm -f $(TARGET)

run: $(TARGET)
	./$(TARGET)
