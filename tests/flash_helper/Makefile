TARGET = test
CFLAGS ?= -O2 -g -Wall -Wextra -Werror -Wno-unknown-pragmas
ALL_CFLAGS = $(CFLAGS) -std=gnu99 -DNO_STM32 -DUSE_LISPBM -include stubs/conf_general.h -include stubs/timeout.h -Istubs -I../.. -I../../util
SOURCES = main.c ../../flash_helper.c ../../util/crc.c
OBJECTS = $(notdir $(SOURCES:.c=.o))

REF ?= master
REF_DIR = build_ref
UNAME_S := $(shell uname -s)

.PHONY: default all clean run report check-ref

default: $(TARGET)
all: default

main.o: main.c stubs/*.h ../../flash_helper.h ../../util/crc.h
	$(CC) $(ALL_CFLAGS) -c main.c -o $@

flash_helper.o: ../../flash_helper.c ../../flash_helper.h ../../util/crc.h stubs/*.h
	$(CC) $(ALL_CFLAGS) -Wno-int-to-pointer-cast -c ../../flash_helper.c -o $@

crc.o: ../../util/crc.c ../../util/crc.h
	$(CC) $(ALL_CFLAGS) -c ../../util/crc.c -o $@

$(TARGET): $(OBJECTS)
	$(CC) $(ALL_CFLAGS) $(OBJECTS) -o $@

clean:
	rm -rf $(TARGET) $(OBJECTS) $(REF_DIR)

run: $(TARGET)
	./$(TARGET)

report: $(TARGET)
	./$(TARGET) --report

# Run this exact test suite against any git ref's flash_helper.c (e.g. REF=master).
# On Linux, historical refs without FLASH_ADDR_TO_PTR run unmodified via mmap at 0x08000000.
# On macOS (where __PAGEZERO reserves < 4 GiB), a temporary copy routes hardcoded 0x080... reads via FLASH_ADDR_TO_PTR.
check-ref: main.c stubs/*.h ../../flash_helper.h ../../util/crc.c ../../util/crc.h ../../util/buffer.c ../../util/buffer.h
	@mkdir -p $(REF_DIR)
	@git -C ../.. show $(REF):flash_helper.c > $(REF_DIR)/flash_helper.c
	@REF_FLAGS=""; \
	EXTRA_SRCS="../../util/crc.c"; \
	if grep -q 'buffer\.h' $(REF_DIR)/flash_helper.c; then \
		EXTRA_SRCS="$$EXTRA_SRCS ../../util/buffer.c"; \
	fi; \
	if ! grep -q 'FLASH_ADDR_TO_PTR' $(REF_DIR)/flash_helper.c; then \
		if [ "$(UNAME_S)" = "Linux" ]; then \
			REF_FLAGS="-DUSE_MMAP_FLASH"; \
		else \
			python3 -c 'import pathlib, re; p=pathlib.Path("$(REF_DIR)/flash_helper.c"); s=p.read_text(); s=re.sub(r"\(uint8_t\*\)\(flash_addr\[code_sectors\[ind\]\]\)", "FLASH_ADDR_TO_PTR(flash_addr[code_sectors[ind]])", s); s=re.sub(r"\(uint8_t\*\)flash_addr\[code_sectors\[ind\]\]", "FLASH_ADDR_TO_PTR(flash_addr[code_sectors[ind]])", s); s=s.replace("(volatile uint32_t*)0x080E0000", "(volatile uint32_t*)FLASH_ADDR_TO_PTR(0x080E0000U)"); s=s.replace("APP_CRC_WAS_CALCULATED_FLAG_ADDRESS[0]", "(*(const uint32_t*)FLASH_ADDR_TO_PTR((uint32_t)(uintptr_t)APP_CRC_WAS_CALCULATED_FLAG_ADDRESS))"); s=s.replace("return *APP_CRC_ADDRESS;", "return *(const uint32_t*)FLASH_ADDR_TO_PTR((uint32_t)(uintptr_t)APP_CRC_ADDRESS);"); s=s.replace("(uint8_t*)(ADDR_FLASH_SECTOR_11 + address)", "FLASH_ADDR_TO_PTR(ADDR_FLASH_SECTOR_11 + address)"); p.write_text(s)'; \
		fi; \
	fi; \
	FH_EXTRA=""; \
	if ! grep -q 'CRCINFO_SECTION' $(REF_DIR)/flash_helper.c; then \
		FH_EXTRA="-D__attribute__(x)="; \
	fi; \
	$(CC) $(ALL_CFLAGS) $$REF_FLAGS -c main.c -o $(REF_DIR)/main.o && \
	$(CC) $(ALL_CFLAGS) $$REF_FLAGS -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -Wno-unused-variable -Wno-sign-compare $$FH_EXTRA -c $(REF_DIR)/flash_helper.c -o $(REF_DIR)/flash_helper.o && \
	$(CC) $(ALL_CFLAGS) -c ../../util/crc.c -o $(REF_DIR)/crc.o && \
	EXTRA_OBJS=""; \
	if grep -q 'buffer\.h' $(REF_DIR)/flash_helper.c; then \
		$(CC) $(ALL_CFLAGS) -c ../../util/buffer.c -o $(REF_DIR)/buffer.o && EXTRA_OBJS="$(REF_DIR)/buffer.o"; \
	fi && \
	$(CC) $(ALL_CFLAGS) $$REF_FLAGS $(REF_DIR)/main.o $(REF_DIR)/flash_helper.o $(REF_DIR)/crc.o $$EXTRA_OBJS -o $(REF_DIR)/test && \
	echo "=== Running tests/flash_helper against $(REF) ===" && \
	./$(REF_DIR)/test --report
