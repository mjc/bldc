#include "flash_helper.h"
#include "stm32f4xx_conf.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

int USBD1 = 0;
int HW_UART_DEV = 0;
FLASH_TypeDef stub_flash = {0};
PWR_TypeDef stub_pwr = {0};
SCB_TypeDef stub_scb = {0};
NVIC_TypeDef stub_nvic = {{0}, {0}};

static bool g_flash_locked = true;
static size_t g_unlock_count = 0;
static int g_sys_lock_depth = 0;
static bool g_motor_release_ok = true;
static uint32_t g_erased_sectors[16];
static size_t g_erased_count = 0;

static void reset_stubs(void) {
	g_flash_locked = true;
	g_unlock_count = 0;
	g_sys_lock_depth = 0;
	g_motor_release_ok = true;
	g_erased_count = 0;
}

void FLASH_Unlock(void) {
	assert(g_sys_lock_depth > 0);
	g_flash_locked = false;
	g_unlock_count++;
}
void FLASH_Lock(void) {
	assert(g_sys_lock_depth > 0);
	g_flash_locked = true;
}
void FLASH_ClearFlag(uint32_t flags) { (void)flags; }

FLASH_Status FLASH_EraseSector(uint32_t sector, uint8_t voltage_range) {
	(void)voltage_range;
	assert(!g_flash_locked);
	if (g_erased_count < (sizeof(g_erased_sectors) / sizeof(g_erased_sectors[0]))) {
		g_erased_sectors[g_erased_count++] = sector;
	}
	return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramByte(uint32_t address, uint8_t data) {
	(void)address;
	(void)data;
	return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramWord(uint32_t address, uint32_t data) {
	(void)address;
	(void)data;
	return FLASH_COMPLETE;
}

void mc_interface_ignore_input_both(int time_ms) { (void)time_ms; }
void mc_interface_release_motor_override_both(void) {}
void mc_interface_release_motor_override(void) {}
bool mc_interface_wait_for_motor_release_both(float timeout) {
	(void)timeout;
	return g_motor_release_ok;
}
void timeout_configure_IWDT_slowest(void) {}
void timeout_configure_IWDT(void) {}
void utils_sys_lock_cnt(void) { g_sys_lock_depth++; }
void utils_sys_unlock_cnt(void) { g_sys_lock_depth--; }
uint32_t crc32(uint32_t *buf, uint32_t len) { (void)buf; (void)len; return 0U; }
void crc32_reset(void) {}

int main(void) {
	// Zero size erases no sectors
	reset_stubs();
	assert(flash_helper_erase_new_app(0U) == FLASH_COMPLETE);
	assert(g_flash_locked);
	assert(g_erased_count == 0);

	// Single sector erase (fits 6-byte staged header + payload in Sector 8)
	reset_stubs();
	assert(flash_helper_erase_new_app(128U * 1024U - 6U) == FLASH_COMPLETE);
	assert(g_flash_locked);
	assert(g_erased_count == 1 && g_erased_sectors[0] == FLASH_Sector_8);

	// Uncompressed payload whose 6-byte staged header crosses into Sector 9
	reset_stubs();
	assert(flash_helper_erase_new_app(128U * 1024U - 5U) == FLASH_COMPLETE);
	assert(g_flash_locked);
	assert(g_erased_count == 2);
	assert(g_erased_sectors[0] == FLASH_Sector_8 && g_erased_sectors[1] == FLASH_Sector_9);

	// Two sectors erase
	reset_stubs();
	assert(flash_helper_erase_new_app(128U * 1024U) == FLASH_COMPLETE);
	assert(g_flash_locked);
	assert(g_erased_count == 2);
	assert(g_erased_sectors[0] == FLASH_Sector_8 && g_erased_sectors[1] == FLASH_Sector_9);

	// Uncompressed firmware size > 384 KiB (e.g. 524,280 B) erases all 3 staging sectors
	reset_stubs();
	assert(flash_helper_erase_new_app(524280U) == FLASH_COMPLETE);
	assert(g_flash_locked);
	assert(g_erased_count == 3);
	assert(g_erased_sectors[0] == FLASH_Sector_8);
	assert(g_erased_sectors[1] == FLASH_Sector_9);
	assert(g_erased_sectors[2] == FLASH_Sector_10);

	// uint32_t wraparound value clamps to 384 KiB and erases all 3 sectors instead of wrapping
	reset_stubs();
	assert(flash_helper_erase_new_app(0xFFFFFFFFU) == FLASH_COMPLETE);
	assert(g_flash_locked);
	assert(g_erased_count == 3);
	assert(g_erased_sectors[0] == FLASH_Sector_8);
	assert(g_erased_sectors[1] == FLASH_Sector_9);
	assert(g_erased_sectors[2] == FLASH_Sector_10);

	// Motor-release timeout returns 100 without unlocking flash
	reset_stubs();
	g_motor_release_ok = false;
	assert(flash_helper_erase_new_app(65536U) == 100);
	assert(g_flash_locked);
	assert(g_unlock_count == 0);
	assert(g_erased_count == 0);

	printf("erase_new_app_bounds: all tests passed\n");
	return 0;
}
