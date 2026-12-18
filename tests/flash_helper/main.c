#include "flash_helper.h"
#include "stm32f4xx_conf.h"
#include "crc.h"

#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SIM_UPPER_BASE   0x08080000U
#define SIM_UPPER_SIZE   (512U * 1024U)
#define SIM_SECTOR_SIZE  (128U * 1024U)
#define SIM_CRCINFO_BASE 0x0807FFF0U

int USBD1 = 0;
int HW_UART_DEV = 0;
FLASH_TypeDef stub_flash = { FLASH_ACR_ICEN | FLASH_ACR_DCEN };
PWR_TypeDef stub_pwr = { 0 };
SCB_TypeDef stub_scb = { 0 };
NVIC_TypeDef stub_nvic = { {0}, {0} };

static uint8_t g_upper_flash[SIM_UPPER_SIZE];
static uint32_t g_crcinfo_flash[4];

static bool g_flash_locked = true;
static int g_sys_lock_depth = 0;
static bool g_motor_release_ok = true;
static FLASH_Status g_erase_status = FLASH_COMPLETE;
static FLASH_Status g_prog_byte_status = FLASH_COMPLETE;
static FLASH_Status g_prog_word_status = FLASH_COMPLETE;
static int g_prog_fail_after = -1;

static uint32_t g_erased_sectors[16];
static size_t g_erased_count = 0;
static size_t g_prog_byte_calls = 0;
static size_t g_prog_word_calls = 0;
static size_t g_dsb_calls = 0;
static size_t g_isb_calls = 0;
static int g_last_ignore_ms = 0;

static void (*g_on_motor_wait)(void) = NULL;
static void (*g_on_sd_stop)(void) = NULL;

static bool g_usb_stopped = false;
static bool g_sys_disabled = false;
static bool g_jumped = false;
static uint32_t g_jumped_msp = 0;
static bool g_reset_called = false;
static bool g_catch_terminal = false;
static jmp_buf g_terminal_env;

static int g_crc32_resets = 0;
static int g_crc32_calls = 0;
static uintptr_t g_crc32_ptrs[600];
static uint32_t g_crc32_lens[600];
static uint32_t g_crc32_ret = 0;

static void reset_env(void) {
	memset(g_upper_flash, 0xFF, sizeof(g_upper_flash));
	g_crcinfo_flash[0] = 0xFFFFFFFFU;
	g_crcinfo_flash[1] = 0xFFFFFFFFU;
	g_crcinfo_flash[2] = 0xFFFFFFFFU;
	g_crcinfo_flash[3] = 0xFFFFFFFFU;

	stub_flash.ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN;
	stub_pwr.CSR = 0;
	stub_scb.ICSR = 0;
	memset(&stub_nvic, 0, sizeof(stub_nvic));

	g_flash_locked = true;
	g_sys_lock_depth = 0;
	g_motor_release_ok = true;
	g_erase_status = FLASH_COMPLETE;
	g_prog_byte_status = FLASH_COMPLETE;
	g_prog_word_status = FLASH_COMPLETE;
	g_prog_fail_after = -1;

	g_erased_count = 0;
	g_prog_byte_calls = 0;
	g_prog_word_calls = 0;
	g_dsb_calls = 0;
	g_isb_calls = 0;
	g_last_ignore_ms = 0;

	g_on_motor_wait = NULL;
	g_on_sd_stop = NULL;

	g_usb_stopped = false;
	g_sys_disabled = false;
	g_jumped = false;
	g_jumped_msp = 0;
	g_reset_called = false;
	g_catch_terminal = false;

	g_crc32_resets = 0;
	g_crc32_calls = 0;
	g_crc32_ret = 0;
}

uint8_t *stub_flash_ptr(uint32_t addr) {
	if (addr >= SIM_UPPER_BASE && addr < SIM_UPPER_BASE + SIM_UPPER_SIZE) {
		return &g_upper_flash[addr - SIM_UPPER_BASE];
	}
	if (addr >= SIM_CRCINFO_BASE && addr < SIM_CRCINFO_BASE + sizeof(g_crcinfo_flash)) {
		return (uint8_t *)g_crcinfo_flash + (addr - SIM_CRCINFO_BASE);
	}
	assert(!"Out-of-bounds flash pointer dereference");
	return NULL;
}

void chSysDisable(void) { g_sys_disabled = true; }
void usbDisconnectBus(void *u) { (void)u; }
void usbStop(void *u) { (void)u; g_usb_stopped = true; }
void sdStop(void *s) {
	(void)s;
	if (g_on_sd_stop) {
		g_on_sd_stop();
	}
}
void palSetPadMode(int port, int pin, int mode) { (void)port; (void)pin; (void)mode; }

void mc_interface_ignore_input_both(int time_ms) { g_last_ignore_ms = time_ms; }
void mc_interface_release_motor_override_both(void) {}
void mc_interface_release_motor_override(void) {}
bool mc_interface_wait_for_motor_release_both(float timeout) {
	(void)timeout;
	if (g_on_motor_wait) {
		g_on_motor_wait();
	}
	return g_motor_release_ok;
}

void timeout_configure_IWDT_slowest(void) {}
void timeout_configure_IWDT(void) {}

void utils_sys_lock_cnt(void) { g_sys_lock_depth++; }
void utils_sys_unlock_cnt(void) {
	assert(g_sys_lock_depth > 0);
	g_sys_lock_depth--;
}

void RCC_AHB1PeriphClockCmd(uint32_t periph, int state) { (void)periph; (void)state; }
void __DSB(void) { g_dsb_calls++; }
void __ISB(void) { g_isb_calls++; }

void __set_MSP(uint32_t sp) {
	g_jumped_msp = sp;
	g_jumped = true;
	if (g_catch_terminal) {
		longjmp(g_terminal_env, 1);
	}
}

void NVIC_SystemReset(void) {
	g_reset_called = true;
	if (g_catch_terminal) {
		longjmp(g_terminal_env, 2);
	}
}

void FLASH_Unlock(void) {
	g_flash_locked = false;
}
void FLASH_Lock(void) {
	g_flash_locked = true;
}
void FLASH_ClearFlag(uint32_t flags) { (void)flags; }

FLASH_Status FLASH_EraseSector(uint32_t sector, uint8_t voltage_range) {
	(void)voltage_range;
	assert(!g_flash_locked);
	assert(g_sys_lock_depth > 0);
	assert((sector & 7U) == 0U);
	uint32_t idx = sector >> 3;
	assert(idx >= 8U && idx <= 11U);
	if (g_erased_count < sizeof(g_erased_sectors) / sizeof(g_erased_sectors[0])) {
		g_erased_sectors[g_erased_count++] = sector;
	}
	if (g_erase_status != FLASH_COMPLETE) {
		return g_erase_status;
	}
	memset(&g_upper_flash[(idx - 8U) * SIM_SECTOR_SIZE], 0xFF, SIM_SECTOR_SIZE);
	return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramByte(uint32_t address, uint8_t data) {
	assert(!g_flash_locked);
	assert(g_sys_lock_depth > 0);
	assert(address >= SIM_UPPER_BASE && address < SIM_UPPER_BASE + SIM_UPPER_SIZE);
	if (g_prog_fail_after >= 0 && (int)g_prog_byte_calls >= g_prog_fail_after) {
		return FLASH_ERROR_PROGRAM;
	}
	if (g_prog_byte_status != FLASH_COMPLETE) {
		return g_prog_byte_status;
	}
	uint32_t off = address - SIM_UPPER_BASE;
	/* Real NOR flash can only clear 1 -> 0 bits without an erase */
	assert((g_upper_flash[off] & data) == data);
	g_upper_flash[off] &= data;
	g_prog_byte_calls++;
	return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramWord(uint32_t address, uint32_t data) {
	assert(!g_flash_locked);
	if (g_prog_word_status != FLASH_COMPLETE) {
		return g_prog_word_status;
	}
	assert(address >= SIM_CRCINFO_BASE && address <= SIM_CRCINFO_BASE + 12U);
	assert((address & 3U) == 0U);
	uint32_t idx = (address - SIM_CRCINFO_BASE) / 4U;
	g_crcinfo_flash[idx] &= data;
	g_prog_word_calls++;
	return FLASH_COMPLETE;
}

void crc32_reset(void) { g_crc32_resets++; }
uint32_t crc32(uint32_t *data, uint32_t len) {
	if (g_crc32_calls < 600) {
		g_crc32_ptrs[g_crc32_calls] = (uintptr_t)data;
		g_crc32_lens[g_crc32_calls] = len;
	}
	g_crc32_calls++;
	return g_crc32_ret;
}

/* Helpers for building vectors, staged images, and Heatshrink bitstreams */

static void write_le32(uint8_t *p, uint32_t v) {
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
	p[2] = (uint8_t)((v >> 16) & 0xFFU);
	p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void install_bootloader(uint32_t msp, uint32_t reset) {
	uint8_t *bl = &g_upper_flash[3U * SIM_SECTOR_SIZE];
	write_le32(bl, msp);
	write_le32(bl + 4U, reset);
}

static void stage_image(uint8_t tag, const uint8_t *payload, uint32_t len) {
	assert(len <= 3U * SIM_SECTOR_SIZE - 6U);
	memset(g_upper_flash, 0xFF, 3U * SIM_SECTOR_SIZE);
	g_upper_flash[0] = tag;
	g_upper_flash[1] = (uint8_t)((len >> 16) & 0xFFU);
	g_upper_flash[2] = (uint8_t)((len >> 8) & 0xFFU);
	g_upper_flash[3] = (uint8_t)(len & 0xFFU);
	uint16_t crc = crc16((unsigned char *)payload, len);
	g_upper_flash[4] = (uint8_t)(crc >> 8);
	g_upper_flash[5] = (uint8_t)(crc & 0xFFU);
	memcpy(g_upper_flash + 6U, payload, len);
}

typedef struct {
	uint8_t *buf;
	size_t cap;
	size_t bit_len;
} bit_writer_t;

static void bw_put(bit_writer_t *bw, uint32_t val, int nbits) {
	for (int i = nbits - 1; i >= 0; i--) {
		size_t byte_i = bw->bit_len >> 3;
		assert(byte_i < bw->cap);
		if ((bw->bit_len & 7U) == 0U) {
			bw->buf[byte_i] = 0;
		}
		if ((val >> i) & 1U) {
			bw->buf[byte_i] |= (uint8_t)(1U << (7U - (bw->bit_len & 7U)));
		}
		bw->bit_len++;
	}
}

static void bw_lit(bit_writer_t *bw, uint8_t b) {
	bw_put(bw, 1U, 1);
	bw_put(bw, b, 8);
}

static void bw_backref(bit_writer_t *bw, int wbits, int lbits, uint32_t dist, uint32_t count) {
	assert(dist >= 1U && dist <= (1U << wbits));
	assert(count >= 1U && count <= (1U << lbits));
	bw_put(bw, 0U, 1);
	bw_put(bw, dist - 1U, wbits);
	bw_put(bw, count - 1U, lbits);
}

static uint32_t bw_bytes(const bit_writer_t *bw) {
	return (uint32_t)((bw->bit_len + 7U) >> 3);
}

static int run_jump_checked(void) {
	g_usb_stopped = false;
	g_sys_disabled = false;
	g_jumped = false;
	g_jumped_msp = 0;
	g_reset_called = false;
	g_catch_terminal = true;
	int r = setjmp(g_terminal_env);
	if (r == 0) {
		flash_helper_jump_to_bootloader();
	}
	g_catch_terminal = false;
	return r; /* 0 = returned, 1 = jumped via __set_MSP, 2 = NVIC_SystemReset */
}

/* ---- Test cases ---- */

static void test_erase_new_app_bounds_and_cache(void) {
	reset_env();
	install_bootloader(0x20020000U, 0x080E0181U);

	const struct {
		uint32_t size;
		size_t sectors;
	} cases[] = {
		{ 0U, 0U },
		{ 1U, 1U },
		{ 131066U, 1U }, /* 128 KiB - 6 */
		{ 131067U, 2U }, /* 128 KiB - 5 -> needs Sector 9 */
		{ 262138U, 2U }, /* 256 KiB - 6 */
		{ 262139U, 3U }, /* 256 KiB - 5 -> needs Sector 10 */
		{ 393210U, 3U }, /* 384 KiB - 6 */
		{ 524288U, 3U }, /* Oversized raw image before Heatshrink */
		{ 0xFFFFFFFFU, 3U }, /* Overflow guard */
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		g_erased_count = 0;
		g_dsb_calls = 0;
		g_isb_calls = 0;
		assert(flash_helper_erase_new_app(cases[i].size) == FLASH_COMPLETE);
		assert(g_erased_count == cases[i].sectors);
		for (size_t s = 0; s < g_erased_count; s++) {
			assert(g_erased_sectors[s] == ((8U + s) << 3));
		}
		assert(g_flash_locked && g_sys_lock_depth == 0);
		assert(g_dsb_calls == 1 && g_isb_calls == 1);
		assert(stub_flash.ACR == (FLASH_ACR_ICEN | FLASH_ACR_DCEN));
	}

	/* Sector 11 bootloader must remain untouched */
	assert(g_upper_flash[3U * SIM_SECTOR_SIZE + 3U] == 0x20U);

	/* Preserves ACR = 0 when caches were disabled */
	stub_flash.ACR = 0;
	assert(flash_helper_erase_new_app(1U) == FLASH_COMPLETE);
	assert(stub_flash.ACR == 0);

	/* Motor release timeout returns 100 without unlocking flash or leaking sys lock */
	g_motor_release_ok = false;
	g_erased_count = 0;
	assert(flash_helper_erase_new_app(1024U) == 100);
	assert(g_erased_count == 0 && g_flash_locked && g_sys_lock_depth == 0);
}

static void test_write_bounds_and_bootloader_arming(void) {
	reset_env();
	uint8_t buf[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };

	/* Bounds checks on app staging (384 KiB) */
	assert(flash_helper_write_new_app_data(0U, NULL, 4U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE - 4U, buf, 8U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(0xFFFFFFFCU, buf, 8U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE - 4U, buf, 4U) == FLASH_COMPLETE);

	/* Bootloader writes rejected while disarmed (even on erased Sector 11) */
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, buf, 8U) == FLASH_ERROR_OPERATION);

	/* Failed bootloader erase must not arm */
	g_erase_status = FLASH_ERROR_OPERATION;
	assert(flash_helper_erase_bootloader() == FLASH_ERROR_OPERATION);
	assert(g_last_ignore_ms == 5000);
	g_erase_status = FLASH_COMPLETE;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, buf, 8U) == FLASH_ERROR_OPERATION);

	/* Successful bootloader erase arms Sector 11 writes */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	assert(g_last_ignore_ms == 100);

	/* Oversized bootloader write past Sector 11 end rejected */
	assert(flash_helper_write_new_app_data(4U * SIM_SECTOR_SIZE - 4U, buf, 8U) == FLASH_ERROR_OPERATION);

	/* Program bootloader chunk */
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, buf, 8U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 8U);

	/* Identical retry succeeds and skips redundant programming */
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, buf, 8U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 0U);

	/* Conflicting chunk aborts atomically in pass 1 (writes 0 bytes, even at erased offset +8) */
	uint8_t conflict[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x00 };
	uint8_t mixed[10] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x00, 0xAA, 0xBB };
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, conflict, 8U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, mixed, 10U) == FLASH_ERROR_OPERATION);
	assert(g_prog_byte_calls == 0U);
	assert(g_upper_flash[3U * SIM_SECTOR_SIZE + 8U] == 0xFFU);

	/* Motor timeout on subsequent erase disarms bootloader writes */
	g_motor_release_ok = false;
	assert(flash_helper_erase_bootloader() == 100);
	g_motor_release_ok = true;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE + 16U, buf, 4U) == FLASH_ERROR_OPERATION);

	/* Re-arm, then verify app write disarms bootloader writes */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	assert(flash_helper_write_new_app_data(0U, buf, 4U) == FLASH_COMPLETE);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE + 16U, buf, 4U) == FLASH_ERROR_OPERATION);
}

static void inject_bootloader_callback(void) {
	install_bootloader(0x20020000U, 0x080E0181U);
}

static void test_nvm_bounds_and_bootloader_guard(void) {
	reset_env();
	uint8_t out[8];
	uint8_t d1[4] = { 0xFE, 0xFF, 0xFF, 0xFF };
	uint8_t d2[4] = { 0xFC, 0xFF, 0xFF, 0xFF };

	/* NVM bounds & wraparound checks */
	assert(flash_helper_read_nvm(NULL, 4U, 0U) == false);
	assert(flash_helper_read_nvm(out, 1U, 0xFFFFFFFFU) == false);
	assert(flash_helper_read_nvm(out, 8U, SIM_SECTOR_SIZE - 4U) == false);
	assert(flash_helper_write_nvm(NULL, 4U, 0U) == false);
	assert(flash_helper_write_nvm(d1, 1U, 0xFFFFFFFFU) == false);
	assert(flash_helper_write_nvm(d1, 8U, SIM_SECTOR_SIZE - 4U) == false);

	/* When bootloader is present, NVM wipe and write are refused */
	install_bootloader(0x20020000U, 0x080E0181U);
	g_erased_count = 0;
	assert(flash_helper_wipe_nvm() == false);
	assert(flash_helper_write_nvm(d1, 4U, 16U) == false);
	assert(g_erased_count == 0U);

	/* TOCTOU: Sector 11 erased before motor wait, bootloader appears during wait */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	g_on_motor_wait = inject_bootloader_callback;
	g_erased_count = 0;
	assert(flash_helper_wipe_nvm() == false);
	assert(g_erased_count == 0U && g_flash_locked && g_sys_lock_depth == 0);
	g_on_motor_wait = NULL;

	/* Without bootloader, NVM wipe + 1->0 bit-clearing write + read work */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	assert(flash_helper_wipe_nvm() == true);
	assert(flash_helper_write_nvm(d1, 4U, 0U) == true);
	assert(flash_helper_write_nvm(d2, 4U, 0U) == true);
	assert(flash_helper_read_nvm(out, 4U, 0U) == true);
	assert(memcmp(out, d2, 4U) == 0);
}

static void test_code_slots_and_erase_scan(void) {
	reset_env();
	uint8_t buf[4] = { 0xAA, 0xBB, 0xCC, 0xDD };

	/* Invalid indices & bounds */
	assert(flash_helper_erase_code(-1) == FLASH_ERROR_OPERATION);
	assert(flash_helper_erase_code(3) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_code(-1, 0U, buf, 4U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_code(3, 0U, buf, 4U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_code(1, SIM_SECTOR_SIZE - 2U, buf, 4U) == FLASH_ERROR_OPERATION);

	/* Erase skips completely erased sector */
	g_erased_count = 0;
	assert(flash_helper_erase_code(0) == FLASH_COMPLETE);
	assert(g_erased_count == 0U);

	/* Erase detects non-0xFF at the very last byte of the 128 KiB sector */
	g_upper_flash[SIM_SECTOR_SIZE + SIM_SECTOR_SIZE - 1U] = 0x7FU; /* QML slot = Sector 9 */
	assert(flash_helper_erase_code(0) == FLASH_COMPLETE);
	assert(g_erased_count == 1U && g_erased_sectors[0] == FLASH_Sector_9);

	/* Valid code slot header/CRC -> code_data/size/flags */
	uint8_t payload[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	uint8_t image[24];
	image[0] = 0; image[1] = 0; image[2] = 0; image[3] = 16;
	image[6] = 0x12; image[7] = 0x34;
	memcpy(image + 8U, payload, 16U);
	uint16_t c = crc16(image + 6U, 18U);
	image[4] = (uint8_t)(c >> 8);
	image[5] = (uint8_t)(c & 0xFFU);

	assert(flash_helper_write_code(0, 0U, image, sizeof(image)) == FLASH_COMPLETE);
	assert(flash_helper_code_data(0) == g_upper_flash + SIM_SECTOR_SIZE + 8U);
	assert(flash_helper_code_size(0) == 16U);
	assert(flash_helper_code_flags(0) == 0x1234U);

	/* OTA write into Sector 9 invalidates code_checks[] */
	uint8_t zero = 0;
	assert(flash_helper_write_new_app_data(SIM_SECTOR_SIZE + 8U, &zero, 1U) == FLASH_COMPLETE);
	assert(flash_helper_code_data(0) == NULL);
	assert(flash_helper_code_size(0) == 0U);
	assert(flash_helper_code_flags(0) == 0U);
}

static void corrupt_bootloader_callback(void) {
	memset(&g_upper_flash[3U * SIM_SECTOR_SIZE], 0xFF, 8U);
}

static void corrupt_staged_callback(void) {
	g_upper_flash[6U] ^= 0xFFU;
}

static void test_jump_validation_and_heatshrink(void) {
	reset_env();

	/* Uncompressed app payload (16 B) */
	uint8_t raw_app[16] = {0};
	write_le32(raw_app, 0x20020000U);     /* valid SRAM MSP */
	write_le32(raw_app + 4U, 0x08000009U); /* Thumb reset at offset 8 (inside 16 B) */
	stage_image(0x00, raw_app, sizeof(raw_app));

	/* Missing bootloader -> refuses jump cleanly */
	assert(run_jump_checked() == 0 && !g_usb_stopped && !g_sys_disabled);

	/* Bad bootloader vectors -> refuses jump */
	install_bootloader(0x20020002U, 0x080E0181U); /* misaligned MSP */
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	install_bootloader(0x30000000U, 0x080E0181U); /* out-of-RAM MSP */
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	install_bootloader(0x20020000U, 0x080E0180U); /* non-Thumb reset */
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	install_bootloader(0x20020000U, 0x080E0005U); /* reset inside vector table */
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	install_bootloader(0x20020000U, 0x08100001U); /* reset past Sector 11 */
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* Valid bootloader + valid uncompressed app -> reaches __set_MSP */
	install_bootloader(0x20020000U, 0x080E0181U);
	assert(run_jump_checked() == 1 && g_jumped && g_jumped_msp == 0x20020000U && g_sys_disabled);

	/* CCM SRAM MSP (0x10010000) is also valid */
	write_le32(raw_app, 0x10010000U);
	stage_image(0x00, raw_app, sizeof(raw_app));
	assert(run_jump_checked() == 1 && g_jumped);

	/* Bad tag, zero length, bad CRC, truncated uncompressed image -> refused */
	stage_image(0x01, raw_app, sizeof(raw_app));
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	stage_image(0x00, raw_app, 0U);
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	stage_image(0x00, raw_app, sizeof(raw_app));
	g_upper_flash[5] ^= 0x01U; /* corrupt CRC */
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	/* 8-byte truncated image with reset vector pointing past payload (0x08000181) */
	uint8_t trunc_app[8];
	write_le32(trunc_app, 0x20000800U);
	write_le32(trunc_app + 4U, 0x08000181U);
	stage_image(0x00, trunc_app, sizeof(trunc_app));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* TOCTOU: bootloader or staged app corrupted during teardown -> NVIC_SystemReset */
	stage_image(0x00, raw_app, sizeof(raw_app));
	g_on_sd_stop = corrupt_bootloader_callback;
	assert(run_jump_checked() == 2 && g_reset_called && !g_jumped);
	g_on_sd_stop = NULL;

	install_bootloader(0x20020000U, 0x080E0181U);
	stage_image(0x00, raw_app, sizeof(raw_app));
	g_on_sd_stop = corrupt_staged_callback;
	assert(run_jump_checked() == 2 && g_reset_called && !g_jumped);
	g_on_sd_stop = NULL;

	/* Heatshrink (13, 5) streams */
	static uint8_t hs_buf[98304];
	bit_writer_t bw;

	/* 1. Valid (13, 5) stream using literals + overlapping backref for vectors, expanding to exact 512 KiB */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	/* MSP = 0x20020000 (LE: 00 00 02 20), Reset = 0x08000181 (LE: 81 01 00 08) */
	bw_lit(&bw, 0x00);
	bw_backref(&bw, 13, 5, 1, 1); /* second 0x00 via backref */
	bw_lit(&bw, 0x02);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x81);
	bw_lit(&bw, 0x01);
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x08);
	/* Pad remaining 524,280 bytes using 32-byte backrefs (16,383 * 32 + 24 = 524,280) */
	for (uint32_t i = 0; i < 16383U; i++) {
		bw_backref(&bw, 13, 5, 1, 32);
	}
	bw_backref(&bw, 13, 5, 1, 24);
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 1 && g_jumped);

	/* 2. 512 KiB + 1 byte (one extra literal) -> rejected */
	bw_lit(&bw, 0xAA);
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 3. Truncated compressed image whose reset vector points past expanded size -> rejected */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	for (size_t i = 0; i < sizeof(trunc_app); i++) {
		bw_lit(&bw, trunc_app[i]);
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 4a. Mismatched Heatshrink (13, 6) backref inside vector table -> 1-bit desync corrupts vectors */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	bw_lit(&bw, 0x00);
	bw_backref(&bw, 13, 6, 1, 1); /* 20 bits in (13, 6) vs 19 bits in (13, 5) */
	bw_lit(&bw, 0x02);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x81);
	bw_lit(&bw, 0x01);
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x08);
	for (uint32_t i = 0; i < 64U; i++) {
		bw_lit(&bw, 0x00);
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 4b. Mismatched Heatshrink (13, 6) stream (48 KiB valid in (13, 6)) expands past 512 KiB under (13, 5) */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x02);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x81);
	bw_lit(&bw, 0x01);
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x08);
	/* Each (13, 6) backref(1, 1) + two 0xFF literals = 38 bits -> 3 B in (13, 6), 33 B in (13, 5) */
	for (uint32_t i = 0; i < 16500U; i++) {
		bw_backref(&bw, 13, 6, 1, 1);
		bw_lit(&bw, 0xFF);
		bw_lit(&bw, 0xFF);
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);
}

static void test_sector_address_and_flash_crc(void) {
	reset_env();

	const uint32_t expected_addrs[12] = {
		0x08000000U, 0x08004000U, 0x08008000U, 0x0800C000U,
		0x08010000U, 0x08020000U, 0x08040000U, 0x08060000U,
		0x08080000U, 0x080A0000U, 0x080C0000U, 0x080E0000U
	};
	for (uint32_t s = 0; s < 12U; s++) {
		assert((uintptr_t)flash_helper_get_sector_address(s << 3) == (uintptr_t)expected_addrs[s]);
	}
	assert(flash_helper_get_sector_address(1U) == NULL);
	assert(flash_helper_get_sector_address(0x59U) == NULL);
	assert(flash_helper_get_sector_address(0x60U) == NULL);
	assert(flash_helper_get_sector_address(0xFFFFFFFFU) == NULL);

	/* verify_flash_memory: blank flag -> programs flag + CRC, then NVIC_SystemReset */
	g_crc32_ret = 0xCAFEBABEU;
	g_catch_terminal = true;
	int r = setjmp(g_terminal_env);
	if (r == 0) {
		(void)flash_helper_verify_flash_memory();
	}
	g_catch_terminal = false;
	assert(r == 2 && g_reset_called && g_flash_locked);
	assert(g_crcinfo_flash[0] == 0x00000000U);
	assert(g_crcinfo_flash[1] == 0xCAFEBABEU);
	assert(flash_helper_app_crc() == 0xCAFEBABEU);

	/* verify_flash_memory: already calculated -> checks CRC == 0 */
	g_crc32_ret = 0U;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_NONE);
	g_crc32_ret = 0x1U;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);

	/* verify_flash_memory: program failure locks flash and returns corruption */
	g_crcinfo_flash[0] = 0xFFFFFFFFU;
	g_prog_word_status = FLASH_ERROR_PROGRAM;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_flash_locked);
	g_prog_word_status = FLASH_COMPLETE;

	/* verify_flash_memory_chunk: full 480-chunk walk, skipping EEPROM Sectors 1-2 */
	g_crc32_resets = 0;
	g_crc32_calls = 0;
	g_crc32_ret = 0x12345678U;
	uint32_t last_res = FAULT_CODE_NONE;
	for (int i = 0; i < 480; i++) {
		last_res = flash_helper_verify_flash_memory_chunk();
		if (i < 479) {
			assert(last_res == FAULT_CODE_NONE);
		}
	}
	assert(last_res == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_crc32_resets == 1 && g_crc32_calls == 480);
	assert(g_crc32_ptrs[0] == 0x08000000U && g_crc32_lens[0] == 256U);
	assert(g_crc32_ptrs[15] == 0x08003C00U && g_crc32_lens[15] == 256U);
	assert(g_crc32_ptrs[16] == 0x0800C000U && g_crc32_lens[16] == 256U);
	assert(g_crc32_ptrs[479] == 0x0807FC00U && g_crc32_lens[479] == 254U);

	uint32_t total_words = 0;
	for (int i = 0; i < 480; i++) {
		total_words += g_crc32_lens[i];
	}
	assert(total_words == 122878U);

	/* Second pass resets and succeeds when crc == 0 */
	g_crc32_ret = 0U;
	for (int i = 0; i < 480; i++) {
		assert(flash_helper_verify_flash_memory_chunk() == FAULT_CODE_NONE);
	}
	assert(g_crc32_resets == 2);
}

int main(void) {
	test_erase_new_app_bounds_and_cache();
	test_write_bounds_and_bootloader_arming();
	test_nvm_bounds_and_bootloader_guard();
	test_code_slots_and_erase_scan();
	test_jump_validation_and_heatshrink();
	test_sector_address_and_flash_crc();
	printf("All flash_helper tests passed.\n");
	return 0;
}
