#include "flash_helper.h"
#include "stm32f4xx_conf.h"
#include "crc.h"

#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SIM_UPPER_BASE     0x08080000U
#define SIM_UPPER_SIZE     (512U * 1024U)
#define SIM_SECTOR_SIZE    (128U * 1024U)
#define SIM_CRCINFO_BASE   0x0807FFF0U
#define EXPECTED_CLR_FLAGS (FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | \
                            FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | \
                            FLASH_FLAG_PGSERR)

int USBD1 = 0;
int HW_UART_DEV = 0;
FLASH_TypeDef stub_flash = { FLASH_ACR_ICEN | FLASH_ACR_DCEN };
PWR_TypeDef stub_pwr = { 0 };
SCB_TypeDef stub_scb = { 0 };
NVIC_TypeDef stub_nvic = { {0}, {0} };

/* Word-backed storage so both uint32_t* and uint8_t* accesses satisfy alignment & aliasing */
static uint32_t g_upper_flash_words[SIM_UPPER_SIZE / 4U];
static uint8_t *const g_upper_flash = (uint8_t *)g_upper_flash_words;
static uint32_t g_crcinfo_flash[4];

static bool g_flash_locked = true;
static int g_sys_lock_depth = 0;
static bool g_motor_release_ok = true;
static FLASH_Status g_erase_status = FLASH_COMPLETE;
static int g_erase_fail_after = -1;
static FLASH_Status g_prog_byte_status = FLASH_COMPLETE;
static int g_prog_fail_after = -1;
static FLASH_Status g_prog_word_status = FLASH_COMPLETE;
static int g_prog_word_fail_after = -1;

static uint32_t g_erased_sectors[16];
static uint8_t g_erased_vranges[16];
static size_t g_erased_count = 0;
static size_t g_prog_byte_calls = 0;
static size_t g_prog_word_calls = 0;
static size_t g_clear_flag_calls = 0;
static uint32_t g_acr_writes[16];
static size_t g_acr_write_count = 0;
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
	memset(g_upper_flash_words, 0xFF, sizeof(g_upper_flash_words));
	g_crcinfo_flash[0] = 0xFFFFFFFFU;
	g_crcinfo_flash[1] = 0xFFFFFFFFU;
	g_crcinfo_flash[2] = 0xFFFFFFFFU;
	g_crcinfo_flash[3] = 0xFFFFFFFFU;

	stub_flash.ACR = FLASH_ACR_PRFTEN | 5U | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
	stub_pwr.CSR = 0;
	stub_scb.ICSR = 0;
	memset(&stub_nvic, 0, sizeof(stub_nvic));

	g_flash_locked = true;
	g_sys_lock_depth = 0;
	g_motor_release_ok = true;
	g_erase_status = FLASH_COMPLETE;
	g_erase_fail_after = -1;
	g_prog_byte_status = FLASH_COMPLETE;
	g_prog_fail_after = -1;
	g_prog_word_status = FLASH_COMPLETE;
	g_prog_word_fail_after = -1;

	g_erased_count = 0;
	g_prog_byte_calls = 0;
	g_prog_word_calls = 0;
	g_clear_flag_calls = 0;
	g_acr_write_count = 0;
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

	/* Reset production state: disarm bootloader_write_armed and clear code_checks[] */
	assert(flash_helper_erase_new_app(1U) == FLASH_COMPLETE);
	g_erased_count = 0;
	g_acr_write_count = 0;
	g_dsb_calls = 0;
	g_isb_calls = 0;
	g_clear_flag_calls = 0;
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

uint32_t stub_flash_acr_read(void) {
	return stub_flash.ACR;
}

void stub_flash_acr_write(uint32_t val) {
	/* RM0090 §3.6.4: ICRST/DCRST may only be set when ICEN/DCEN are 0 */
	if (val & FLASH_ACR_ICRST) {
		assert((stub_flash.ACR & FLASH_ACR_ICEN) == 0U);
		assert((val & FLASH_ACR_ICEN) == 0U);
	}
	if (val & FLASH_ACR_DCRST) {
		assert((stub_flash.ACR & FLASH_ACR_DCEN) == 0U);
		assert((val & FLASH_ACR_DCEN) == 0U);
	}
	stub_flash.ACR = val;
	if (g_acr_write_count < sizeof(g_acr_writes) / sizeof(g_acr_writes[0])) {
		g_acr_writes[g_acr_write_count++] = val;
	}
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
		void (*cb)(void) = g_on_motor_wait;
		g_on_motor_wait = NULL;
		cb();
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
void FLASH_ClearFlag(uint32_t flags) {
	assert(!g_flash_locked);
	assert(flags == EXPECTED_CLR_FLAGS);
	g_clear_flag_calls++;
}

FLASH_Status FLASH_EraseSector(uint32_t sector, uint8_t voltage_range) {
	assert(!g_flash_locked);
	assert(g_sys_lock_depth > 0);
	assert((sector & 7U) == 0U);
	uint32_t idx = sector >> 3;
	assert(idx >= 8U && idx <= 11U);
	if (g_erased_count < sizeof(g_erased_sectors) / sizeof(g_erased_sectors[0])) {
		g_erased_sectors[g_erased_count] = sector;
		g_erased_vranges[g_erased_count] = voltage_range;
	}
	if (g_erase_fail_after >= 0 && (int)g_erased_count >= g_erase_fail_after) {
		g_erased_count++;
		return FLASH_ERROR_OPERATION;
	}
	g_erased_count++;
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
	if (g_prog_word_fail_after >= 0 && (int)g_prog_word_calls >= g_prog_word_fail_after) {
		return FLASH_ERROR_PROGRAM;
	}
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

/* Helpers for building vectors, code slots, staged images, and Heatshrink bitstreams */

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
	if (len > 0U) {
		memcpy(g_upper_flash + 6U, payload, len);
	}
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
	int outcome = 0;
	switch (setjmp(g_terminal_env)) {
	case 0:
		flash_helper_jump_to_bootloader();
		outcome = 0;
		break;
	case 1:
		outcome = 1; /* jumped via __set_MSP */
		break;
	case 2:
		outcome = 2; /* NVIC_SystemReset */
		break;
	default:
		assert(!"Unexpected setjmp return");
		break;
	}
	g_catch_terminal = false;
	return outcome;
}

static void assert_acr_reset_sequence(uint32_t initial_acr) {
	uint32_t dis = initial_acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
	assert(g_acr_write_count == 4U);
	assert(g_acr_writes[0] == dis);
	assert(g_acr_writes[1] == (dis | FLASH_ACR_ICRST | FLASH_ACR_DCRST));
	assert(g_acr_writes[2] == dis);
	assert(g_acr_writes[3] == initial_acr);
	assert(stub_flash.ACR == initial_acr);
	assert(g_dsb_calls == 1U && g_isb_calls == 1U);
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
		{ 131066U, 1U },     /* 128 KiB - 6 */
		{ 131067U, 2U },     /* 128 KiB - 5 -> needs Sector 9 */
		{ 262138U, 2U },     /* 256 KiB - 6 */
		{ 262139U, 3U },     /* 256 KiB - 5 -> needs Sector 10 */
		{ 393210U, 3U },     /* 384 KiB - 6 */
		{ 524288U, 3U },     /* Oversized raw image before Heatshrink */
		{ 0xFFFFFFFFU, 3U }, /* Overflow guard */
	};

	const uint32_t init_acr = FLASH_ACR_PRFTEN | 5U | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		stub_flash.ACR = init_acr;
		stub_pwr.CSR = (i & 1U) ? PWR_CSR_PVDO : 0U;
		g_erased_count = 0;
		g_acr_write_count = 0;
		g_dsb_calls = 0;
		g_isb_calls = 0;
		g_clear_flag_calls = 0;

		assert(flash_helper_erase_new_app(cases[i].size) == FLASH_COMPLETE);
		assert(g_erased_count == cases[i].sectors);
		assert(g_clear_flag_calls == 1U);
		for (size_t s = 0; s < g_erased_count; s++) {
			assert(g_erased_sectors[s] == ((8U + s) << 3));
			assert(g_erased_vranges[s] == ((i & 1U) ? VoltageRange_2 : VoltageRange_3));
		}
		assert(g_flash_locked && g_sys_lock_depth == 0);
		assert_acr_reset_sequence(init_acr);
	}

	/* Sector 11 bootloader must remain untouched */
	assert(g_upper_flash[3U * SIM_SECTOR_SIZE + 3U] == 0x20U);

	/* Verify ACR sequence for I-only, D-only, and disabled cache states (preserving unrelated bits) */
	const uint32_t acr_states[] = {
		FLASH_ACR_PRFTEN | 5U | FLASH_ACR_ICEN,
		FLASH_ACR_PRFTEN | 5U | FLASH_ACR_DCEN,
		FLASH_ACR_PRFTEN | 5U,
		0U
	};
	for (size_t i = 0; i < sizeof(acr_states) / sizeof(acr_states[0]); i++) {
		stub_flash.ACR = acr_states[i];
		g_acr_write_count = 0;
		g_dsb_calls = 0;
		g_isb_calls = 0;
		assert(flash_helper_erase_new_app(1U) == FLASH_COMPLETE);
		assert_acr_reset_sequence(acr_states[i]);
	}

	/* Partial multi-sector erase failure stops immediately, resets caches, relocks, suppresses 5000 ms */
	stub_flash.ACR = init_acr;
	g_erased_count = 0;
	g_acr_write_count = 0;
	g_dsb_calls = 0;
	g_isb_calls = 0;
	g_erase_fail_after = 1; /* Sector 8 succeeds, Sector 9 fails */
	assert(flash_helper_erase_new_app(300000U) == FLASH_ERROR_OPERATION);
	assert(g_erased_count == 2U);
	assert(g_erased_sectors[0] == FLASH_Sector_8 && g_erased_sectors[1] == FLASH_Sector_9);
	assert(g_flash_locked && g_sys_lock_depth == 0 && g_last_ignore_ms == 5000);
	assert_acr_reset_sequence(init_acr);
	g_erase_fail_after = -1;

	/* Motor release timeout returns 100 without unlocking flash or leaking sys lock */
	g_motor_release_ok = false;
	g_erased_count = 0;
	assert(flash_helper_erase_new_app(1024U) == 100);
	assert(g_erased_count == 0U && g_flash_locked && g_sys_lock_depth == 0);
}

static void disarm_bootloader_during_wait(void) {
	/* Simulate concurrent non-bootloader flash op disarming before motor release completes */
	bool saved = g_motor_release_ok;
	g_motor_release_ok = false;
	assert(flash_helper_erase_new_app(0U) == 100);
	g_motor_release_ok = saved;
}

static void test_write_bounds_and_bootloader_arming(void) {
	reset_env();
	uint8_t buf[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };

	/* Bounds checks on app staging (384 KiB) */
	assert(flash_helper_write_new_app_data(0U, NULL, 4U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE - 4U, buf, 8U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(0xFFFFFFFCU, buf, 8U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE - 4U, buf, 4U) == FLASH_COMPLETE);

	/* Partial programming failure mid-chunk + identical retry completes remaining bytes only */
	uint8_t chunk[8] = { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7 };
	g_prog_byte_calls = 0;
	g_prog_fail_after = 3;
	assert(flash_helper_write_new_app_data(64U, chunk, 8U) == FLASH_ERROR_PROGRAM);
	assert(g_prog_byte_calls == 3U);
	assert(g_flash_locked && g_sys_lock_depth == 0 && g_last_ignore_ms == 5000);
	assert(memcmp(&g_upper_flash[64U], chunk, 3U) == 0);
	for (size_t i = 3U; i < 8U; i++) {
		assert(g_upper_flash[64U + i] == 0xFFU);
	}
	g_prog_fail_after = -1;
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(64U, chunk, 8U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 5U); /* 3 matching bytes skipped, 5 remaining programmed */
	assert(g_last_ignore_ms == 100);
	assert(memcmp(&g_upper_flash[64U], chunk, 8U) == 0);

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

	/* Program bytes [4..7] while leaving [0..3] erased (0xFF) to test true 2-pass atomicity */
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE + 4U, buf + 4U, 4U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 4U);

	/* Identical retry succeeds and skips redundant programming */
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE + 4U, buf + 4U, 4U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 0U);

	/* True 2-pass conflict check: erased bytes [0..3] come BEFORE conflicting byte [7] -> 0 bytes written */
	uint8_t conflict_after_erased[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x00 };
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, conflict_after_erased, 8U) == FLASH_ERROR_OPERATION);
	assert(g_prog_byte_calls == 0U);
	for (size_t i = 0U; i < 4U; i++) {
		assert(g_upper_flash[3U * SIM_SECTOR_SIZE + i] == 0xFFU);
	}
	assert(g_upper_flash[3U * SIM_SECTOR_SIZE + 7U] == 0x88U);

	/* Locked write-side recheck: bootloader disarmed during motor wait rejects without writing */
	g_on_motor_wait = disarm_bootloader_during_wait;
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, buf, 4U) == FLASH_ERROR_OPERATION);
	assert(g_prog_byte_calls == 0U && g_flash_locked && g_sys_lock_depth == 0);
	assert(g_upper_flash[3U * SIM_SECTOR_SIZE] == 0xFFU);

	/* Motor timeout on subsequent bootloader erase disarms */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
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
	uint8_t d1[4] = { 0xFE, 0xFF, 0xAA, 0xFF };
	uint8_t d2[4] = { 0xFC, 0xFF, 0xAA, 0x55 };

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
	g_prog_byte_calls = 0;
	assert(flash_helper_wipe_nvm() == false);
	assert(flash_helper_write_nvm(d1, 4U, 16U) == false);
	assert(g_erased_count == 0U && g_prog_byte_calls == 0U);

	/* TOCTOU on wipe: Sector 11 erased before motor wait, bootloader appears during wait */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	g_on_motor_wait = inject_bootloader_callback;
	g_erased_count = 0;
	assert(flash_helper_wipe_nvm() == false);
	assert(g_erased_count == 0U && g_flash_locked && g_sys_lock_depth == 0);

	/* TOCTOU on write: Sector 11 erased before motor wait, bootloader appears during wait */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	g_on_motor_wait = inject_bootloader_callback;
	g_prog_byte_calls = 0;
	assert(flash_helper_write_nvm(d1, 4U, 16U) == false);
	assert(g_prog_byte_calls == 0U && g_flash_locked && g_sys_lock_depth == 0);

	/* Without bootloader, NVM wipe + 1->0 bit-clearing write + identical-byte skip + read work */
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	assert(flash_helper_wipe_nvm() == true);
	g_prog_byte_calls = 0;
	assert(flash_helper_write_nvm(d1, 4U, 0U) == true);
	assert(g_prog_byte_calls == 2U); /* 0xFF bytes skipped; 0xFE and 0xAA programmed */
	g_prog_byte_calls = 0;
	assert(flash_helper_write_nvm(d2, 4U, 0U) == true);
	assert(g_prog_byte_calls == 2U); /* 0xFF and 0xAA skipped; 0xFE->0xFC and 0xFF->0x55 programmed */
	assert(flash_helper_read_nvm(out, 4U, 0U) == true);
	assert(memcmp(out, d2, 4U) == 0);
}

static void build_code_slot_image(uint8_t *out, uint16_t flags, const uint8_t *payload, uint32_t len) {
	out[0] = (uint8_t)((len >> 24) & 0xFFU);
	out[1] = (uint8_t)((len >> 16) & 0xFFU);
	out[2] = (uint8_t)((len >> 8) & 0xFFU);
	out[3] = (uint8_t)(len & 0xFFU);
	out[6] = (uint8_t)(flags >> 8);
	out[7] = (uint8_t)(flags & 0xFFU);
	memcpy(out + 8U, payload, len);
	uint16_t c = crc16(out + 6U, len + 2U);
	out[4] = (uint8_t)(c >> 8);
	out[5] = (uint8_t)(c & 0xFFU);
}

static void test_code_slots_and_erase_scan(void) {
	reset_env();
	uint8_t buf[4] = { 0xAA, 0xBB, 0xCC, 0xDD };

	/* Out-of-bounds indices rejected across all public code APIs */
	assert(flash_helper_erase_code(-1) == FLASH_ERROR_OPERATION);
	assert(flash_helper_erase_code(3) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_code(-1, 0U, buf, 4U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_write_code(3, 0U, buf, 4U) == FLASH_ERROR_OPERATION);
	assert(flash_helper_code_data_raw(-1) == NULL);
	assert(flash_helper_code_data_raw(3) == NULL);
	assert(flash_helper_code_data(-1) == NULL);
	assert(flash_helper_code_data(3) == NULL);
	assert(flash_helper_code_size(-1) == 0U);
	assert(flash_helper_code_size(3) == 0U);
	assert(flash_helper_code_flags(-1) == 0U);
	assert(flash_helper_code_flags(3) == 0U);
	assert(flash_helper_write_code(1, SIM_SECTOR_SIZE - 2U, buf, 4U) == FLASH_ERROR_OPERATION);

	/* Test all three slots: 0 -> Sector 9, 1 -> Sector 10, 2 -> Sector 8 */
	const struct {
		int ind;
		uint32_t sector_off;
		uint16_t spl_sector;
		uint16_t flags;
	} slots[3] = {
		{ 0, 1U, FLASH_Sector_9,  0x1234U },
		{ 1, 2U, FLASH_Sector_10, 0x5678U },
		{ 2, 0U, FLASH_Sector_8,  0x9ABCU },
	};

	uint8_t payload[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	uint8_t image[24];

	for (size_t i = 0; i < 3U; i++) {
		int ind = slots[i].ind;
		uint8_t *slot_base = g_upper_flash + slots[i].sector_off * SIM_SECTOR_SIZE;

		/* Erase skips completely erased sector */
		g_erased_count = 0;
		assert(flash_helper_erase_code(ind) == FLASH_COMPLETE);
		assert(g_erased_count == 0U);

		/* Erase detects non-0xFF at the very last byte of the 128 KiB sector */
		slot_base[SIM_SECTOR_SIZE - 1U] = 0x7FU;
		assert(flash_helper_erase_code(ind) == FLASH_COMPLETE);
		assert(g_erased_count == 1U && g_erased_sectors[0] == slots[i].spl_sector);

		/* Write valid image and verify identical-byte skip on re-write */
		build_code_slot_image(image, slots[i].flags, payload, sizeof(payload));
		assert(flash_helper_write_code(ind, 0U, image, sizeof(image)) == FLASH_COMPLETE);
		g_prog_byte_calls = 0;
		assert(flash_helper_write_code(ind, 0U, image, sizeof(image)) == FLASH_COMPLETE);
		assert(g_prog_byte_calls == 0U);

		/* Verify code_data/size/flags and cache priming */
		assert(flash_helper_code_data_raw(ind) == slot_base);
		assert(flash_helper_code_data(ind) == slot_base + 8U);
		assert(flash_helper_code_size(ind) == sizeof(payload));
		assert(flash_helper_code_flags(ind) == slots[i].flags);
	}

	/* flash_helper_erase_new_app() covering Sectors 8-10 invalidates cached code_checks[] for all 3 slots */
	assert(flash_helper_erase_new_app(300000U) == FLASH_COMPLETE);
	for (int ind = 0; ind < 3; ind++) {
		assert(flash_helper_code_data(ind) == NULL);
		assert(flash_helper_code_size(ind) == 0U);
		assert(flash_helper_code_flags(ind) == 0U);
	}

	/* Re-populate slot 0, then verify OTA write into Sector 9 invalidates code_checks[] */
	build_code_slot_image(image, 0x1234U, payload, sizeof(payload));
	assert(flash_helper_write_code(0, 0U, image, sizeof(image)) == FLASH_COMPLETE);
	assert(flash_helper_code_data(0) == g_upper_flash + SIM_SECTOR_SIZE + 8U);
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
	write_le32(raw_app, 0x20020000U);      /* valid SRAM MSP */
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

	/* Staged payload boundary: exact max 393,210 B (384 KiB - 6) accepted; 393,211 B rejected */
	static uint8_t max_raw[3U * SIM_SECTOR_SIZE - 6U];
	memset(max_raw, 0x00, sizeof(max_raw));
	write_le32(max_raw, 0x20020000U);
	write_le32(max_raw + 4U, 0x08000000U + (uint32_t)sizeof(max_raw) - 1U); /* last halfword - 1? odd = len - 1 */
	/* reset_off must be < size and odd; use size - 1 (last valid odd offset is size - 1 for even size? Check: reset_off < size -> size - 1 < size; Thumb addr = base + size - 2 + 1 = base + size - 1!) */
	stage_image(0x00, max_raw, sizeof(max_raw));
	assert(run_jump_checked() == 1 && g_jumped);
	/* Overwrite header size to 393,211 (NEW_APP_MAX_SIZE - 5) -> rejected before CRC */
	g_upper_flash[1] = (uint8_t)((393211U >> 16) & 0xFFU);
	g_upper_flash[2] = (uint8_t)((393211U >> 8) & 0xFFU);
	g_upper_flash[3] = (uint8_t)(393211U & 0xFFU);
	assert(run_jump_checked() == 0 && !g_usb_stopped);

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

	/* 1. neg_off > sz in first 8 bytes (emits 0x00), overlapping multi-byte backref,
	 *    and backref crossing the 8-byte boundary -> exact 512 KiB accepted */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	/* MSP = 0x20020000 (LE: 00 00 02 20), Reset = 0x08000181 (LE: 81 01 00 08) */
	bw_backref(&bw, 13, 5, 5, 2); /* neg_off=5 > sz=0..1 -> emits two 0x00 bytes */
	bw_lit(&bw, 0x02);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x81);
	bw_lit(&bw, 0x01);
	bw_backref(&bw, 13, 5, 6, 1); /* copies vec[0] = 0x00 into vec[6] */
	bw_lit(&bw, 0x08);            /* vec[7] = 0x08 */
	/* Pad remaining 524,280 bytes using 32-byte backrefs (16,383 * 32 + 24 = 524,280) */
	for (uint32_t i = 0; i < 16383U; i++) {
		bw_backref(&bw, 13, 5, 1, 32);
	}
	bw_backref(&bw, 13, 5, 1, 24);
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 1 && g_jumped);

	/* 2a. 512 KiB + 1 via literal -> rejected */
	bw_lit(&bw, 0xAA);
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 2b. 512 KiB + 1 via backref (exceeding APP_FLASH_SIZE inside backref count check) -> rejected */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	bw_backref(&bw, 13, 5, 5, 2);
	bw_lit(&bw, 0x02);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x81);
	bw_lit(&bw, 0x01);
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x08);
	for (uint32_t i = 0; i < 16383U; i++) {
		bw_backref(&bw, 13, 5, 1, 32);
	}
	bw_backref(&bw, 13, 5, 1, 25); /* 8 + 524256 + 25 = 524289 > 524288 */
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 2c. Backref crossing the 8-byte vector boundary (sz=6, count=6 -> fills vec[6..7] and 4 extra bytes) */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	/* MSP = 0x20020000 (00 00 02 20), Reset = 0x08000009 (09 00 00 08):
	 * Wait: vec[6]=0x00, vec[7]=0x08 -> test overlapping copy crossing boundary with valid reset 0x08000009?
	 * Let MSP = 0x20000808 (08 08 00 20), Reset = 0x08000009? Even cleaner:
	 * Put 0x08 at vec[2]: MSP = 0x20080000 is invalid! Put 0x08 at vec[0]: MSP = 0x20000008 (LE: 08 00 00 20),
	 * Reset = 0x08000009 (LE: 09 00 00 08): vec[5]=0x00, vec[6]=0x00, vec[7]=0x08!
	 * With dist=6 at sz=6: vec[6]=vec[0]=0x08 -> wrong. With dist=1 at sz=7: vec[7]=vec[6].
	 * Put MSP = 0x20000800 (LE: 00 08 00 20), Reset = 0x08080009? (out of 512 KiB!).
	 * Put MSP = 0x20000800 (LE: 00 08 00 20), Reset = 0x08000809 (LE: 09 08 00 08):
	 * vec[0]=0x00, vec[1]=0x08, vec[2]=0x00, vec[3]=0x20, vec[4]=0x09, vec[5]=0x08.
	 * Now at sz=6, backref(dist=6, count=32): copies vec[0]=0x00 -> vec[6], vec[1]=0x08 -> vec[7],
	 * plus 30 more bytes (total sz = 38; wait reset_off = 0x809 >= 38, so add 2048 more bytes)! */
	bw_lit(&bw, 0x00); /* vec[0] */
	bw_lit(&bw, 0x08); /* vec[1] */
	bw_lit(&bw, 0x00); /* vec[2] */
	bw_lit(&bw, 0x20); /* vec[3] -> MSP = 0x20000800 */
	bw_lit(&bw, 0x09); /* vec[4] */
	bw_lit(&bw, 0x08); /* vec[5] */
	bw_backref(&bw, 13, 5, 6, 32); /* crosses 8-byte boundary: vec[6]=0x00, vec[7]=0x08 -> Reset=0x08000809 */
	for (uint32_t i = 0; i < 64U; i++) {
		bw_backref(&bw, 13, 5, 1, 32); /* sz = 6 + 32 + 2048 = 2086 > 0x809 (2057) */
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 1 && g_jumped);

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

	/* verify_flash_memory: blank flag -> programs flag + CRC (excluding last word), then NVIC_SystemReset */
	g_crc32_calls = 0;
	g_crc32_resets = 0;
	g_crc32_ret = 0xCAFEBABEU;
	g_catch_terminal = true;
	int r = 0;
	switch (setjmp(g_terminal_env)) {
	case 0:
		(void)flash_helper_verify_flash_memory();
		r = 0;
		break;
	case 2:
		r = 2;
		break;
	default:
		assert(!"Unexpected setjmp return");
		break;
	}
	g_catch_terminal = false;
	assert(r == 2 && g_reset_called && g_flash_locked);
	assert(g_crc32_resets == 1 && g_crc32_calls == 2);
	assert(g_crc32_ptrs[0] == 0x08000000U && g_crc32_lens[0] == 4096U);
	assert(g_crc32_ptrs[1] == 0x0800C000U && g_crc32_lens[1] == 118781U); /* (APP_SIZE - 4) / 4 */
	assert(g_crcinfo_flash[0] == 0x00000000U);
	assert(g_crcinfo_flash[1] == 0xCAFEBABEU);
	assert(flash_helper_app_crc() == 0xCAFEBABEU);

	/* verify_flash_memory: already calculated -> verifies full Sector 0 + APP_SIZE/4 */
	g_crc32_calls = 0;
	g_crc32_resets = 0;
	g_crc32_ret = 0U;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_NONE);
	assert(g_crc32_resets == 1 && g_crc32_calls == 2);
	assert(g_crc32_ptrs[0] == 0x08000000U && g_crc32_lens[0] == 4096U);
	assert(g_crc32_ptrs[1] == 0x0800C000U && g_crc32_lens[1] == 118782U); /* APP_SIZE / 4 */

	g_crc32_ret = 0x1U;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);

	/* verify_flash_memory: failure on first FLASH_ProgramWord -> locks flash, no reset */
	g_crcinfo_flash[0] = 0xFFFFFFFFU;
	g_crcinfo_flash[1] = 0xFFFFFFFFU;
	g_reset_called = false;
	g_prog_word_calls = 0;
	g_prog_word_status = FLASH_ERROR_PROGRAM;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_flash_locked && !g_reset_called && g_crcinfo_flash[0] == 0xFFFFFFFFU);
	g_prog_word_status = FLASH_COMPLETE;

	/* verify_flash_memory: failure on second FLASH_ProgramWord -> flag written, CRC erased, locked, no reset */
	g_crcinfo_flash[0] = 0xFFFFFFFFU;
	g_crcinfo_flash[1] = 0xFFFFFFFFU;
	g_reset_called = false;
	g_prog_word_calls = 0;
	g_prog_word_fail_after = 1;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_flash_locked && !g_reset_called);
	assert(g_crcinfo_flash[0] == 0x00000000U && g_crcinfo_flash[1] == 0xFFFFFFFFU);
	g_prog_word_fail_after = -1;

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
