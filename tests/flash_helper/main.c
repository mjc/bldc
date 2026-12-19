#ifdef NDEBUG
#error "tests/flash_helper requires assertions enabled (do not build with -DNDEBUG)"
#endif

#include "flash_helper.h"
#include "stm32f4xx_conf.h"
#include "crc.h"
#include "lispif.h"

#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#ifdef USE_MMAP_FLASH
#include <sys/mman.h>
#endif

#define SIM_LOWER_BASE     0x08000000U
#define SIM_LOWER_SIZE     (512U * 1024U)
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

/* Word-backed storage so uint32_t* and uint8_t* accesses satisfy alignment & C99 effective-type rules.
 * Separate backing vs visible arrays model STM32F4 RM0090 §3.6.4 flash D-cache staleness after erase:
 * FLASH_EraseSector updates backing only when DCEN is set; FLASH_ACR_DCRST (with DCEN=0) flushes it.
 * Under USE_MMAP_FLASH (Linux check-ref), lower + visible upper flash are mmap'd at 0x08000000 so
 * unmodified historical flash_helper.c revisions run directly at real STM32 addresses. */
static uint32_t g_upper_backing_words[SIM_UPPER_SIZE / 4U];
static uint8_t *const g_upper_backing = (uint8_t *)g_upper_backing_words;

#ifdef USE_MMAP_FLASH
static uint32_t *g_lower_flash_words = NULL;
static uint32_t *g_upper_visible_words = NULL;
static uint8_t *g_upper_visible = NULL;

static void init_flash_memory(void) {
	if (g_lower_flash_words != NULL) {
		return;
	}
	void *p = mmap((void *)(uintptr_t)SIM_LOWER_BASE, SIM_LOWER_SIZE + SIM_UPPER_SIZE,
			PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
	assert(p == (void *)(uintptr_t)SIM_LOWER_BASE);
	g_lower_flash_words = (uint32_t *)p;
	g_upper_visible_words = (uint32_t *)((uint8_t *)p + SIM_LOWER_SIZE);
	g_upper_visible = (uint8_t *)g_upper_visible_words;
}
#else
static uint32_t g_lower_flash_words[SIM_LOWER_SIZE / 4U];
static uint32_t g_upper_visible_words[SIM_UPPER_SIZE / 4U];
static uint8_t *const g_upper_visible = (uint8_t *)g_upper_visible_words;

static void init_flash_memory(void) {}
#endif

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
static size_t g_lispif_stop_calls = 0;
static uint32_t g_acr_writes[16];
static size_t g_acr_write_count = 0;
static size_t g_dsb_calls = 0;
static size_t g_isb_calls = 0;
static int g_last_ignore_ms = 0;

static void (*g_on_motor_wait)(void) = NULL;
static void (*g_on_sd_stop)(void) = NULL;

static bool g_motor_released_single = false;
static bool g_usb_disconnected = false;
static bool g_usb_stopped = false;
static bool g_sd_stopped = false;
static bool g_iwdt_slowest = false;
static bool g_sys_disabled = false;
static bool g_expect_sys_disabled_on_reset = false;
static bool g_jumped = false;
static uint32_t g_jumped_msp = 0;
static bool g_reset_called = false;
static bool g_catch_terminal = false;
static jmp_buf g_terminal_env;

/* Real STM32F4 hardware CRC-32 peripheral state (poly 0x04C11DB7, MSB-first, word-wise) */
static uint32_t g_crc32_dr = 0xFFFFFFFFU;
static int g_crc32_resets = 0;
static int g_crc32_calls = 0;
static uintptr_t g_crc32_ptrs[600];
static uint32_t g_crc32_lens[600];

static void sync_flash_cache(void) {
	memcpy(g_upper_visible_words, g_upper_backing_words, SIM_UPPER_SIZE);
}

static void reset_env(void) {
	init_flash_memory();
	memset(g_lower_flash_words, 0xFF, SIM_LOWER_SIZE);
	memset(g_upper_backing_words, 0xFF, SIM_UPPER_SIZE);
	sync_flash_cache();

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
	g_lispif_stop_calls = 0;
	g_acr_write_count = 0;
	g_dsb_calls = 0;
	g_isb_calls = 0;
	g_last_ignore_ms = 0;

	g_on_motor_wait = NULL;
	g_on_sd_stop = NULL;

	g_motor_released_single = false;
	g_usb_disconnected = false;
	g_usb_stopped = false;
	g_sd_stopped = false;
	g_iwdt_slowest = false;
	g_sys_disabled = false;
	g_expect_sys_disabled_on_reset = false;
	g_jumped = false;
	g_jumped_msp = 0;
	g_reset_called = false;
	g_catch_terminal = false;

	g_crc32_dr = 0xFFFFFFFFU;
	g_crc32_resets = 0;
	g_crc32_calls = 0;

	/* Reset production static state: disarm bootloader_write_armed and clear code_checks[] */
	assert(flash_helper_erase_new_app(1U) == FLASH_COMPLETE);
	sync_flash_cache();
	g_erased_count = 0;
	g_acr_write_count = 0;
	g_dsb_calls = 0;
	g_isb_calls = 0;
	g_clear_flag_calls = 0;
	g_lispif_stop_calls = 0;
}

uint8_t *stub_flash_ptr(uint32_t addr) {
	if (addr >= SIM_UPPER_BASE && addr < SIM_UPPER_BASE + SIM_UPPER_SIZE) {
		return &g_upper_visible[addr - SIM_UPPER_BASE];
	}
	if (addr >= SIM_CRCINFO_BASE && addr < SIM_LOWER_BASE + SIM_LOWER_SIZE) {
		return (uint8_t *)g_lower_flash_words + (addr - SIM_LOWER_BASE);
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
		sync_flash_cache();
	}
	stub_flash.ACR = val;
	if (g_acr_write_count < sizeof(g_acr_writes) / sizeof(g_acr_writes[0])) {
		g_acr_writes[g_acr_write_count++] = val;
	}
}

void lispif_stop(void) { g_lispif_stop_calls++; }
void chSysDisable(void) {
	assert(g_motor_released_single && g_usb_disconnected && g_usb_stopped &&
			g_sd_stopped && g_iwdt_slowest);
	g_sys_disabled = true;
}
void usbDisconnectBus(void *u) { (void)u; assert(g_motor_released_single); g_usb_disconnected = true; }
void usbStop(void *u) { (void)u; assert(g_usb_disconnected); g_usb_stopped = true; }
void sdStop(void *s) {
	(void)s;
	assert(g_usb_stopped);
	g_sd_stopped = true;
	if (g_on_sd_stop) {
		g_on_sd_stop();
	}
}
void palSetPadMode(int port, int pin, int mode) { (void)port; (void)pin; (void)mode; }

void mc_interface_ignore_input_both(int time_ms) { g_last_ignore_ms = time_ms; }
void mc_interface_release_motor_override_both(void) {}
void mc_interface_release_motor_override(void) { g_motor_released_single = true; }
bool mc_interface_wait_for_motor_release_both(float timeout) {
	(void)timeout;
	if (g_on_motor_wait) {
		void (*cb)(void) = g_on_motor_wait;
		g_on_motor_wait = NULL;
		cb();
	}
	return g_motor_release_ok;
}

void timeout_configure_IWDT_slowest(void) { g_iwdt_slowest = true; }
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
	assert(g_sys_disabled);
	g_jumped_msp = sp;
	g_jumped = true;
	if (g_catch_terminal) {
		longjmp(g_terminal_env, 1);
	}
}

void NVIC_SystemReset(void) {
	if (g_expect_sys_disabled_on_reset) {
		assert(g_sys_disabled);
	}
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
	memset(&g_upper_backing[(idx - 8U) * SIM_SECTOR_SIZE], 0xFF, SIM_SECTOR_SIZE);
	/* Model RM0090 §3.6.4: when DCEN is enabled, erase leaves stale data in D-cache until DCRST */
	if ((stub_flash.ACR & FLASH_ACR_DCEN) == 0U) {
		memset(&g_upper_visible[(idx - 8U) * SIM_SECTOR_SIZE], 0xFF, SIM_SECTOR_SIZE);
	}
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
	assert((g_upper_backing[off] & data) == data);
	g_upper_backing[off] &= data;
	/* RM0090 §3.6.4: programming updates flash data cache */
	g_upper_visible[off] = g_upper_backing[off];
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
	uint32_t idx = (address - SIM_LOWER_BASE) / 4U;
	g_lower_flash_words[idx] &= data;
	g_prog_word_calls++;
	return FLASH_COMPLETE;
}

void crc32_reset(void) {
	g_crc32_dr = 0xFFFFFFFFU;
	g_crc32_resets++;
}

uint32_t crc32(uint32_t *data, uint32_t len) {
	uintptr_t addr = (uintptr_t)data;
	assert(addr >= SIM_LOWER_BASE && addr <= SIM_LOWER_BASE + SIM_LOWER_SIZE);
	assert((addr & 3U) == 0U);
	assert(len <= (SIM_LOWER_SIZE - (addr - SIM_LOWER_BASE)) / 4U);
	if (g_crc32_calls < 600) {
		g_crc32_ptrs[g_crc32_calls] = addr;
		g_crc32_lens[g_crc32_calls] = len;
	}
	g_crc32_calls++;

	uint32_t word_off = (uint32_t)(addr - SIM_LOWER_BASE) / 4U;
	uint32_t crc = g_crc32_dr;
	for (uint32_t i = 0; i < len; i++) {
		crc ^= g_lower_flash_words[word_off + i];
		for (int b = 0; b < 32; b++) {
			crc = (crc & 0x80000000U) ? ((crc << 1) ^ 0x04C11DB7U) : (crc << 1);
		}
	}
	g_crc32_dr = crc;
	return crc;
}

/* Helpers for building vectors, code slots, staged images, and Heatshrink bitstreams */

static void write_le32(uint8_t *p, uint32_t v) {
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
	p[2] = (uint8_t)((v >> 16) & 0xFFU);
	p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void install_bootloader(uint32_t msp, uint32_t reset) {
	uint8_t *bl_b = &g_upper_backing[3U * SIM_SECTOR_SIZE];
	uint8_t *bl_v = &g_upper_visible[3U * SIM_SECTOR_SIZE];
	write_le32(bl_b, msp);
	write_le32(bl_b + 4U, reset);
	memcpy(bl_v, bl_b, 8U);
}

static void stage_image(uint8_t tag, const uint8_t *payload, uint32_t len) {
	assert(len <= 3U * SIM_SECTOR_SIZE - 6U);
	memset(g_upper_backing, 0xFF, 3U * SIM_SECTOR_SIZE);
	g_upper_backing[0] = tag;
	g_upper_backing[1] = (uint8_t)((len >> 16) & 0xFFU);
	g_upper_backing[2] = (uint8_t)((len >> 8) & 0xFFU);
	g_upper_backing[3] = (uint8_t)(len & 0xFFU);
	uint16_t crc = crc16((unsigned char *)payload, len);
	g_upper_backing[4] = (uint8_t)(crc >> 8);
	g_upper_backing[5] = (uint8_t)(crc & 0xFFU);
	if (len > 0U) {
		memcpy(g_upper_backing + 6U, payload, len);
	}
	memcpy(g_upper_visible, g_upper_backing, 3U * SIM_SECTOR_SIZE);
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

/* Independent sliding-window Heatshrink (13, 5) reference decoder for fuzz cross-checking */
static bool ref_hs13_5_decode(const uint8_t *in, uint32_t in_len, uint8_t first8[8], uint32_t *out_len) {
	static uint8_t win[8192];
	memset(win, 0, sizeof(win));
	memset(first8, 0, 8U);

	uint32_t bit_pos = 0U;
	uint32_t total_bits = in_len * 8U;
	uint32_t out = 0U;

	while (bit_pos < total_bits) {
		uint8_t tag = (in[bit_pos >> 3] >> (7U - (bit_pos & 7U))) & 1U;
		bit_pos++;
		if (tag) {
			if (total_bits - bit_pos < 8U) {
				break;
			}
			uint8_t b = 0U;
			for (int i = 0; i < 8; i++) {
				b = (uint8_t)((b << 1) | ((in[bit_pos >> 3] >> (7U - (bit_pos & 7U))) & 1U));
				bit_pos++;
			}
			if (out >= SIM_LOWER_SIZE) {
				return false;
			}
			win[out & 8191U] = b;
			if (out < 8U) {
				first8[out] = b;
			}
			out++;
		} else {
			if (total_bits - bit_pos < 18U) {
				break;
			}
			uint32_t dist = 0U, count = 0U;
			for (int i = 0; i < 13; i++) {
				dist = (dist << 1) | ((in[bit_pos >> 3] >> (7U - (bit_pos & 7U))) & 1U);
				bit_pos++;
			}
			for (int i = 0; i < 5; i++) {
				count = (count << 1) | ((in[bit_pos >> 3] >> (7U - (bit_pos & 7U))) & 1U);
				bit_pos++;
			}
			dist += 1U;
			count += 1U;
			if (count > SIM_LOWER_SIZE - out) {
				return false;
			}
			for (uint32_t i = 0; i < count; i++) {
				uint8_t b = win[(out - dist) & 8191U];
				win[out & 8191U] = b;
				if (out < 8U) {
					first8[out] = b;
				}
				out++;
			}
		}
	}

	*out_len = out;
	return true;
}

static bool ref_valid_app_vectors(const uint8_t vec[8], uint32_t sz) {
	if (sz < 10U) {
		return false;
	}
	uint32_t msp = (uint32_t)vec[0] | ((uint32_t)vec[1] << 8) |
			((uint32_t)vec[2] << 16) | ((uint32_t)vec[3] << 24);
	uint32_t reset = (uint32_t)vec[4] | ((uint32_t)vec[5] << 8) |
			((uint32_t)vec[6] << 16) | ((uint32_t)vec[7] << 24);
	bool msp_ok = (msp & 3U) == 0U &&
			((msp > 0x20000000U && msp <= 0x20020000U) ||
			 (msp > 0x10000000U && msp <= 0x10010000U));
	uint32_t off = reset - SIM_LOWER_BASE;
	return msp_ok && (reset & 1U) != 0U && off >= 9U && off < sz;
}

static int run_jump_checked(void) {
	g_motor_released_single = false;
	g_usb_disconnected = false;
	g_usb_stopped = false;
	g_sd_stopped = false;
	g_iwdt_slowest = false;
	g_sys_disabled = false;
	g_expect_sys_disabled_on_reset = true;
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
	g_expect_sys_disabled_on_reset = false;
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

/* ---- Focused test cases ---- */

static void test_erase_new_app_sector_bounds(void) {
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

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		stub_pwr.CSR = (i & 1U) ? PWR_CSR_PVDO : 0U;
		g_erased_count = 0;
		g_clear_flag_calls = 0;
		g_lispif_stop_calls = 0;

		assert(flash_helper_erase_new_app(cases[i].size) == FLASH_COMPLETE);
		assert(g_lispif_stop_calls == 1U);
		assert(g_erased_count == cases[i].sectors);
		assert(g_clear_flag_calls == 1U);
		for (size_t s = 0; s < g_erased_count; s++) {
			assert(g_erased_sectors[s] == ((8U + s) << 3));
			assert(g_erased_vranges[s] == ((i & 1U) ? VoltageRange_2 : VoltageRange_3));
		}
		assert(g_flash_locked && g_sys_lock_depth == 0);
	}

	/* Sector 11 bootloader must remain untouched */
	assert(g_upper_backing[3U * SIM_SECTOR_SIZE + 3U] == 0x20U);
}

static void test_erase_cache_reset_and_stale_dcache(void) {
	reset_env();

	const uint32_t acr_states[] = {
		FLASH_ACR_PRFTEN | 5U | FLASH_ACR_ICEN | FLASH_ACR_DCEN,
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

	/* Stale D-cache behavioral check: write Sector 11 with DCEN on, erase Sector 11,
	 * and confirm both visible cache and physical backing reflect 0xFF and accept new bytes */
	stub_flash.ACR = FLASH_ACR_PRFTEN | 5U | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
	uint8_t old_bl[4] = { 0x11, 0x22, 0x33, 0x44 };
	uint8_t new_bl[4] = { 0x11, 0x99, 0x88, 0x77 };
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, old_bl, 4U) == FLASH_COMPLETE);
	assert(flash_helper_erase_bootloader() == FLASH_COMPLETE);
	assert(g_upper_visible[3U * SIM_SECTOR_SIZE] == 0xFFU);
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, new_bl, 4U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 4U);
	assert(memcmp(&g_upper_backing[3U * SIM_SECTOR_SIZE], new_bl, 4U) == 0);
}

static void test_erase_new_app_partial_fail_and_timeout(void) {
	reset_env();
	const uint32_t init_acr = FLASH_ACR_PRFTEN | 5U | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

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

static void test_write_new_app_bounds_and_partial_retry(void) {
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
	assert(memcmp(&g_upper_backing[64U], chunk, 3U) == 0);
	for (size_t i = 3U; i < 8U; i++) {
		assert(g_upper_backing[64U + i] == 0xFFU);
	}
	g_prog_fail_after = -1;
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(64U, chunk, 8U) == FLASH_COMPLETE);
	assert(g_prog_byte_calls == 5U); /* 3 matching bytes skipped, 5 remaining programmed */
	assert(g_last_ignore_ms == 100);
	assert(memcmp(&g_upper_backing[64U], chunk, 8U) == 0);
}

static void disarm_bootloader_during_wait(void) {
	bool saved = g_motor_release_ok;
	g_motor_release_ok = false;
	assert(flash_helper_erase_new_app(0U) == 100);
	g_motor_release_ok = saved;
}

static void test_bootloader_arming_and_two_pass_conflict(void) {
	reset_env();
	uint8_t buf[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };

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
		assert(g_upper_backing[3U * SIM_SECTOR_SIZE + i] == 0xFFU);
	}
	assert(g_upper_backing[3U * SIM_SECTOR_SIZE + 7U] == 0x88U);

	/* Locked write-side recheck: bootloader disarmed during motor wait rejects without writing */
	g_on_motor_wait = disarm_bootloader_during_wait;
	g_prog_byte_calls = 0;
	assert(flash_helper_write_new_app_data(3U * SIM_SECTOR_SIZE, buf, 4U) == FLASH_ERROR_OPERATION);
	assert(g_prog_byte_calls == 0U && g_flash_locked && g_sys_lock_depth == 0);
	assert(g_upper_backing[3U * SIM_SECTOR_SIZE] == 0xFFU);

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

static void test_nvm_bounds_and_wraparound(void) {
	reset_env();
	uint8_t out[8];
	uint8_t d1[4] = { 0xFE, 0xFF, 0xAA, 0xFF };

	assert(flash_helper_read_nvm(NULL, 4U, 0U) == false);
	assert(flash_helper_read_nvm(out, 1U, 0xFFFFFFFFU) == false);
	assert(flash_helper_read_nvm(out, 8U, SIM_SECTOR_SIZE - 4U) == false);
	assert(flash_helper_write_nvm(NULL, 4U, 0U) == false);
	assert(flash_helper_write_nvm(d1, 1U, 0xFFFFFFFFU) == false);
	assert(flash_helper_write_nvm(d1, 8U, SIM_SECTOR_SIZE - 4U) == false);
}

static void test_nvm_bootloader_guard_and_toctou(void) {
	reset_env();
	uint8_t out[8];
	uint8_t d1[4] = { 0xFE, 0xFF, 0xAA, 0xFF };
	uint8_t d2[4] = { 0xFC, 0xFF, 0xAA, 0x55 };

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

	/* Stale D-cache check on NVM wipe: wipe with DCEN=1, then immediately read back 0xFF */
	assert((stub_flash.ACR & FLASH_ACR_DCEN) != 0U);
	assert(flash_helper_wipe_nvm() == true);
	assert(flash_helper_read_nvm(out, 4U, 0U) == true);
	for (size_t i = 0U; i < 4U; i++) {
		assert(out[i] == 0xFFU);
	}
}

static void test_code_slot_bounds_and_erase_scan(void) {
	reset_env();
	uint8_t buf[4] = { 0xAA, 0xBB, 0xCC, 0xDD };

	/* Out-of-bounds indices rejected across all public code APIs before stopping LispBM */
	g_lispif_stop_calls = 0;
	assert(flash_helper_erase_code(-1) == FLASH_ERROR_OPERATION);
	assert(flash_helper_erase_code(3) == FLASH_ERROR_OPERATION);
	assert(g_lispif_stop_calls == 0U);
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

	const struct {
		int ind;
		uint32_t sector_off;
		uint16_t spl_sector;
		uint16_t flags;
		size_t expect_lisp_stops;
	} slots[3] = {
		{ CODE_IND_QML,        1U, FLASH_Sector_9,  0x1234U, 0U },
		{ CODE_IND_LISP,       2U, FLASH_Sector_10, 0x5678U, 1U },
		{ CODE_IND_LISP_CONST, 0U, FLASH_Sector_8,  0x9ABCU, 1U },
	};

	uint8_t payload[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	uint8_t image[24];

	for (size_t i = 0; i < 3U; i++) {
		int ind = slots[i].ind;
		uint8_t *slot_b = g_upper_backing + slots[i].sector_off * SIM_SECTOR_SIZE;
		uint8_t *slot_v = g_upper_visible + slots[i].sector_off * SIM_SECTOR_SIZE;

		/* Erase skips completely erased sector; lispif_stop() only called for non-QML slots */
		g_erased_count = 0;
		g_lispif_stop_calls = 0;
		assert(flash_helper_erase_code(ind) == FLASH_COMPLETE);
		assert(g_erased_count == 0U);
		assert(g_lispif_stop_calls == slots[i].expect_lisp_stops);

		/* Erase detects non-0xFF at the very last byte of the 128 KiB sector */
		slot_b[SIM_SECTOR_SIZE - 1U] = 0x7FU;
		slot_v[SIM_SECTOR_SIZE - 1U] = 0x7FU;
		g_lispif_stop_calls = 0;
		assert(flash_helper_erase_code(ind) == FLASH_COMPLETE);
		assert(g_erased_count == 1U && g_erased_sectors[0] == slots[i].spl_sector);
		assert(g_lispif_stop_calls == slots[i].expect_lisp_stops);

		/* Write valid image and verify identical-byte skip on re-write */
		build_code_slot_image(image, slots[i].flags, payload, sizeof(payload));
		assert(flash_helper_write_code(ind, 0U, image, sizeof(image)) == FLASH_COMPLETE);
		g_prog_byte_calls = 0;
		assert(flash_helper_write_code(ind, 0U, image, sizeof(image)) == FLASH_COMPLETE);
		assert(g_prog_byte_calls == 0U);

		assert(flash_helper_code_data_raw(ind) == slot_v);
		assert(flash_helper_code_data(ind) == slot_v + 8U);
		assert(flash_helper_code_size(ind) == sizeof(payload));
		assert(flash_helper_code_flags(ind) == slots[i].flags);
	}

	/* Stale D-cache check on code-slot erase with DCEN=1 */
	assert((stub_flash.ACR & FLASH_ACR_DCEN) != 0U);
	g_erased_count = 0;
	assert(flash_helper_erase_code(0) == FLASH_COMPLETE);
	assert(g_erased_count == 1U);
	assert(g_upper_visible[SIM_SECTOR_SIZE] == 0xFFU && g_upper_backing[SIM_SECTOR_SIZE] == 0xFFU);
	assert(flash_helper_code_data(0) == NULL);
	assert(flash_helper_code_size(0) == 0U);
	assert(flash_helper_code_flags(0) == 0U);
	g_erased_count = 0;
	assert(flash_helper_erase_code(0) == FLASH_COMPLETE);
	assert(g_erased_count == 0U);
}

static void test_code_checks_invalidation_on_ota(void) {
	reset_env();
	uint8_t payload[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	uint8_t image[24];
	build_code_slot_image(image, 0x1234U, payload, sizeof(payload));

	/* Prime cached valid code_checks[] for all 3 slots */
	for (int ind = 0; ind < 3; ind++) {
		assert(flash_helper_write_code(ind, 0U, image, sizeof(image)) == FLASH_COMPLETE);
		assert(flash_helper_code_data(ind) != NULL);
		assert(flash_helper_code_size(ind) == sizeof(payload));
	}

	/* flash_helper_erase_new_app() covering Sectors 8-10 invalidates cached code_checks[] */
	assert(flash_helper_erase_new_app(300000U) == FLASH_COMPLETE);
	for (int ind = 0; ind < 3; ind++) {
		assert(flash_helper_code_data(ind) == NULL);
		assert(flash_helper_code_size(ind) == 0U);
		assert(flash_helper_code_flags(ind) == 0U);
	}

	/* Re-populate slot 0, then verify OTA write into Sector 9 invalidates code_checks[] */
	assert(flash_helper_write_code(0, 0U, image, sizeof(image)) == FLASH_COMPLETE);
	assert(flash_helper_code_data(0) == g_upper_visible + SIM_SECTOR_SIZE + 8U);
	uint8_t zero = 0;
	assert(flash_helper_write_new_app_data(SIM_SECTOR_SIZE + 8U, &zero, 1U) == FLASH_COMPLETE);
	assert(flash_helper_code_data(0) == NULL);
	assert(flash_helper_code_size(0) == 0U);
	assert(flash_helper_code_flags(0) == 0U);
}

static void test_jump_bootloader_vector_validation(void) {
	reset_env();

	uint8_t raw_app[16] = {0};
	write_le32(raw_app, 0x20020000U);
	write_le32(raw_app + 4U, 0x08000009U);
	stage_image(0x00, raw_app, sizeof(raw_app));

	/* Missing bootloader -> refuses jump cleanly */
	assert(run_jump_checked() == 0 && !g_usb_stopped && !g_sys_disabled);

	/* Exact MSP & reset-vector boundary matrix for bootloader vectors (Sector 11) */
	const struct {
		uint32_t msp;
		uint32_t reset;
		bool valid;
	} bl_vecs[] = {
		{ 0x20000000U, 0x080E0009U, false }, /* bottom of SRAM (empty stack) */
		{ 0x20000004U, 0x080E0009U, true  }, /* lowest valid SRAM MSP */
		{ 0x20020000U, 0x080E0009U, true  }, /* top of 128 KiB SRAM */
		{ 0x20020004U, 0x080E0009U, false }, /* past SRAM */
		{ 0x10000000U, 0x080E0009U, false }, /* bottom of CCM */
		{ 0x10000004U, 0x080E0009U, true  }, /* lowest valid CCM MSP */
		{ 0x10010000U, 0x080E0009U, true  }, /* top of 64 KiB CCM */
		{ 0x10010004U, 0x080E0009U, false }, /* past CCM */
		{ 0x20010002U, 0x080E0009U, false }, /* in-range misaligned SRAM MSP */
		{ 0x10008002U, 0x080E0009U, false }, /* in-range misaligned CCM MSP */
		{ 0x20020000U, 0x080E000AU, false }, /* in-range even (non-Thumb) reset */
		{ 0x20020000U, 0x080E0008U, false }, /* non-Thumb reset at offset 8 */
		{ 0x20020000U, 0x080E0007U, false }, /* reset inside vector table */
		{ 0x20020000U, 0x080FFFFFU, true  }, /* last Thumb halfword in Sector 11 */
		{ 0x20020000U, 0x08100001U, false }, /* past Sector 11 */
	};
	for (size_t i = 0; i < sizeof(bl_vecs) / sizeof(bl_vecs[0]); i++) {
		install_bootloader(bl_vecs[i].msp, bl_vecs[i].reset);
		for (int n = 0; n < 8; n++) {
			stub_nvic.IABR[n] = 0xA5A50000U | (uint32_t)n;
			stub_nvic.ICER[n] = 0U;
		}
		stub_scb.ICSR = 0U;
		int r = run_jump_checked();
		if (bl_vecs[i].valid) {
			assert(r == 1 && g_jumped && g_jumped_msp == bl_vecs[i].msp && g_sys_disabled);
			assert(stub_scb.ICSR == SCB_ICSR_PENDSVCLR_Msk);
			for (int n = 0; n < 8; n++) {
				assert(stub_nvic.ICER[n] == stub_nvic.IABR[n]);
			}
		} else {
			assert(r == 0 && !g_usb_stopped && !g_sys_disabled);
		}
	}
}

static void test_jump_staged_header_and_crc_validation(void) {
	reset_env();
	install_bootloader(0x20020000U, 0x080E0181U);

	uint8_t raw_app[16] = {0};
	write_le32(raw_app, 0x20020000U);
	write_le32(raw_app + 4U, 0x08000009U);

	/* Exact app-size boundary: 9 B rejected, 10 B with reset=0x08000009 accepted */
	stage_image(0x00, raw_app, 9U);
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	stage_image(0x00, raw_app, 10U);
	assert(run_jump_checked() == 1 && g_jumped);

	/* Staged payload boundary: exact max 393,210 B (384 KiB - 6) accepted;
	 * 393,211 B with a VALID CRC16 over 393,211 B rejected by the size bound itself */
	static uint8_t max_raw[3U * SIM_SECTOR_SIZE - 6U];
	memset(max_raw, 0x00, sizeof(max_raw));
	write_le32(max_raw, 0x20020000U);
	write_le32(max_raw + 4U, 0x08000000U + (uint32_t)sizeof(max_raw) - 1U);
	stage_image(0x00, max_raw, sizeof(max_raw));
	assert(run_jump_checked() == 1 && g_jumped);
	g_upper_backing[1] = g_upper_visible[1] = (uint8_t)((393211U >> 16) & 0xFFU);
	g_upper_backing[2] = g_upper_visible[2] = (uint8_t)((393211U >> 8) & 0xFFU);
	g_upper_backing[3] = g_upper_visible[3] = (uint8_t)(393211U & 0xFFU);
	uint16_t over_crc = crc16((unsigned char *)(g_upper_backing + 6U), 393211U);
	g_upper_backing[4] = g_upper_visible[4] = (uint8_t)(over_crc >> 8);
	g_upper_backing[5] = g_upper_visible[5] = (uint8_t)(over_crc & 0xFFU);
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* Bad tag, zero length, bad CRC, truncated uncompressed image -> refused */
	stage_image(0x01, raw_app, sizeof(raw_app));
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	stage_image(0x00, raw_app, 0U);
	assert(run_jump_checked() == 0 && !g_usb_stopped);
	stage_image(0x00, raw_app, sizeof(raw_app));
	g_upper_backing[5] ^= 0x01U;
	g_upper_visible[5] ^= 0x01U;
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	uint8_t trunc_app[8];
	write_le32(trunc_app, 0x20000800U);
	write_le32(trunc_app + 4U, 0x08000181U);
	stage_image(0x00, trunc_app, sizeof(trunc_app));
	assert(run_jump_checked() == 0 && !g_usb_stopped);
}

static void corrupt_bootloader_callback(void) {
	memset(&g_upper_backing[3U * SIM_SECTOR_SIZE], 0xFF, 8U);
	memset(&g_upper_visible[3U * SIM_SECTOR_SIZE], 0xFF, 8U);
}

static void corrupt_staged_callback(void) {
	g_upper_backing[6U] ^= 0xFFU;
	g_upper_visible[6U] ^= 0xFFU;
}

static void test_jump_teardown_toctou_reset(void) {
	reset_env();
	install_bootloader(0x20020000U, 0x080E0181U);

	uint8_t raw_app[16] = {0};
	write_le32(raw_app, 0x20020000U);
	write_le32(raw_app + 4U, 0x08000009U);

	stage_image(0x00, raw_app, sizeof(raw_app));
	g_on_sd_stop = corrupt_bootloader_callback;
	assert(run_jump_checked() == 2 && g_reset_called && !g_jumped);
	g_on_sd_stop = NULL;

	install_bootloader(0x20020000U, 0x080E0181U);
	stage_image(0x00, raw_app, sizeof(raw_app));
	g_on_sd_stop = corrupt_staged_callback;
	assert(run_jump_checked() == 2 && g_reset_called && !g_jumped);
	g_on_sd_stop = NULL;
}

static void test_jump_heatshrink_edges_and_mismatch(void) {
	reset_env();
	install_bootloader(0x20020000U, 0x080E0181U);

	static uint8_t hs_buf[98304];
	bit_writer_t bw;

	/* 1. neg_off > sz in first 8 bytes (emits 0x00) + exact 512 KiB accepted */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	bw_backref(&bw, 13, 5, 5, 2);
	bw_lit(&bw, 0x02);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x81);
	bw_lit(&bw, 0x01);
	bw_backref(&bw, 13, 5, 6, 1);
	bw_lit(&bw, 0x08);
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

	/* 2b. 512 KiB + 1 via backref -> rejected */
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
	bw_backref(&bw, 13, 5, 1, 25);
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 2c. Backref crossing the 8-byte vector boundary */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x08);
	bw_lit(&bw, 0x00);
	bw_lit(&bw, 0x20);
	bw_lit(&bw, 0x09);
	bw_lit(&bw, 0x08);
	bw_backref(&bw, 13, 5, 6, 32);
	for (uint32_t i = 0; i < 64U; i++) {
		bw_backref(&bw, 13, 5, 1, 32);
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 1 && g_jumped);

	/* 3. Truncated compressed image whose reset vector points past expanded size -> rejected */
	uint8_t trunc_app[8];
	write_le32(trunc_app, 0x20000800U);
	write_le32(trunc_app + 4U, 0x08000181U);
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	for (size_t i = 0; i < sizeof(trunc_app); i++) {
		bw_lit(&bw, trunc_app[i]);
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);

	/* 4a. Mismatched Heatshrink (13, 6) backref inside vector table -> 1-bit desync corrupts vectors */
	bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
	bw_lit(&bw, 0x00);
	bw_backref(&bw, 13, 6, 1, 1);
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
	for (uint32_t i = 0; i < 16500U; i++) {
		bw_backref(&bw, 13, 6, 1, 1);
		bw_lit(&bw, 0xFF);
		bw_lit(&bw, 0xFF);
	}
	stage_image(0xCC, hs_buf, bw_bytes(&bw));
	assert(run_jump_checked() == 0 && !g_usb_stopped);
}

static void test_jump_heatshrink_differential_fuzz(void) {
	reset_env();
	install_bootloader(0x20020000U, 0x080E0181U);

	static uint8_t hs_buf[4096];
	bit_writer_t bw;
	uint32_t rng = 0x12345678U;
	size_t fuzz_accepted = 0;
	size_t fuzz_rejected = 0;

	for (uint32_t tc = 0; tc < 1200U; tc++) {
		bw = (bit_writer_t){ hs_buf, sizeof(hs_buf), 0 };
		uint32_t tokens = 1U + (tc % 24U);
		if ((tc & 3U) == 0U) {
			uint8_t v[8];
			write_le32(v, (tc & 4U) ? 0x10008000U : 0x20010000U);
			write_le32(v + 4U, 0x08000000U + ((tc % 40U) * 2U) + 1U);
			for (int k = 0; k < 8; k++) {
				rng = rng * 1664525U + 1013904223U;
				if (k > 0 && v[k] == v[k - 1] && (rng & 1U)) {
					bw_backref(&bw, 13, 5, 1U, 1U);
				} else {
					bw_lit(&bw, v[k]);
				}
			}
		}
		for (uint32_t t = 0; t < tokens; t++) {
			rng = rng * 1664525U + 1013904223U;
			if ((rng >> 31) != 0U) {
				bw_lit(&bw, (uint8_t)(rng >> 16));
			} else {
				uint32_t dist = ((rng >> 8) & 15U) + 1U;
				uint32_t cnt = ((rng >> 3) & 31U) + 1U;
				bw_backref(&bw, 13, 5, dist, cnt);
			}
		}
		uint32_t clen = bw_bytes(&bw);
		if (clen == 0U) {
			continue;
		}
		uint8_t ref_vec[8];
		uint32_t ref_len = 0U;
		bool ref_ok = ref_hs13_5_decode(hs_buf, clen, ref_vec, &ref_len) &&
				ref_valid_app_vectors(ref_vec, ref_len);

		stage_image(0xCC, hs_buf, clen);
		int r = run_jump_checked();
		assert(r == (ref_ok ? 1 : 0));
		if (ref_ok) {
			fuzz_accepted++;
		} else {
			fuzz_rejected++;
		}
	}
	assert(fuzz_accepted > 100U && fuzz_rejected > 100U);
}

static void test_get_sector_address(void) {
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
}

static void test_verify_flash_memory_and_chunks(void) {
	reset_env();

	/* Populate deterministic application image in lower 512 KiB (leave crcinfo words erased) */
	for (uint32_t i = 0; i < (SIM_LOWER_SIZE / 4U) - 4U; i++) {
		g_lower_flash_words[i] = 0xA5000000U ^ (i * 2654435761U);
	}
	uint32_t crcinfo_idx = (SIM_CRCINFO_BASE - SIM_LOWER_BASE) / 4U;
	g_lower_flash_words[crcinfo_idx + 0U] = 0xFFFFFFFFU;
	g_lower_flash_words[crcinfo_idx + 1U] = 0xFFFFFFFFU;

	/* verify_flash_memory: blank flag -> programs flag + real STM32 CRC-32, then NVIC_SystemReset */
	g_crc32_calls = 0;
	g_crc32_resets = 0;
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
	assert(g_lower_flash_words[crcinfo_idx + 0U] == 0x00000000U);
	uint32_t stored_crc = flash_helper_app_crc();
	/* Independently computed STM32F4 CRC-32 (0x04C11DB7) for this deterministic lower-flash fixture */
	assert(stored_crc == 0x13C9D07EU);

	/* Re-running verify_flash_memory() over full image + stored CRC yields exact hardware CRC == 0 */
	g_crc32_calls = 0;
	g_crc32_resets = 0;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_NONE);
	assert(g_crc32_resets == 1 && g_crc32_calls == 2);
	assert(g_crc32_ptrs[0] == 0x08000000U && g_crc32_lens[0] == 4096U);
	assert(g_crc32_ptrs[1] == 0x0800C000U && g_crc32_lens[1] == 118782U); /* APP_SIZE / 4 */

	/* Mutating EEPROM Sectors 1-2 (0x08004000..0x0800BFFF) must NOT affect either verifier */
	g_lower_flash_words[4096U] ^= 0xDEADBEEFU;
	g_lower_flash_words[12287U] ^= 0xCAFEBABEU;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_NONE);

	/* verify_flash_memory_chunk: full 480-chunk walk matches full verifier (CRC == 0) */
	g_crc32_resets = 0;
	g_crc32_calls = 0;
	for (int i = 0; i < 480; i++) {
		assert(flash_helper_verify_flash_memory_chunk() == FAULT_CODE_NONE);
	}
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

	/* Flip 1 bit in Sector 0 -> BOTH full and chunked verifiers detect corruption */
	g_lower_flash_words[123U] ^= 1U;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	uint32_t last_res = FAULT_CODE_NONE;
	for (int i = 0; i < 480; i++) {
		last_res = flash_helper_verify_flash_memory_chunk();
		if (i < 479) {
			assert(last_res == FAULT_CODE_NONE);
		}
	}
	assert(last_res == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_crc32_resets == 3);
	g_lower_flash_words[123U] ^= 1U;

	/* Flip 1 bit in Sector 7 (last word before crcinfo) -> BOTH verifiers detect corruption */
	g_lower_flash_words[131067U] ^= 0x80000000U;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	for (int i = 0; i < 480; i++) {
		last_res = flash_helper_verify_flash_memory_chunk();
	}
	assert(last_res == FAULT_CODE_FLASH_CORRUPTION);
	g_lower_flash_words[131067U] ^= 0x80000000U;

	/* verify_flash_memory: failure on first FLASH_ProgramWord -> locks flash, no reset */
	g_lower_flash_words[crcinfo_idx + 0U] = 0xFFFFFFFFU;
	g_lower_flash_words[crcinfo_idx + 1U] = 0xFFFFFFFFU;
	g_reset_called = false;
	g_prog_word_calls = 0;
	g_prog_word_status = FLASH_ERROR_PROGRAM;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_flash_locked && !g_reset_called && g_lower_flash_words[crcinfo_idx] == 0xFFFFFFFFU);
	g_prog_word_status = FLASH_COMPLETE;

	/* verify_flash_memory: failure on second FLASH_ProgramWord -> flag written, CRC erased, locked, no reset */
	g_lower_flash_words[crcinfo_idx + 0U] = 0xFFFFFFFFU;
	g_lower_flash_words[crcinfo_idx + 1U] = 0xFFFFFFFFU;
	g_reset_called = false;
	g_prog_word_calls = 0;
	g_prog_word_fail_after = 1;
	assert(flash_helper_verify_flash_memory() == FAULT_CODE_FLASH_CORRUPTION);
	assert(g_flash_locked && !g_reset_called);
	assert(g_lower_flash_words[crcinfo_idx + 0U] == 0x00000000U);
	assert(g_lower_flash_words[crcinfo_idx + 1U] == 0xFFFFFFFFU);
	g_prog_word_fail_after = -1;
}

typedef struct {
	const char *name;
	void (*fn)(void);
} test_case_t;

static const test_case_t g_tests[] = {
	{ "erase_new_app_sector_bounds",              test_erase_new_app_sector_bounds },
	{ "erase_cache_reset_and_stale_dcache",       test_erase_cache_reset_and_stale_dcache },
	{ "erase_new_app_partial_fail_and_timeout",   test_erase_new_app_partial_fail_and_timeout },
	{ "write_new_app_bounds_and_partial_retry",   test_write_new_app_bounds_and_partial_retry },
	{ "bootloader_arming_and_two_pass_conflict",  test_bootloader_arming_and_two_pass_conflict },
	{ "nvm_bounds_and_wraparound",                test_nvm_bounds_and_wraparound },
	{ "nvm_bootloader_guard_and_toctou",          test_nvm_bootloader_guard_and_toctou },
	{ "code_slot_bounds_and_erase_scan",          test_code_slot_bounds_and_erase_scan },
	{ "code_checks_invalidation_on_ota",          test_code_checks_invalidation_on_ota },
	{ "jump_bootloader_vector_validation",        test_jump_bootloader_vector_validation },
	{ "jump_staged_header_and_crc_validation",    test_jump_staged_header_and_crc_validation },
	{ "jump_teardown_toctou_reset",               test_jump_teardown_toctou_reset },
	{ "jump_heatshrink_edges_and_mismatch",       test_jump_heatshrink_edges_and_mismatch },
	{ "jump_heatshrink_differential_fuzz",        test_jump_heatshrink_differential_fuzz },
	{ "get_sector_address",                       test_get_sector_address },
	{ "verify_flash_memory_and_chunks",           test_verify_flash_memory_and_chunks },
};

static int run_isolated_case(const test_case_t *tc) {
	int pipefd[2];
	assert(pipe(pipefd) == 0);
	fflush(stdout);
	fflush(stderr);
	pid_t pid = fork();
	assert(pid >= 0);
	if (pid == 0) {
		close(pipefd[0]);
		dup2(pipefd[1], STDERR_FILENO);
		close(pipefd[1]);
		tc->fn();
		_exit(0);
	}
	close(pipefd[1]);
	char errbuf[256];
	ssize_t n = read(pipefd[0], errbuf, sizeof(errbuf) - 1U);
	close(pipefd[0]);
	if (n < 0) {
		n = 0;
	}
	errbuf[n] = '\0';
	for (ssize_t i = 0; i < n; i++) {
		if (errbuf[i] == '\n' || errbuf[i] == '\r') {
			errbuf[i] = ' ';
		}
	}
	int status = 0;
	assert(waitpid(pid, &status, 0) == pid);
	if (WIFEXITED(status) && WEXITSTATUS(status) == 0) {
		printf("  PASS  %s\n", tc->name);
		return 0;
	}
	if (WIFSIGNALED(status)) {
		printf("  FAIL  %-44s (sig %d) %s\n", tc->name, WTERMSIG(status), errbuf);
	} else {
		printf("  FAIL  %-44s (exit %d) %s\n", tc->name, WEXITSTATUS(status), errbuf);
	}
	return 1;
}

int main(int argc, char **argv) {
	bool report_mode = false;
	const char *filter = NULL;
	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--report") == 0) {
			report_mode = true;
		} else {
			filter = argv[i];
		}
	}

	size_t total = 0;
	size_t failed = 0;
	for (size_t i = 0; i < sizeof(g_tests) / sizeof(g_tests[0]); i++) {
		if (filter && strstr(g_tests[i].name, filter) == NULL) {
			continue;
		}
		total++;
		if (report_mode) {
			failed += (size_t)run_isolated_case(&g_tests[i]);
		} else {
			g_tests[i].fn();
		}
	}

	if (report_mode) {
		printf("%zu/%zu passed (%zu failed).\n", total - failed, total, failed);
		return failed ? 1 : 0;
	}
	printf("All %zu flash_helper tests passed.\n", total);
	return 0;
}
