/*
 * Host integration tests compiling real conf_general.c + real driver/eeprom.c
 * against a 32 KB NOR flash simulator (1 -> 0 programming, sector erases).
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "commands.h"
#include "conf_general.h"
#include "confgenerator.h"
#include "eeprom.h"
#include "encoder/encoder.h"
#include "flash_helper.h"
#include "mc_interface.h"
#include "mcpwm_foc.h"
#include "mempools.h"
#include "terminal.h"
#include "timeout.h"

PWR_TypeDef test_pwr = { 0 };
TIM_TypeDef test_tim5 = { 0 };
mock_flash_regs_t mock_flash_regs = { FLASH_ACR_DCEN };
volatile uint16_t ADC_Value[HW_ADC_CHANNELS] = { 0 };

static uint8_t g_flash[2U * PAGE_SIZE];
static bool g_flash_unlocked = false;
static bool g_motor_release_ok = true;
static int32_t g_fail_after_programs = -1;
static uint32_t g_program_calls = 0;
static uint32_t g_erase_calls = 0;
static uint32_t g_maintenance_entries = 0;
static uint32_t g_flash_unlock_calls = 0;
static uint32_t g_nor_violations = 0;
static uint32_t g_oob_errors = 0;
static uint32_t g_dcache_active_flash_ops = 0;
static uint32_t g_dcache_reset_calls = 0;
static mc_configuration g_mcconf_pool_buf;
static bool g_mcconf_pool_in_use = false;
static bool g_mcconf_pool_exhausted = false;
static void (*g_on_motor_release_wait)(void) = NULL;

static int g_failures = 0;
#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		g_failures++; \
	} \
} while (0)

static bool flash_addr_to_offset(uint32_t addr, uint32_t size, uint32_t *off_out) {
	if (addr < EEPROM_START_ADDRESS) {
		return false;
	}
	uint32_t off = addr - EEPROM_START_ADDRESS;
	if (off + size > sizeof(g_flash)) {
		return false;
	}
	*off_out = off;
	return true;
}

uint16_t test_flash_read16(uint32_t addr) {
	uint32_t off = 0;
	if (!flash_addr_to_offset(addr, 2U, &off) || (off & 1U) != 0U) {
		g_oob_errors++;
		return 0xFFFFU;
	}
	uint16_t v = 0;
	memcpy(&v, &g_flash[off], sizeof(v));
	return v;
}

uint32_t test_flash_read32(uint32_t addr) {
	uint32_t off = 0;
	if (!flash_addr_to_offset(addr, 4U, &off) || (off & 3U) != 0U) {
		g_oob_errors++;
		return 0xFFFFFFFFU;
	}
	uint32_t v = 0;
	memcpy(&v, &g_flash[off], sizeof(v));
	return v;
}

uint8_t *flash_helper_get_sector_address(uint32_t fsector) {
	if (fsector == FLASH_Sector_1) {
		return &g_flash[0];
	}
	if (fsector == FLASH_Sector_2) {
		return &g_flash[PAGE_SIZE];
	}
	g_oob_errors++;
	return NULL;
}

void chMtxLock(mutex_t *mp) {
	pthread_mutex_lock(&mp->mtx);
	mp->locked = 1;
}

void chMtxUnlock(mutex_t *mp) {
	mp->locked = 0;
	pthread_mutex_unlock(&mp->mtx);
}

void mc_interface_ignore_input_both(int time_ms) {
	(void)time_ms;
}

void mc_interface_release_motor_override_both(void) {
	g_maintenance_entries++;
}

bool mc_interface_wait_for_motor_release_both(float timeout) {
	(void)timeout;
	if (g_on_motor_release_wait != NULL) {
		void (*cb)(void) = g_on_motor_release_wait;
		g_on_motor_release_wait = NULL;
		cb();
	}
	return g_motor_release_ok;
}

void utils_sys_lock_cnt(void) {}
void utils_sys_unlock_cnt(void) {}
void timeout_configure_IWDT_slowest(void) {}
void timeout_configure_IWDT(void) {}

static mutex_t g_flash_mtx = { PTHREAD_MUTEX_INITIALIZER, 0 };

bool timeout_flash_lock(void) {
	chMtxLock(&g_flash_mtx);
	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();
	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		chMtxUnlock(&g_flash_mtx);
		return false;
	}
	timeout_configure_IWDT_slowest();
	utils_sys_lock_cnt();
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
			FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	return true;
}

void timeout_flash_unlock(int ignore_ms) {
	FLASH_Lock();
	mc_interface_ignore_input_both(ignore_ms);
	utils_sys_unlock_cnt();
	timeout_configure_IWDT();
	chMtxUnlock(&g_flash_mtx);
}

void FLASH_Unlock(void) {
	g_flash_unlocked = true;
	g_flash_unlock_calls++;
}

void FLASH_Lock(void) {
	g_flash_unlocked = false;
}

void FLASH_ClearFlag(uint32_t flags) {
	(void)flags;
}

void FLASH_DataCacheCmd(FunctionalState NewState) {
	if (NewState == ENABLE) {
		mock_flash_regs.ACR |= FLASH_ACR_DCEN;
	} else {
		mock_flash_regs.ACR &= ~FLASH_ACR_DCEN;
	}
}

void FLASH_DataCacheReset(void) {
	mock_flash_regs.ACR |= FLASH_ACR_DCRST;
	g_dcache_reset_calls++;
}

FLASH_Status FLASH_EraseSector(uint32_t FLASH_Sector, uint8_t VoltageRange) {
	(void)VoltageRange;
	if ((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U) {
		g_dcache_active_flash_ops++;
	}
	if (!g_flash_unlocked) {
		g_nor_violations++;
		return FLASH_ERROR_WRP;
	}
	uint8_t *base = flash_helper_get_sector_address(FLASH_Sector);
	if (base == NULL) {
		return FLASH_ERROR_OPERATION;
	}
	memset(base, 0xFF, PAGE_SIZE);
	g_erase_calls++;
	return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramHalfWord(uint32_t Address, uint16_t Data) {
	if ((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U) {
		g_dcache_active_flash_ops++;
	}
	if (!g_flash_unlocked) {
		g_nor_violations++;
		return FLASH_ERROR_WRP;
	}
	if (g_fail_after_programs == 0) {
		return FLASH_ERROR_PROGRAM;
	}
	if (g_fail_after_programs > 0) {
		g_fail_after_programs--;
	}
	uint32_t off = 0;
	if (!flash_addr_to_offset(Address, 2U, &off) || (off & 1U) != 0U) {
		g_oob_errors++;
		return FLASH_ERROR_PGA;
	}
	uint16_t cur = 0;
	memcpy(&cur, &g_flash[off], sizeof(cur));
	if ((cur & Data) != Data) {
		g_nor_violations++;
		return FLASH_ERROR_PROGRAM;
	}
	uint16_t next = (uint16_t)(cur & Data);
	memcpy(&g_flash[off], &next, sizeof(next));
	g_program_calls++;
	return FLASH_COMPLETE;
}

/* Unused conf_general.c dependencies satisfied for linker cleanliness if referenced */
unsigned short app_calc_crc(app_configuration *conf) {
	unsigned short crc_old = conf->crc;
	conf->crc = 0;
	const uint8_t *bytes = (const uint8_t *)conf;
	uint16_t crc = 0xFFFFU;
	for (size_t i = 0; i < sizeof(*conf); i++) {
		crc ^= (uint16_t)bytes[i] << 8;
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
		}
	}
	conf->crc = crc_old;
	return crc;
}
unsigned mc_interface_calc_crc(mc_configuration *conf, bool is_motor_2) {
	(void)is_motor_2;
	unsigned short crc_old = conf->crc;
	conf->crc = 0;
	const uint8_t *bytes = (const uint8_t *)conf;
	uint16_t crc = 0xFFFFU;
	for (size_t i = 0; i < sizeof(*conf); i++) {
		crc ^= (uint16_t)bytes[i] << 8;
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
		}
	}
	conf->crc = crc_old;
	return crc;
}
void confgenerator_set_defaults_appconf(app_configuration *conf) { memset(conf, 0, sizeof(*conf)); }
void confgenerator_set_defaults_mcconf(mc_configuration *conf) { memset(conf, 0, sizeof(*conf)); }
void terminal_add_fault_data(fault_data *data) { (void)data; }
app_configuration *mempools_alloc_appconf(void) { return NULL; }
void mempools_free_appconf(app_configuration *conf) { (void)conf; }
mc_configuration *mempools_alloc_mcconf(void) {
	if (g_mcconf_pool_exhausted || g_mcconf_pool_in_use) {
		return NULL;
	}
	g_mcconf_pool_in_use = true;
	return &g_mcconf_pool_buf;
}
void mempools_free_mcconf(mc_configuration *conf) {
	if (conf == &g_mcconf_pool_buf) {
		g_mcconf_pool_in_use = false;
	}
}
void timeout_configure(systime_t timeout, float brake_current, KILL_SW_MODE kill_sw_mode) {
	(void)timeout; (void)brake_current; (void)kill_sw_mode;
}
void timeout_reset(void) {}
systime_t timeout_get_timeout_msec(void) { return 0; }
float timeout_get_brake_current(void) { return 0.0f; }
KILL_SW_MODE timeout_get_kill_sw_mode(void) { return KILL_SW_MODE_DISABLED; }
void mcpwm_foc_stop_pwm(bool is_second_motor) { (void)is_second_motor; }
void mcpwm_foc_set_current(float current) { (void)current; }
float mcpwm_foc_get_duty_cycle_now(void) { return 0.0f; }
float mcpwm_foc_get_rpm_faster(void) { return 0.0f; }
float mcpwm_foc_get_id(void) { return 0.0f; }
float mcpwm_foc_get_iq(void) { return 0.0f; }
float mcpwm_foc_get_phase_observer(void) { return 0.0f; }
float mcpwm_foc_get_phase_bemf(void) { return 0.0f; }
float mcpwm_foc_get_vd(void) { return 0.0f; }
float mcpwm_foc_get_vq(void) { return 0.0f; }
int mcpwm_foc_encoder_detect(float current, bool print, float *offset, float *ratio, bool *inverted) {
	(void)current; (void)print; (void)offset; (void)ratio; (void)inverted; return 0;
}
int mcpwm_foc_hall_detect(float current, uint8_t *hall_table, bool *result) {
	(void)current; (void)hall_table; (void)result; return 0;
}
void mcpwm_reset_hall_detect_table(void) {}
int mcpwm_get_hall_detect_result(int8_t *table) { (void)table; return 0; }
float mcpwm_read_reset_avg_cycle_integrator(void) { return 0.0f; }
int mc_interface_get_motor_thread(void) { return 1; }
const volatile mc_configuration *mc_interface_get_configuration(void) { return NULL; }
void mc_interface_set_configuration(mc_configuration *configuration) { (void)configuration; }
void mc_interface_lock(void) {}
void mc_interface_unlock(void) {}
void mc_interface_lock_override_once(void) {}
mc_fault_code mc_interface_get_fault(void) { return FAULT_CODE_NONE; }
void mc_interface_set_duty(float dutyCycle) { (void)dutyCycle; }
void mc_interface_set_current(float current) { (void)current; }
void mc_interface_set_openloop_current(float current, float rpm) { (void)current; (void)rpm; }
void mc_interface_set_openloop_phase(float current, float phase) { (void)current; (void)phase; }
void mc_interface_release_motor(void) {}
bool mc_interface_wait_for_motor_release(float timeout) { (void)timeout; return true; }
float mc_interface_get_duty_cycle_now(void) { return 0.0f; }
float mc_interface_get_rpm(void) { return 0.0f; }
float mc_interface_get_tot_current(void) { return 0.0f; }
int mc_interface_get_tachometer_value(bool reset) { (void)reset; return 0; }
void commands_send_mcconf(COMM_PACKET_ID packet_id, mc_configuration *mcconf,
		void(*reply_func)(unsigned char *data, unsigned int len)) {
	(void)packet_id; (void)mcconf; (void)reply_func;
}
float encoder_read_deg(void) { return 0.0f; }

static void sim_reset_all(void) {
	memset(g_flash, 0xFF, sizeof(g_flash));
	memset((void *)&g_backup, 0, sizeof(g_backup));
	g_flash_unlocked = false;
	g_motor_release_ok = true;
	g_fail_after_programs = -1;
	g_program_calls = 0;
	g_erase_calls = 0;
	g_maintenance_entries = 0;
	g_flash_unlock_calls = 0;
	g_nor_violations = 0;
	g_oob_errors = 0;
	g_dcache_active_flash_ops = 0;
	g_dcache_reset_calls = 0;
	g_mcconf_pool_in_use = false;
	g_mcconf_pool_exhausted = false;
	g_on_motor_release_wait = NULL;
	mock_flash_regs.ACR = FLASH_ACR_DCEN;
	conf_general_init();
	CHECK(g_dcache_active_flash_ops == 0U, "conf_general_init ran flash ops with D-cache active");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U, "conf_general_init must restore D-cache");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCRST) == 0U, "conf_general_init must clear DCRST");
	g_program_calls = 0;
	g_erase_calls = 0;
	g_maintenance_entries = 0;
	g_dcache_reset_calls = 0;
	g_flash_unlock_calls = 0;
}

static void write_raw_slot(uint16_t page, uint32_t slot_idx, uint16_t data, uint16_t virt) {
	uint32_t off = (uint32_t)page * PAGE_SIZE + 4U + slot_idx * 4U;
	memcpy(&g_flash[off], &data, sizeof(data));
	memcpy(&g_flash[off + 2U], &virt, sizeof(virt));
}

static void write_raw_header(uint16_t page, uint16_t status) {
	uint32_t off = (uint32_t)page * PAGE_SIZE;
	memcpy(&g_flash[off], &status, sizeof(status));
}

static void test_pending_transfer_does_not_skip_noop(void) {
	sim_reset_all();

	eeprom_var v;
	v.as_u32 = 0x11112222U;
	CHECK(conf_general_store_eeprom_var_custom(&v, 0), "initial store failed");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE, "expected PAGE0 valid");

	/* Simulate an interrupted legacy transfer that wrote 0xAAAA to custom var 0 hi
	 * halfword (VA 4000) in PAGE1 (RECEIVE_DATA) before losing power. */
	write_raw_header(PAGE1, RECEIVE_DATA);
	write_raw_slot(PAGE1, 0U, 0xAAAAU, 4000U);
	CHECK(EE_HasPendingTransfer(), "expected pending transfer");
	CHECK(conf_general_eeprom_free_slots() == 0U, "pending transfer must report 0 free slots");

	/* Writing 0x11112222 matches stale PAGE0 (VALID_PAGE) but differs from PAGE1
	 * (RECEIVE_DATA = 0xAAAA2222). Must NOT short-circuit as a no-op! */
	CHECK(conf_general_store_eeprom_var_custom(&v, 0), "store during pending transfer failed");
	CHECK(!EE_HasPendingTransfer(), "pending transfer should be recovered");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == VALID_PAGE, "PAGE1 should become VALID_PAGE");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == ERASED, "PAGE0 should be erased");

	eeprom_var out = { 0 };
	CHECK(conf_general_read_eeprom_var_custom(&out, 0), "readback failed");
	CHECK(out.as_u32 == 0x11112222U, "got 0x%08x instead of 0x11112222", out.as_u32);
	CHECK(g_nor_violations == 0U && g_oob_errors == 0U, "flash physics violation");
}

static void test_pending_transfer_recomputes_reservation_and_compacts(void) {
	sim_reset_all();

	eeprom_var v;
	v.as_u32 = 0x11112222U;
	CHECK(conf_general_store_eeprom_var_custom(&v, 0), "initial store failed");

	/* Seed PAGE1 (RECEIVE_DATA) with triggering VA 4000 = 0xAAAA and enough
	 * unmapped dummy records (VA 0x7000) so after EE_RecoverPageTransfer copies
	 * the remaining live vars from PAGE0, PAGE1 has exactly 1 free slot left. */
	uint32_t live_other_vars = (sizeof(backup_data) / 2U) + 1U; /* backup_data + VA 4001 */
	uint32_t dummy_slots = EE_TOTAL_SLOTS - 1U - live_other_vars - 1U;
	write_raw_header(PAGE1, RECEIVE_DATA);
	write_raw_slot(PAGE1, 0U, 0xAAAAU, 4000U);
	for (uint32_t i = 0; i < dummy_slots; i++) {
		write_raw_slot(PAGE1, 1U + i, 0x1234U, 0x7000U);
	}

	/* Store 0x11119999: vs stale PAGE0 only 1 halfword changed (lo 0x2222->0x9999),
	 * but vs recovered PAGE1 BOTH halfwords differ (hi 0xAAAA->0x1111, lo 0x2222->0x9999).
	 * Because recovered PAGE1 has only 1 free slot, reservation MUST recompute
	 * needed=2 after recovery and compact upfront into PAGE0. */
	v.as_u32 = 0x11119999U;
	CHECK(conf_general_store_eeprom_var_custom(&v, 0),
			"store failed due to stale pre-recovery reservation count");
	CHECK(!EE_HasPendingTransfer(), "pending transfer must be cleared");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE,
			"expected compaction back into PAGE0");

	eeprom_var out = { 0 };
	CHECK(conf_general_read_eeprom_var_custom(&out, 0), "readback failed");
	CHECK(out.as_u32 == 0x11119999U, "got 0x%08x instead of 0x11119999", out.as_u32);
	CHECK(g_nor_violations == 0U && g_oob_errors == 0U, "flash physics violation");
}

static void test_pending_transfer_matching_receiver_avoids_extra_writes(void) {
	sim_reset_all();

	eeprom_var v;
	v.as_u32 = 0x11112222U;
	CHECK(conf_general_store_eeprom_var_custom(&v, 0), "initial store failed");

	write_raw_header(PAGE1, RECEIVE_DATA);
	write_raw_slot(PAGE1, 0U, 0xAAAAU, 4000U);

	/* Storing 0xAAAA2222 matches what PAGE1 will hold after recovery.
	 * Recovery should heal PAGE1 -> VALID_PAGE without appending extra slots
	 * or triggering an unnecessary compaction into PAGE0. */
	v.as_u32 = 0xAAAA2222U;
	uint32_t erases_before = g_erase_calls;
	uint32_t expected_live = (sizeof(backup_data) / 2U) + 2U;
	CHECK(conf_general_store_eeprom_var_custom(&v, 0), "store failed");
	CHECK(g_erase_calls == erases_before + 1U, "expected exactly 1 erase (old PAGE0)");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == VALID_PAGE, "PAGE1 must be VALID_PAGE");
	CHECK(conf_general_eeprom_free_slots() == EE_TOTAL_SLOTS - expected_live,
			"expected no redundant slot appends (free=%u)", conf_general_eeprom_free_slots());

	eeprom_var out = { 0 };
	CHECK(conf_general_read_eeprom_var_custom(&out, 0), "readback failed");
	CHECK(out.as_u32 == 0xAAAA2222U, "got 0x%08x instead of 0xAAAA2222", out.as_u32);
}

static void test_unchanged_preflight_skips_maintenance(void) {
	sim_reset_all();

	eeprom_var v;
	v.as_u32 = 0xCAFEBABEU;
	CHECK(conf_general_store_eeprom_var_custom(&v, 3), "first store failed");
	CHECK(g_maintenance_entries == 1U && g_flash_unlock_calls == 1U, "expected 1 maintenance entry");

	uint32_t entries_before = g_maintenance_entries;
	uint32_t unlocks_before = g_flash_unlock_calls;
	uint32_t progs_before = g_program_calls;
	CHECK(conf_general_store_eeprom_var_custom(&v, 3), "unchanged store failed");
	CHECK(conf_general_store_backup_data(), "unchanged backup store failed");
	CHECK(g_maintenance_entries == entries_before, "unchanged store entered motor-release maintenance");
	CHECK(g_flash_unlock_calls == unlocks_before, "unchanged store unlocked flash");
	CHECK(g_program_calls == progs_before, "unchanged store programmed flash");
}

static void test_dcache_disabled_during_flash_ops_and_restored(void) {
	sim_reset_all();
	mock_flash_regs.ACR = FLASH_ACR_DCEN;
	eeprom_var var = { .as_u32 = 0xCAFEBABEU };
	uint32_t resets_before = g_dcache_reset_calls;
	CHECK(conf_general_store_eeprom_var_custom(&var, 2), "dcache enabled var store failed");
	CHECK(g_dcache_active_flash_ops == 0U, "flash halfword program ran with D-cache enabled");
	CHECK(g_dcache_reset_calls > resets_before, "expected D-cache reset after var store");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U, "D-cache must be re-enabled after store");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCRST) == 0U, "DCRST must be cleared after store");

	g_backup.can_id = 42U;
	resets_before = g_dcache_reset_calls;
	CHECK(conf_general_store_backup_data(), "dcache enabled backup store failed");
	CHECK(g_dcache_active_flash_ops == 0U, "backup flash program ran with D-cache enabled");
	CHECK(g_dcache_reset_calls > resets_before, "expected D-cache reset after backup store");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U, "D-cache must remain enabled after backup store");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCRST) == 0U, "DCRST must be cleared after backup store");

	resets_before = g_dcache_reset_calls;
	CHECK(conf_general_eeprom_compact(), "dcache enabled compact failed");
	CHECK(g_dcache_active_flash_ops == 0U, "compact ran flash ops with D-cache enabled");
	CHECK(g_dcache_reset_calls > resets_before, "expected D-cache reset after compact");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U, "D-cache must remain enabled after compact");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCRST) == 0U, "DCRST must be cleared after compact");

	/* When D-cache starts disabled, maintenance must not spuriously enable it. */
	mock_flash_regs.ACR = 0U;
	var.as_u32 = 0x11223344U;
	CHECK(conf_general_store_eeprom_var_custom(&var, 3), "dcache disabled var store failed");
	CHECK(g_dcache_active_flash_ops == 0U, "unexpected active D-cache");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) == 0U, "D-cache should remain disabled when initially off");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCRST) == 0U, "DCRST must be cleared when D-cache started off");
}

static void test_conf_general_init_checks_ee_init_status(void) {
	sim_reset_all();
	g_backup.can_id = 77U;
	CHECK(conf_general_store_backup_data(), "backup store failed");

	/* Force an interrupted transfer that fails to complete inside EE_Init(). */
	write_raw_header(PAGE1, RECEIVE_DATA);
	memset((void *)&g_backup, 0, sizeof(g_backup));
	g_fail_after_programs = 0;

	conf_general_init();

	/* Because EE_Init() failed, conf_general_init() must not trust PAGE0's
	 * stale backup data (can_id = 77) and must fall back to defaults. */
	CHECK(g_backup.can_id == HW_DEFAULT_ID,
			"expected fallback can_id=%u after EE_Init failure, got %u",
			HW_DEFAULT_ID, g_backup.can_id);
	g_fail_after_programs = -1;
}

static app_configuration g_live_appconf;

static void mutate_live_appconf_during_wait(void) {
	g_live_appconf.controller_id = 99U;
	g_live_appconf.can_baud_rate = CAN_BAUD_1M;
	g_live_appconf.timeout_msec = 5000U;
	g_live_appconf.app_to_use = APP_UART;
}

static void test_store_appconf_snapshots_before_motor_release_wait(void) {
	sim_reset_all();

	memset(&g_live_appconf, 0, sizeof(g_live_appconf));
	g_live_appconf.controller_id = 11U;
	g_live_appconf.can_baud_rate = CAN_BAUD_500K;
	g_live_appconf.timeout_msec = 1000U;
	g_live_appconf.app_to_use = APP_PPM;
	g_live_appconf.crc = 0x1234U;

	/* Mutating the caller's live struct during the motor-release wait must not
	 * skew the CRC, saved bytes, or g_backup update away from the pre-wait snapshot. */
	g_on_motor_release_wait = mutate_live_appconf_during_wait;
	CHECK(conf_general_store_app_configuration(&g_live_appconf), "appconf store failed");
	CHECK(g_on_motor_release_wait == NULL, "motor-release wait callback did not run");

	/* Caller's live struct keeps its post-wait mutations and original crc sentinel. */
	CHECK(g_live_appconf.controller_id == 99U, "caller live controller_id overwritten");
	CHECK(g_live_appconf.can_baud_rate == CAN_BAUD_1M, "caller live can_baud_rate overwritten");
	CHECK(g_live_appconf.crc == 0x1234U, "caller live crc was mutated");

	/* Backup metadata matches the committed snapshot, not the mutated live struct. */
	CHECK(g_backup.can_id == 11U, "expected g_backup.can_id=11, got %u", g_backup.can_id);
	CHECK(g_backup.can_baud == CAN_BAUD_500K,
			"expected g_backup.can_baud=%d, got %d", CAN_BAUD_500K, g_backup.can_baud);

	/* Stored bytes and CRC match the pre-wait snapshot consistently. */
	app_configuration readback;
	memset(&readback, 0xAA, sizeof(readback));
	conf_general_read_app_configuration(&readback);
	CHECK(readback.controller_id == 11U,
			"expected stored controller_id=11, got %u", readback.controller_id);
	CHECK(readback.can_baud_rate == CAN_BAUD_500K,
			"expected stored can_baud_rate=%d, got %d", CAN_BAUD_500K, readback.can_baud_rate);
	CHECK(readback.timeout_msec == 1000U,
			"expected stored timeout_msec=1000, got %u", readback.timeout_msec);
	CHECK(readback.app_to_use == APP_PPM,
			"expected stored app_to_use=%d, got %d", APP_PPM, readback.app_to_use);
	CHECK(readback.crc == app_calc_crc(&readback), "stored appconf CRC mismatch");
	CHECK(g_nor_violations == 0U && g_oob_errors == 0U, "flash physics violation");

	/* Motor-release timeout must leave g_backup untouched. */
	g_motor_release_ok = false;
	g_live_appconf.controller_id = 55U;
	g_live_appconf.can_baud_rate = CAN_BAUD_250K;
	CHECK(!conf_general_store_app_configuration(&g_live_appconf),
			"expected failure on motor-release timeout");
	CHECK(g_backup.can_id == 11U, "timeout modified g_backup.can_id");
	CHECK(g_backup.can_baud == CAN_BAUD_500K, "timeout modified g_backup.can_baud");
	g_motor_release_ok = true;
}

static mc_configuration g_live_mcconf;

static void mutate_live_mcconf_during_wait(void) {
	g_live_mcconf.lo_current_max = 123.0f;
	g_live_mcconf.lo_current_min = -45.0f;
	g_live_mcconf.foc_f_zv = 40000.0f;
	g_live_mcconf.l_current_max = 99.0f;
}

static void test_store_mcconf_snapshots_before_motor_release_wait(void) {
	sim_reset_all();

	memset(&g_live_mcconf, 0, sizeof(g_live_mcconf));
	g_live_mcconf.lo_current_max = 42.0f;
	g_live_mcconf.lo_current_min = -32.0f;
	g_live_mcconf.foc_f_zv = 25000.0f;
	g_live_mcconf.l_current_max = 60.0f;
	g_live_mcconf.crc = 0x5678U;

	/* Pool exhaustion must fail cleanly without entering maintenance or unlocking flash. */
	g_mcconf_pool_exhausted = true;
	uint32_t entries_before = g_maintenance_entries;
	uint32_t unlocks_before = g_flash_unlock_calls;
	CHECK(!conf_general_store_mc_configuration(&g_live_mcconf, false),
			"expected failure when mcconf pool is exhausted");
	CHECK(g_maintenance_entries == entries_before, "pool exhaustion entered maintenance");
	CHECK(g_flash_unlock_calls == unlocks_before, "pool exhaustion unlocked flash");
	g_mcconf_pool_exhausted = false;

	/* Mutating the caller's live struct during the motor-release wait must not
	 * skew the CRC or saved bytes away from the pre-wait snapshot. */
	g_on_motor_release_wait = mutate_live_mcconf_during_wait;
	CHECK(conf_general_store_mc_configuration(&g_live_mcconf, false), "mcconf store failed");
	CHECK(g_on_motor_release_wait == NULL, "motor-release wait callback did not run");
	CHECK(!g_mcconf_pool_in_use, "mcconf snapshot buffer leaked after store");

	/* Caller's live struct keeps its post-wait mutations and original crc sentinel. */
	CHECK(g_live_mcconf.lo_current_max == 123.0f, "caller live lo_current_max overwritten");
	CHECK(g_live_mcconf.lo_current_min == -45.0f, "caller live lo_current_min overwritten");
	CHECK(g_live_mcconf.crc == 0x5678U, "caller live crc was mutated");

	mc_configuration readback;
	memset(&readback, 0xAA, sizeof(readback));
	conf_general_read_mc_configuration(&readback, false);
	CHECK(readback.lo_current_max == 42.0f, "stored lo_current_max mismatch");
	CHECK(readback.lo_current_min == -32.0f, "stored lo_current_min mismatch");
	CHECK(readback.foc_f_zv == 25000.0f, "stored foc_f_zv mismatch");
	CHECK(readback.l_current_max == 60.0f, "stored l_current_max mismatch");
	CHECK(readback.crc == mc_interface_calc_crc(&readback, false), "stored mcconf CRC mismatch");
	CHECK(g_nor_violations == 0U && g_oob_errors == 0U, "flash physics violation");

	/* Motor-release timeout must free the snapshot without leaking. */
	g_motor_release_ok = false;
	g_live_mcconf.lo_current_max = 77.0f;
	CHECK(!conf_general_store_mc_configuration(&g_live_mcconf, false),
			"expected failure on motor-release timeout");
	CHECK(!g_mcconf_pool_in_use, "mcconf snapshot buffer leaked after timeout");
	g_motor_release_ok = true;
}

int main(void) {
	test_pending_transfer_does_not_skip_noop();
	test_pending_transfer_recomputes_reservation_and_compacts();
	test_pending_transfer_matching_receiver_avoids_extra_writes();
	test_unchanged_preflight_skips_maintenance();
	test_dcache_disabled_during_flash_ops_and_restored();
	test_conf_general_init_checks_ee_init_status();
	test_store_appconf_snapshots_before_motor_release_wait();
	test_store_mcconf_snapshots_before_motor_release_wait();

	if (g_failures > 0) {
		fprintf(stderr, "FAILED: %d failure(s)\n", g_failures);
		return 1;
	}
	printf("PASS: all conf_general eeprom preflight tests passed\n");
	return 0;
}
