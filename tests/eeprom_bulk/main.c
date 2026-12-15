#include <assert.h>
#include <limits.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "conf_general.h"
#include "eeprom.h"
#include "stm32f4xx_conf.h"

size_t test_c_if_size(void);
size_t test_c_if_store_eeprom_vars_offset(void);
bool test_c_if_native_capability_store(bool populate_bulk, const uint32_t *raw_vals,
		int start_address, size_t count);

// Must match virtual address layout in conf_general.c
#define TEST_EEPROM_BASE_HW			3000U
#define TEST_EEPROM_BASE_CUSTOM		4000U
#define TEST_EEPROM_BASE_BACKUP		6000U
#define TEST_VIRT_SLOTS				8192U
#define TEST_OP_LOG_CAP				8192U
#define TEST_SIM_PAGE_CAP			600U

typedef enum {
	OP_MTX_LOCK = 1,
	OP_MTX_UNLOCK,
	OP_IGNORE_7000,
	OP_IGNORE_100,
	OP_RELEASE_OVERRIDE,
	OP_WAIT_RELEASE,
	OP_SYS_LOCK,
	OP_SYS_UNLOCK,
	OP_IWDT_SLOWEST,
	OP_IWDT_RESTORE,
	OP_FLASH_UNLOCK,
	OP_FLASH_CLEAR,
	OP_DCACHE_DISABLE,
	OP_DCACHE_ENABLE,
	OP_DCACHE_RESET,
	OP_FLASH_LOCK,
	OP_EE_WRITE
} test_op_t;

typedef struct {
	uint16_t virt;
	uint16_t data;
} sim_ee_record_t;

PWR_TypeDef test_pwr = {0};
FLASH_TypeDef test_flash = {0};
volatile uint16_t ADC_Value[HW_ADC_CHANNELS] = {0};

static struct {
	bool present[TEST_VIRT_SLOTS];
	uint16_t data[TEST_VIRT_SLOTS];

	// Optional 2-page flash log simulation for page-transfer testing
	bool simulate_pages;
	size_t sim_page_cap;
	size_t active_page;
	size_t page_used[2];
	sim_ee_record_t page_log[2][TEST_SIM_PAGE_CAP];
	int page_transfers;

	bool motor_release_ok;
	int simulated_wait_ms;
	int ignore_remaining_ms;
	int min_ignore_during_wait;

	bool flash_unlocked;
	bool iwdt_slow_mode;
	int sys_lock_depth;

	int fail_write_call_index; // 1-based; 0 = never fail
	uint16_t fail_write_status;
	uint16_t force_ee_init_status;

	int mtx_lock_calls;
	int mtx_unlock_calls;
	int ignore_7000_calls;
	int ignore_100_calls;
	int release_override_calls;
	int wait_release_calls;
	int sys_lock_calls;
	int sys_unlock_calls;
	int iwdt_slowest_calls;
	int iwdt_restore_calls;
	int flash_unlock_calls;
	int flash_clear_calls;
	int flash_lock_calls;
	int dcache_disable_calls;
	int dcache_enable_calls;
	int dcache_reset_calls;
	int ee_init_calls;
	int ee_write_calls;
	int ee_read_calls;

	uint16_t last_written_virt[TEST_OP_LOG_CAP];
	uint16_t last_written_val[TEST_OP_LOG_CAP];
	int written_count;

	test_op_t ops[TEST_OP_LOG_CAP];
	size_t op_count;

	// Concurrency / contention observation
	bool track_concurrency;
	int active_maintenance_callers;
	pthread_t active_owner;
	bool use_wait_barrier;
	bool flip_release_ok_after_first;
	int write_sleep_us;
	pthread_mutex_t sync_mtx;
	pthread_cond_t sync_cond;
	bool wait_entered;
	bool release_wait_barrier;
} mock;

static void mock_reset(void) {
	memset(&mock, 0, sizeof(mock));
	test_flash.ACR = FLASH_ACR_DCEN;
	mock.motor_release_ok = true;
	mock.fail_write_status = FLASH_ERROR_PROGRAM;
	mock.force_ee_init_status = FLASH_COMPLETE;
	mock.sim_page_cap = TEST_SIM_PAGE_CAP;
	mock.min_ignore_during_wait = INT_MAX;
	pthread_mutex_init(&mock.sync_mtx, NULL);
	pthread_cond_init(&mock.sync_cond, NULL);
}

static void mock_reset_counters(void) {
	mock.mtx_lock_calls = 0;
	mock.mtx_unlock_calls = 0;
	mock.ignore_7000_calls = 0;
	mock.ignore_100_calls = 0;
	mock.release_override_calls = 0;
	mock.wait_release_calls = 0;
	mock.sys_lock_calls = 0;
	mock.sys_unlock_calls = 0;
	mock.iwdt_slowest_calls = 0;
	mock.iwdt_restore_calls = 0;
	mock.flash_unlock_calls = 0;
	mock.flash_clear_calls = 0;
	mock.flash_lock_calls = 0;
	mock.dcache_disable_calls = 0;
	mock.dcache_enable_calls = 0;
	mock.dcache_reset_calls = 0;
	mock.ee_init_calls = 0;
	mock.ee_write_calls = 0;
	mock.ee_read_calls = 0;
	mock.written_count = 0;
	mock.op_count = 0;
	mock.min_ignore_during_wait = INT_MAX;
}

static void record_op(test_op_t op) {
	assert(mock.op_count < TEST_OP_LOG_CAP);
	mock.ops[mock.op_count++] = op;
}

static void assert_sole_owner(void) {
	if (mock.track_concurrency) {
		assert(mock.active_maintenance_callers == 1);
		assert(pthread_equal(mock.active_owner, pthread_self()));
	}
}

static uint16_t sim_page_read(uint16_t virt, uint16_t *out) {
	size_t p = mock.active_page;
	for (size_t i = mock.page_used[p]; i > 0; i--) {
		if (mock.page_log[p][i - 1U].virt == virt) {
			*out = mock.page_log[p][i - 1U].data;
			return 0;
		}
	}
	return 1;
}

static uint16_t sim_page_write(uint16_t virt, uint16_t data) {
	uint16_t existing = 0;
	if (sim_page_read(virt, &existing) == 0 && existing == data) {
		return FLASH_COMPLETE;
	}

	size_t p = mock.active_page;
	if (mock.page_used[p] < mock.sim_page_cap) {
		mock.page_log[p][mock.page_used[p]++] = (sim_ee_record_t){ virt, data };
		return FLASH_COMPLETE;
	}

	// Active page full: simulate EE_PageTransfer() to alternate page
	size_t new_p = p ^ 1U;
	mock.page_used[new_p] = 0;
	mock.page_log[new_p][mock.page_used[new_p]++] = (sim_ee_record_t){ virt, data };

	for (uint16_t addr = 0; addr < TEST_VIRT_SLOTS; addr++) {
		if (addr == virt) {
			continue;
		}
		uint16_t latest = 0;
		if (sim_page_read(addr, &latest) == 0) {
			assert(mock.page_used[new_p] < mock.sim_page_cap);
			mock.page_log[new_p][mock.page_used[new_p]++] = (sim_ee_record_t){ addr, latest };
		}
	}

	memset(mock.page_log[p], 0xFF, sizeof(mock.page_log[p]));
	mock.page_used[p] = 0;
	mock.active_page = new_p;
	mock.page_transfers++;
	return FLASH_COMPLETE;
}

// Hardware / RTOS stubs exercised by conf_general.c EEPROM paths
void chMtxLock(mutex_t *mp) {
	assert(mp != NULL);
	int rc = pthread_mutex_lock(&mp->mtx);
	assert(rc == 0);
	assert(mp->locked == 0);
	mp->locked = 1;

	if (mock.track_concurrency) {
		assert(mock.active_maintenance_callers == 0);
		mock.active_maintenance_callers = 1;
		mock.active_owner = pthread_self();
	}
	mock.mtx_lock_calls++;
	record_op(OP_MTX_LOCK);
}

void chMtxUnlock(mutex_t *mp) {
	assert(mp != NULL);
	assert_sole_owner();
	assert(mp->locked == 1);
	mock.mtx_unlock_calls++;
	record_op(OP_MTX_UNLOCK);

	if (mock.track_concurrency) {
		mock.active_maintenance_callers = 0;
	}
	mp->locked = 0;
	int rc = pthread_mutex_unlock(&mp->mtx);
	assert(rc == 0);
}

void mc_interface_ignore_input_both(int time_ms) {
	assert_sole_owner();
	mock.ignore_remaining_ms = time_ms;
	if (time_ms == 7000) {
		mock.ignore_7000_calls++;
		record_op(OP_IGNORE_7000);
	} else if (time_ms == 100) {
		mock.ignore_100_calls++;
		record_op(OP_IGNORE_100);
	} else {
		assert(0 && "unexpected ignore_input_both duration");
	}
}

void mc_interface_release_motor_override_both(void) {
	assert_sole_owner();
	mock.release_override_calls++;
	record_op(OP_RELEASE_OVERRIDE);
}

bool mc_interface_wait_for_motor_release_both(float timeout) {
	assert_sole_owner();
	assert(timeout == 3.0f);
	mock.wait_release_calls++;
	record_op(OP_WAIT_RELEASE);

	if (mock.use_wait_barrier) {
		pthread_mutex_lock(&mock.sync_mtx);
		if (mock.use_wait_barrier) {
			mock.use_wait_barrier = false;
			mock.wait_entered = true;
			pthread_cond_broadcast(&mock.sync_cond);
			while (!mock.release_wait_barrier) {
				pthread_cond_wait(&mock.sync_cond, &mock.sync_mtx);
			}
		}
		pthread_mutex_unlock(&mock.sync_mtx);
	}

	if (mock.simulated_wait_ms > 0) {
		mock.ignore_remaining_ms -= mock.simulated_wait_ms;
		if (mock.ignore_remaining_ms < mock.min_ignore_during_wait) {
			mock.min_ignore_during_wait = mock.ignore_remaining_ms;
		}
	}

	bool ok = mock.motor_release_ok;
	if (mock.flip_release_ok_after_first && !ok) {
		mock.motor_release_ok = true;
	}
	return ok;
}

void utils_sys_lock_cnt(void) {
	assert_sole_owner();
	mock.sys_lock_depth++;
	mock.sys_lock_calls++;
	record_op(OP_SYS_LOCK);
}

void utils_sys_unlock_cnt(void) {
	assert_sole_owner();
	assert(mock.sys_lock_depth > 0);
	mock.sys_lock_depth--;
	mock.sys_unlock_calls++;
	record_op(OP_SYS_UNLOCK);
}

void timeout_configure_IWDT_slowest(void) {
	assert_sole_owner();
	mock.iwdt_slow_mode = true;
	mock.iwdt_slowest_calls++;
	record_op(OP_IWDT_SLOWEST);
}

void timeout_configure_IWDT(void) {
	assert_sole_owner();
	assert(mock.iwdt_slow_mode);
	mock.iwdt_slow_mode = false;
	mock.iwdt_restore_calls++;
	record_op(OP_IWDT_RESTORE);
}

void FLASH_Unlock(void) {
	assert_sole_owner();
	assert(!mock.flash_unlocked);
	mock.flash_unlocked = true;
	mock.flash_unlock_calls++;
	record_op(OP_FLASH_UNLOCK);
}

void FLASH_ClearFlag(uint32_t flags) {
	assert_sole_owner();
	const uint32_t expected = FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
			FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR;
	assert(mock.flash_unlocked);
	assert(flags == expected);
	mock.flash_clear_calls++;
	record_op(OP_FLASH_CLEAR);
}

void FLASH_Lock(void) {
	assert_sole_owner();
	assert(mock.flash_unlocked);
	mock.flash_unlocked = false;
	mock.flash_lock_calls++;
	record_op(OP_FLASH_LOCK);
}

void FLASH_DataCacheCmd(FunctionalState NewState) {
	assert_sole_owner();
	assert(mock.flash_unlocked);
	if (NewState == DISABLE) {
		test_flash.ACR &= ~FLASH_ACR_DCEN;
		mock.dcache_disable_calls++;
		record_op(OP_DCACHE_DISABLE);
	} else {
		assert(NewState == ENABLE);
		assert((test_flash.ACR & FLASH_ACR_DCRST) == 0U);
		test_flash.ACR |= FLASH_ACR_DCEN;
		mock.dcache_enable_calls++;
		record_op(OP_DCACHE_ENABLE);
	}
}

void FLASH_DataCacheReset(void) {
	assert_sole_owner();
	assert(mock.flash_unlocked);
	// Mirror ST StdPeriph behavior: sets DCRST without clearing it,
	// and require DCEN to be disabled during cache reset.
	assert((test_flash.ACR & FLASH_ACR_DCEN) == 0U);
	test_flash.ACR |= FLASH_ACR_DCRST;
	mock.dcache_reset_calls++;
	record_op(OP_DCACHE_RESET);
}

uint16_t EE_Init(void) {
	assert(mock.flash_unlocked);
	assert((test_flash.ACR & FLASH_ACR_DCEN) == 0U);
	assert((test_flash.ACR & FLASH_ACR_DCRST) == 0U);
	mock.ee_init_calls++;
	return mock.force_ee_init_status;
}

uint16_t EE_ReadVariable(uint16_t VirtAddress, uint16_t *Data) {
	assert(Data != NULL);
	assert(VirtAddress < TEST_VIRT_SLOTS);
	mock.ee_read_calls++;
	if (mock.simulate_pages) {
		return sim_page_read(VirtAddress, Data);
	}
	if (!mock.present[VirtAddress]) {
		return 1;
	}
	*Data = mock.data[VirtAddress];
	return 0;
}

uint16_t EE_WriteVariable(uint16_t VirtAddress, uint16_t Data) {
	assert_sole_owner();
	assert(VirtAddress < TEST_VIRT_SLOTS);
	assert(mock.flash_unlocked);
	assert((test_flash.ACR & FLASH_ACR_DCEN) == 0U);
	assert((test_flash.ACR & FLASH_ACR_DCRST) == 0U);
	assert(mock.iwdt_slow_mode);
	assert(mock.sys_lock_depth == 1);
	assert(mock.ignore_remaining_ms == 7000);

	if (mock.write_sleep_us > 0) {
		usleep((useconds_t)mock.write_sleep_us);
		assert(mock.ignore_remaining_ms == 7000);
	}

	mock.ee_write_calls++;
	record_op(OP_EE_WRITE);

	if (mock.fail_write_call_index > 0 &&
			mock.ee_write_calls == mock.fail_write_call_index) {
		return mock.fail_write_status;
	}

	if (mock.simulate_pages) {
		uint16_t st = sim_page_write(VirtAddress, Data);
		if (st != FLASH_COMPLETE) {
			return st;
		}
	}

	mock.present[VirtAddress] = true;
	mock.data[VirtAddress] = Data;

	if ((size_t)mock.written_count < TEST_OP_LOG_CAP) {
		mock.last_written_virt[mock.written_count] = VirtAddress;
		mock.last_written_val[mock.written_count] = Data;
		mock.written_count++;
	}

	return FLASH_COMPLETE;
}

unsigned short app_calc_crc(app_configuration *conf) {
	(void)conf;
	return 0x1234U;
}

unsigned mc_interface_calc_crc(mc_configuration *conf, bool is_motor_2) {
	(void)conf;
	(void)is_motor_2;
	return 0x5678U;
}

// Bridges for test_c_if_abi.c without cross-TU eeprom_var union pointer aliasing
bool test_host_store_single_u32(uint32_t raw, int address) {
	eeprom_var v;
	v.as_u32 = raw;
	return conf_general_store_eeprom_var_custom(&v, address);
}

bool test_host_store_bulk_u32(const uint32_t *raw_vals, int start_address, size_t count) {
	assert(count <= 256U);
	eeprom_var vals[256];
	for (size_t i = 0; i < count; i++) {
		vals[i].as_u32 = raw_vals[i];
	}
	return conf_general_store_eeprom_vars_custom(vals, start_address, count);
}

static void assert_zero_maintenance_calls(void) {
	assert(mock.mtx_lock_calls == 0);
	assert(mock.mtx_unlock_calls == 0);
	assert(mock.ignore_7000_calls == 0);
	assert(mock.ignore_100_calls == 0);
	assert(mock.release_override_calls == 0);
	assert(mock.wait_release_calls == 0);
	assert(mock.sys_lock_calls == 0);
	assert(mock.sys_unlock_calls == 0);
	assert(mock.iwdt_slowest_calls == 0);
	assert(mock.iwdt_restore_calls == 0);
	assert(mock.flash_unlock_calls == 0);
	assert(mock.flash_clear_calls == 0);
	assert(mock.flash_lock_calls == 0);
	assert(mock.dcache_disable_calls == 0);
	assert(mock.dcache_enable_calls == 0);
	assert(mock.dcache_reset_calls == 0);
	assert(mock.ee_write_calls == 0);
	assert(mock.sys_lock_depth == 0);
	assert(!mock.flash_unlocked);
	assert(!mock.iwdt_slow_mode);
}

static size_t assert_cycle_at(size_t start, int expected_writes) {
	assert(start + (size_t)(18 + expected_writes) <= mock.op_count);
	assert(mock.ops[start + 0] == OP_MTX_LOCK);
	assert(mock.ops[start + 1] == OP_IGNORE_7000);
	assert(mock.ops[start + 2] == OP_RELEASE_OVERRIDE);
	assert(mock.ops[start + 3] == OP_WAIT_RELEASE);
	assert(mock.ops[start + 4] == OP_IGNORE_7000);
	assert(mock.ops[start + 5] == OP_SYS_LOCK);
	assert(mock.ops[start + 6] == OP_IWDT_SLOWEST);
	assert(mock.ops[start + 7] == OP_FLASH_UNLOCK);
	assert(mock.ops[start + 8] == OP_FLASH_CLEAR);
	assert(mock.ops[start + 9] == OP_DCACHE_DISABLE);
	assert(mock.ops[start + 10] == OP_DCACHE_RESET);
	for (int i = 0; i < expected_writes; i++) {
		assert(mock.ops[start + 11 + (size_t)i] == OP_EE_WRITE);
	}
	assert(mock.ops[start + 11 + (size_t)expected_writes] == OP_DCACHE_RESET);
	assert(mock.ops[start + 12 + (size_t)expected_writes] == OP_DCACHE_ENABLE);
	assert(mock.ops[start + 13 + (size_t)expected_writes] == OP_FLASH_LOCK);
	assert(mock.ops[start + 14 + (size_t)expected_writes] == OP_IWDT_RESTORE);
	assert(mock.ops[start + 15 + (size_t)expected_writes] == OP_IGNORE_100);
	assert(mock.ops[start + 16 + (size_t)expected_writes] == OP_SYS_UNLOCK);
	assert(mock.ops[start + 17 + (size_t)expected_writes] == OP_MTX_UNLOCK);
	return start + (size_t)(18 + expected_writes);
}

static void assert_single_maintenance_cycle(int expected_writes) {
	assert(mock.mtx_lock_calls == 1);
	assert(mock.mtx_unlock_calls == 1);
	assert(mock.ignore_7000_calls == 2);
	assert(mock.release_override_calls == 1);
	assert(mock.wait_release_calls == 1);
	assert(mock.sys_lock_calls == 1);
	assert(mock.iwdt_slowest_calls == 1);
	assert(mock.flash_unlock_calls == 1);
	assert(mock.flash_clear_calls == 1);
	assert(mock.dcache_disable_calls == 1);
	assert(mock.dcache_enable_calls == 1);
	assert(mock.dcache_reset_calls == 2);
	assert(mock.ee_write_calls == expected_writes);
	assert(mock.flash_lock_calls == 1);
	assert(mock.iwdt_restore_calls == 1);
	assert(mock.ignore_100_calls == 1);
	assert(mock.sys_unlock_calls == 1);
	assert(mock.sys_lock_depth == 0);
	assert(!mock.flash_unlocked);
	assert(!mock.iwdt_slow_mode);
	assert(mock.ignore_remaining_ms == 100);
	assert(test_flash.ACR == FLASH_ACR_DCEN);

	size_t end = assert_cycle_at(0, expected_writes);
	assert(end == mock.op_count);
}

static eeprom_var make_pattern(size_t idx) {
	eeprom_var v;
	v.as_u32 = 0xA5000000U | ((uint32_t)(idx & 0xFFU) << 16) |
			((uint32_t)((idx * 37U + 13U) & 0xFFFFU));
	return v;
}

static void test_bounds_validation(void) {
	eeprom_var vals[4];
	for (size_t i = 0; i < 4; i++) {
		vals[i] = make_pattern(i);
	}

	mock_reset();

	// NULL pointer checks
	assert(!conf_general_store_eeprom_vars_custom(NULL, 0, 0));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(NULL, 0, 1));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_var_custom(NULL, 0));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_var_hw(NULL, 0));
	assert_zero_maintenance_calls();

	// Negative start_address
	assert(!conf_general_store_eeprom_vars_custom(vals, -1, 0));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, -1, 1));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, INT_MIN, 1));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_var_custom(&vals[0], -1));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_var_hw(&vals[0], -1));
	assert_zero_maintenance_calls();

	// Out-of-range start_address
	assert(!conf_general_store_eeprom_vars_custom(vals, EEPROM_VARS_CUSTOM, 0));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, EEPROM_VARS_CUSTOM, 1));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, INT_MAX, 1));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_var_custom(&vals[0], EEPROM_VARS_CUSTOM));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_var_hw(&vals[0], EEPROM_VARS_HW));
	assert_zero_maintenance_calls();

	// Overflow-safe count bounds
	assert(!conf_general_store_eeprom_vars_custom(vals, 0, EEPROM_VARS_CUSTOM + 1U));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, 200, 57));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, EEPROM_VARS_CUSTOM - 1, 2));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, 0, SIZE_MAX));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, 1, SIZE_MAX));
	assert_zero_maintenance_calls();
	assert(!conf_general_store_eeprom_vars_custom(vals, EEPROM_VARS_CUSTOM - 1, SIZE_MAX));
	assert_zero_maintenance_calls();
}

static void test_zero_count_noop(void) {
	eeprom_var sentinel;
	sentinel.as_u32 = 0x12345678U;

	mock_reset();
	assert(conf_general_store_eeprom_var_custom(&sentinel, 7));
	mock_reset_counters();

	eeprom_var dummy;
	dummy.as_u32 = 0xDEADBEEFU;
	assert(conf_general_store_eeprom_vars_custom(&dummy, 0, 0));
	assert_zero_maintenance_calls();

	assert(conf_general_store_eeprom_vars_custom(&dummy, EEPROM_VARS_CUSTOM - 1, 0));
	assert_zero_maintenance_calls();

	eeprom_var readback;
	assert(conf_general_read_eeprom_var_custom(&readback, 7));
	assert(readback.as_u32 == sentinel.as_u32);
}

static void test_single_element_wrapper_and_hw(void) {
	mock_reset();

	eeprom_var v_float, v_neg, v_hw, out;
	v_float.as_float = -123.625f;
	v_neg.as_i32 = -987654321;
	v_hw.as_u32 = 0xCAFEBABEU;

	assert(conf_general_store_eeprom_var_custom(&v_float, 0));
	assert_single_maintenance_cycle(2);
	assert(mock.last_written_virt[0] == TEST_EEPROM_BASE_CUSTOM + 0);
	assert(mock.last_written_virt[1] == TEST_EEPROM_BASE_CUSTOM + 1);
	assert(conf_general_read_eeprom_var_custom(&out, 0));
	assert(out.as_u32 == v_float.as_u32);

	mock_reset_counters();
	assert(conf_general_store_eeprom_var_custom(&v_neg, EEPROM_VARS_CUSTOM - 1));
	assert_single_maintenance_cycle(2);
	assert(mock.last_written_virt[0] == TEST_EEPROM_BASE_CUSTOM + (EEPROM_VARS_CUSTOM - 1) * 2);
	assert(mock.last_written_virt[1] == TEST_EEPROM_BASE_CUSTOM + (EEPROM_VARS_CUSTOM - 1) * 2 + 1);
	assert(conf_general_read_eeprom_var_custom(&out, EEPROM_VARS_CUSTOM - 1));
	assert(out.as_i32 == v_neg.as_i32);

	mock_reset_counters();
	assert(conf_general_store_eeprom_var_hw(&v_hw, EEPROM_VARS_HW - 1));
	assert_single_maintenance_cycle(2);
	assert(mock.last_written_virt[0] == TEST_EEPROM_BASE_HW + (EEPROM_VARS_HW - 1) * 2);
	assert(mock.last_written_virt[1] == TEST_EEPROM_BASE_HW + (EEPROM_VARS_HW - 1) * 2 + 1);
	assert(conf_general_read_eeprom_var_hw(&out, EEPROM_VARS_HW - 1));
	assert(out.as_u32 == v_hw.as_u32);
}

static void test_bulk_80_words_single_cycle(void) {
	mock_reset();

	// Pre-populate adjacent guard slots to prove bulk write does not clobber neighbors
	eeprom_var guard_before, guard_after;
	guard_before.as_u32 = 0x11223344U;
	guard_after.as_u32 = 0x55667788U;
	assert(conf_general_store_eeprom_var_custom(&guard_before, 9));
	assert(conf_general_store_eeprom_var_custom(&guard_after, 90));

	eeprom_var bulk[80];
	for (size_t i = 0; i < 80; i++) {
		bulk[i] = make_pattern(i + 10U);
	}

	mock_reset_counters();
	assert(conf_general_store_eeprom_vars_custom(bulk, 10, 80));
	assert_single_maintenance_cycle(160);

	for (size_t i = 0; i < 80; i++) {
		uint16_t expected_virt = (uint16_t)(TEST_EEPROM_BASE_CUSTOM + (10U + i) * 2U);
		assert(mock.last_written_virt[2 * i] == expected_virt);
		assert(mock.last_written_val[2 * i] == (uint16_t)(bulk[i].as_u32 >> 16));
		assert(mock.last_written_virt[2 * i + 1] == (uint16_t)(expected_virt + 1U));
		assert(mock.last_written_val[2 * i + 1] == (uint16_t)(bulk[i].as_u32 & 0xFFFFU));

		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)(10U + i)));
		assert(out.as_u32 == bulk[i].as_u32);
	}

	eeprom_var out_guard;
	assert(conf_general_read_eeprom_var_custom(&out_guard, 9));
	assert(out_guard.as_u32 == guard_before.as_u32);
	assert(conf_general_read_eeprom_var_custom(&out_guard, 90));
	assert(out_guard.as_u32 == guard_after.as_u32);
}

static void test_bulk_256_words_full_range(void) {
	mock_reset();

	eeprom_var all[EEPROM_VARS_CUSTOM];
	for (size_t i = 0; i < EEPROM_VARS_CUSTOM; i++) {
		all[i].as_float = (float)i * 0.25f - 16.0f;
	}

	assert(conf_general_store_eeprom_vars_custom(all, 0, EEPROM_VARS_CUSTOM));
	assert_single_maintenance_cycle(EEPROM_VARS_CUSTOM * 2);

	for (size_t i = 0; i < EEPROM_VARS_CUSTOM; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)i));
		assert(out.as_u32 == all[i].as_u32);
	}

	// Tail slice: start_address = 200, count = 56 -> reaches 256 exactly
	eeprom_var tail[56];
	for (size_t i = 0; i < 56; i++) {
		tail[i].as_u32 = 0xF0000000U + (uint32_t)i;
	}
	mock_reset_counters();
	assert(conf_general_store_eeprom_vars_custom(tail, 200, 56));
	assert_single_maintenance_cycle(112);

	for (size_t i = 0; i < 56; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)(200U + i)));
		assert(out.as_u32 == tail[i].as_u32);
	}
}

static void test_motor_release_failure_and_dual_motor_window(void) {
	eeprom_var vals[4];
	for (size_t i = 0; i < 4; i++) {
		vals[i] = make_pattern(i);
	}

	// Dual-motor wait consumes 6000 ms (3.0 s per motor) and succeeds
	mock_reset();
	mock.simulated_wait_ms = 6000;
	assert(conf_general_store_eeprom_vars_custom(vals, 0, 4));
	assert_single_maintenance_cycle(8);
	assert(mock.min_ignore_during_wait == 1000);

	// Dual-motor wait consumes 6000 ms and fails on second motor
	mock_reset();
	mock.simulated_wait_ms = 6000;
	mock.motor_release_ok = false;

	assert(!conf_general_store_eeprom_vars_custom(vals, 0, 4));
	assert(mock.min_ignore_during_wait == 1000);
	assert(mock.mtx_lock_calls == 1);
	assert(mock.mtx_unlock_calls == 1);
	assert(mock.ignore_7000_calls == 1);
	assert(mock.release_override_calls == 1);
	assert(mock.wait_release_calls == 1);
	assert(mock.ignore_100_calls == 1);
	assert(mock.ignore_remaining_ms == 100);
	assert(mock.sys_lock_calls == 0);
	assert(mock.iwdt_slowest_calls == 0);
	assert(mock.flash_unlock_calls == 0);
	assert(mock.ee_write_calls == 0);
	assert(mock.flash_lock_calls == 0);
	assert(mock.iwdt_restore_calls == 0);
	assert(mock.sys_unlock_calls == 0);
	assert(mock.op_count == 6U);
	assert(mock.ops[0] == OP_MTX_LOCK);
	assert(mock.ops[1] == OP_IGNORE_7000);
	assert(mock.ops[2] == OP_RELEASE_OVERRIDE);
	assert(mock.ops[3] == OP_WAIT_RELEASE);
	assert(mock.ops[4] == OP_IGNORE_100);
	assert(mock.ops[5] == OP_MTX_UNLOCK);

	// 1-element custom and hw wrappers must also return false and unlock cleanly
	mock_reset_counters();
	assert(!conf_general_store_eeprom_var_custom(&vals[0], 0));
	assert(mock.mtx_lock_calls == 1);
	assert(mock.mtx_unlock_calls == 1);
	assert(mock.wait_release_calls == 1);
	assert(mock.ee_write_calls == 0);

	mock_reset_counters();
	assert(!conf_general_store_eeprom_var_hw(&vals[0], 0));
	assert(mock.mtx_lock_calls == 1);
	assert(mock.mtx_unlock_calls == 1);
	assert(mock.wait_release_calls == 1);
	assert(mock.ee_write_calls == 0);
}

static void test_partial_write_failure_and_torn_overwrite(void) {
	eeprom_var vals[80];
	for (size_t i = 0; i < 80; i++) {
		vals[i] = make_pattern(i + 100U);
	}

	// Failure on high halfword of index 0 (call 1)
	mock_reset();
	mock.fail_write_call_index = 1;
	assert(!conf_general_store_eeprom_vars_custom(vals, 0, 80));
	assert_single_maintenance_cycle(1);
	assert(!mock.present[TEST_EEPROM_BASE_CUSTOM]);
	assert(!mock.present[TEST_EEPROM_BASE_CUSTOM + 1]);

	// Failure on final halfword of 80-word write (call 160)
	mock_reset();
	mock.fail_write_call_index = 160;
	assert(!conf_general_store_eeprom_vars_custom(vals, 0, 80));
	assert_single_maintenance_cycle(160);
	for (size_t i = 0; i < 79; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)i));
		assert(out.as_u32 == vals[i].as_u32);
	}
	assert(mock.present[TEST_EEPROM_BASE_CUSTOM + 79 * 2]);
	assert(!mock.present[TEST_EEPROM_BASE_CUSTOM + 79 * 2 + 1]);

	// Failed overwrite of an existing populated 32-bit value on the 2nd halfword:
	// documents non-atomic / non-rollback torn halfword behavior + clean teardown.
	mock_reset();
	eeprom_var initial[3];
	initial[0].as_u32 = 0x11223344U;
	initial[1].as_u32 = 0x55667788U;
	initial[2].as_u32 = 0x99AABBCCU;
	assert(conf_general_store_eeprom_vars_custom(initial, 10, 3));

	eeprom_var updated[3];
	updated[0].as_u32 = 0x01020304U;
	updated[1].as_u32 = 0xDEADBEAFU;
	updated[2].as_u32 = 0xCAFEBABEU;

	mock_reset_counters();
	mock.fail_write_call_index = 4; // 2nd halfword of slot 11
	assert(!conf_general_store_eeprom_vars_custom(updated, 10, 3));
	assert_single_maintenance_cycle(4);

	eeprom_var out0, out1, out2;
	assert(conf_general_read_eeprom_var_custom(&out0, 10));
	assert(conf_general_read_eeprom_var_custom(&out1, 11));
	assert(conf_general_read_eeprom_var_custom(&out2, 12));
	assert(out0.as_u32 == 0x01020304U); // committed prior word (no batch rollback)
	assert(out1.as_u32 == 0xDEAD7788U); // torn: new high halfword + old low halfword
	assert(out2.as_u32 == 0x99AABBCCU); // untouched trailing word
}

static void test_page_boundary_transfer(void) {
	mock_reset();
	mock.simulate_pages = true;
	mock.sim_page_cap = TEST_SIM_PAGE_CAP; // 600 records per page

	// Populate 20 baseline slots (40 halfwords) and churn them 11 more times so
	// Page 0 holds 480/600 records while only 40 live halfwords exist.
	eeprom_var baseline[20];
	for (int round = 0; round < 12; round++) {
		for (size_t i = 0; i < 20; i++) {
			baseline[i].as_u32 = 0x42000000U | ((uint32_t)round << 16) |
					((uint32_t)round << 8) | (uint32_t)i;
		}
		assert(conf_general_store_eeprom_vars_custom(baseline, 0, 20));
	}
	assert(mock.active_page == 0U);
	assert(mock.page_used[0] == 480U);
	assert(mock.page_transfers == 0);

	// 80-word write (160 halfwords) crosses the 600-record page boundary and
	// triggers EE_PageTransfer() mid-transaction within 1 maintenance cycle.
	eeprom_var bulk[80];
	for (size_t i = 0; i < 80; i++) {
		bulk[i] = make_pattern(i + 20U);
	}
	mock_reset_counters();
	assert(conf_general_store_eeprom_vars_custom(bulk, 20, 80));
	assert_single_maintenance_cycle(160);
	assert(mock.page_transfers == 1);
	assert(mock.active_page == 1U);
	assert(mock.page_used[0] == 0U);
	assert(mock.page_used[1] == 200U); // 40 baseline + 160 bulk live halfwords

	for (size_t i = 0; i < 20; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)i));
		assert(out.as_u32 == baseline[i].as_u32);
	}
	for (size_t i = 0; i < 80; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)(20U + i)));
		assert(out.as_u32 == bulk[i].as_u32);
	}

	// 256-word full-range write also crosses page boundary (200 + 512 > 600)
	eeprom_var full[EEPROM_VARS_CUSTOM];
	for (size_t i = 0; i < EEPROM_VARS_CUSTOM; i++) {
		full[i].as_u32 = 0x7E000000U | (uint32_t)i;
	}
	mock_reset_counters();
	assert(conf_general_store_eeprom_vars_custom(full, 0, EEPROM_VARS_CUSTOM));
	assert_single_maintenance_cycle(EEPROM_VARS_CUSTOM * 2);
	assert(mock.page_transfers == 2);
	assert(mock.active_page == 0U);
	assert(mock.page_used[0] == 512U);

	for (size_t i = 0; i < EEPROM_VARS_CUSTOM; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)i));
		assert(out.as_u32 == full[i].as_u32);
	}
}

static void test_native_lib_capability_fallback(void) {
	uint32_t raw[8];
	for (size_t i = 0; i < 8; i++) {
		raw[i] = make_pattern(i + 50U).as_u32;
	}

	// Unmodified 7.00 VESC_IF (store_eeprom_vars == NULL) -> fallback to per-var store
	mock_reset();
	assert(test_c_if_native_capability_store(false, raw, 30, 8));
	assert(mock.sys_lock_calls == 8);
	assert(mock.ee_write_calls == 16);
	for (size_t i = 0; i < 8; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)(30U + i)));
		assert(out.as_u32 == raw[i]);
	}

	// Updated VESC_IF (store_eeprom_vars != NULL) -> 1 maintenance cycle
	mock_reset();
	assert(test_c_if_native_capability_store(true, raw, 40, 8));
	assert_single_maintenance_cycle(16);
	for (size_t i = 0; i < 8; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)(40U + i)));
		assert(out.as_u32 == raw[i]);
	}
}

typedef struct {
	const eeprom_var *vals;
	int start_address;
	size_t count;
	bool result;
} primary_arg_t;

static void *primary_bulk_thread_fn(void *arg) {
	primary_arg_t *p = (primary_arg_t *)arg;
	p->result = conf_general_store_eeprom_vars_custom(p->vals, p->start_address, p->count);
	return NULL;
}

typedef struct {
	int kind; // 0 = backup, 1 = appconf, 2 = mcconf
	bool result;
} competitor_arg_t;

static void *competitor_thread_fn(void *arg) {
	competitor_arg_t *c = (competitor_arg_t *)arg;
	if (c->kind == 0) {
		c->result = conf_general_store_backup_data();
	} else if (c->kind == 1) {
		app_configuration appconf;
		memset(&appconf, 0, sizeof(appconf));
		appconf.controller_id = 42;
		appconf.can_baud_rate = CAN_BAUD_500K;
		c->result = conf_general_store_app_configuration(&appconf);
	} else {
		mc_configuration mcconf;
		memset(&mcconf, 0, sizeof(mcconf));
		c->result = conf_general_store_mc_configuration(&mcconf, false);
	}
	return NULL;
}

static int cycle_write_count_at(size_t start) {
	assert(start + 11U <= mock.op_count);
	assert(mock.ops[start + 0] == OP_MTX_LOCK);
	assert(mock.ops[start + 1] == OP_IGNORE_7000);
	assert(mock.ops[start + 2] == OP_RELEASE_OVERRIDE);
	assert(mock.ops[start + 3] == OP_WAIT_RELEASE);
	assert(mock.ops[start + 4] == OP_IGNORE_7000);
	assert(mock.ops[start + 5] == OP_SYS_LOCK);
	assert(mock.ops[start + 6] == OP_IWDT_SLOWEST);
	assert(mock.ops[start + 7] == OP_FLASH_UNLOCK);
	assert(mock.ops[start + 8] == OP_FLASH_CLEAR);
	assert(mock.ops[start + 9] == OP_DCACHE_DISABLE);
	assert(mock.ops[start + 10] == OP_DCACHE_RESET);

	int writes = 0;
	while (start + 11U + (size_t)writes < mock.op_count &&
			mock.ops[start + 11U + (size_t)writes] == OP_EE_WRITE) {
		writes++;
	}
	assert_cycle_at(start, writes);
	return writes;
}

static void test_concurrent_maintenance_serialization(void) {
	mock_reset();
	mock.track_concurrency = true;
	mock.use_wait_barrier = true;
	mock.write_sleep_us = 200;

	eeprom_var bulk[8];
	for (size_t i = 0; i < 8; i++) {
		bulk[i] = make_pattern(i + 200U);
	}

	pthread_t thd_primary, thd_backup, thd_app, thd_mc;
	primary_arg_t arg_primary = { .vals = bulk, .start_address = 0, .count = 8, .result = false };
	competitor_arg_t arg_backup = { .kind = 0, .result = false };
	competitor_arg_t arg_app = { .kind = 1, .result = false };
	competitor_arg_t arg_mc = { .kind = 2, .result = false };

	assert(pthread_create(&thd_primary, NULL, primary_bulk_thread_fn, &arg_primary) == 0);

	// Wait until primary is inside wait_for_motor_release_both() holding eeprom_mtx
	pthread_mutex_lock(&mock.sync_mtx);
	while (!mock.wait_entered) {
		pthread_cond_wait(&mock.sync_cond, &mock.sync_mtx);
	}
	pthread_mutex_unlock(&mock.sync_mtx);

	// Launch all competing conf_general EEPROM store paths while primary holds eeprom_mtx
	assert(pthread_create(&thd_backup, NULL, competitor_thread_fn, &arg_backup) == 0);
	assert(pthread_create(&thd_app, NULL, competitor_thread_fn, &arg_app) == 0);
	assert(pthread_create(&thd_mc, NULL, competitor_thread_fn, &arg_mc) == 0);

	// Give competitors time to block on eeprom_mtx; primary's inhibition must stay 7000 ms
	usleep(10000);
	assert(mock.active_maintenance_callers == 1);
	assert(mock.ignore_remaining_ms == 7000);
	assert(mock.mtx_lock_calls == 1);

	pthread_mutex_lock(&mock.sync_mtx);
	mock.release_wait_barrier = true;
	pthread_cond_broadcast(&mock.sync_cond);
	pthread_mutex_unlock(&mock.sync_mtx);

	assert(pthread_join(thd_primary, NULL) == 0);
	assert(pthread_join(thd_backup, NULL) == 0);
	assert(pthread_join(thd_app, NULL) == 0);
	assert(pthread_join(thd_mc, NULL) == 0);

	assert(arg_primary.result);
	assert(arg_backup.result);
	assert(arg_app.result);
	assert(arg_mc.result);
	assert(mock.active_maintenance_callers == 0);
	// 1 bulk + 1 backup + 1 appconf + 1 nested backup from appconf + 1 mcconf = 5 cycles
	assert(mock.mtx_lock_calls == 5);
	assert(mock.mtx_unlock_calls == 5);

	// Verify 5 contiguous, non-interleaved cycles; first is primary's 16 halfwords.
	size_t cursor = assert_cycle_at(0, 16);
	int seen_backup = 0;
	int seen_app = 0;
	int seen_mc = 0;
	for (int c = 0; c < 4; c++) {
		int writes = cycle_write_count_at(cursor);
		if (writes == (int)(sizeof(backup_data) / 2U)) {
			seen_backup++;
		} else if (writes == (int)(sizeof(app_configuration) / 2U)) {
			seen_app++;
		} else if (writes == (int)(sizeof(mc_configuration) / 2U)) {
			seen_mc++;
		} else {
			assert(0 && "unexpected maintenance cycle write count");
		}
		cursor += (size_t)(18 + writes);
	}
	assert(cursor == mock.op_count);
	assert(seen_backup == 2);
	assert(seen_app == 1);
	assert(seen_mc == 1);

	for (size_t i = 0; i < 8; i++) {
		eeprom_var out;
		assert(conf_general_read_eeprom_var_custom(&out, (int)i));
		assert(out.as_u32 == bulk[i].as_u32);
	}

	// Verify motor-release failure in primary still unlocks eeprom_mtx for waiting competitor
	mock_reset();
	mock.track_concurrency = true;
	mock.use_wait_barrier = true;
	mock.motor_release_ok = false;
	mock.flip_release_ok_after_first = true;

	arg_primary.result = true;
	arg_backup.result = false;
	assert(pthread_create(&thd_primary, NULL, primary_bulk_thread_fn, &arg_primary) == 0);

	pthread_mutex_lock(&mock.sync_mtx);
	while (!mock.wait_entered) {
		pthread_cond_wait(&mock.sync_cond, &mock.sync_mtx);
	}
	pthread_mutex_unlock(&mock.sync_mtx);

	assert(pthread_create(&thd_backup, NULL, competitor_thread_fn, &arg_backup) == 0);
	usleep(10000);
	assert(mock.mtx_lock_calls == 1);

	pthread_mutex_lock(&mock.sync_mtx);
	mock.release_wait_barrier = true;
	pthread_cond_broadcast(&mock.sync_cond);
	pthread_mutex_unlock(&mock.sync_mtx);

	assert(pthread_join(thd_primary, NULL) == 0);
	assert(pthread_join(thd_backup, NULL) == 0);
	assert(!arg_primary.result);
	assert(arg_backup.result);
	assert(mock.active_maintenance_callers == 0);
	assert(mock.mtx_lock_calls == 2);
	assert(mock.mtx_unlock_calls == 2);
}

static void test_dcache_and_backup_staging(void) {
	// 1. D-cache originally disabled: must stay disabled (not spuriously enabled)
	// and FLASH_ACR_DCRST must remain cleared after resume.
	mock_reset();
	test_flash.ACR = 0U;
	eeprom_var v = make_pattern(77U);
	assert(conf_general_store_eeprom_var_custom(&v, 5));
	assert(mock.dcache_disable_calls == 0);
	assert(mock.dcache_enable_calls == 0);
	assert(mock.dcache_reset_calls == 1);
	assert(test_flash.ACR == 0U);
	assert(mock.ee_write_calls == 2);

	// 2. conf_general_store_backup_data() with D-cache enabled: verifies DCEN suspend/
	// DCRST clear/DCEN restore and big-endian backup_data staging serialization.
	mock_reset();
	memset((void *)&g_backup, 0, sizeof(g_backup));
	g_backup.odometer_init_flag = BACKUP_VAR_INIT_CODE;
	g_backup.odometer = 0x1122334455667788ULL;
	g_backup.runtime_init_flag = BACKUP_VAR_INIT_CODE;
	g_backup.runtime = 0x99AABBCCDDEEFF00ULL;
	g_backup.hw_config_init_flag = BACKUP_VAR_INIT_CODE;
	g_backup.hw_config[0] = 0xABU;
	g_backup.hw_config[127] = 0xCDU;
	g_backup.enc_corr_init_flag = BACKUP_VAR_INIT_CODE;
	g_backup.enc_corr_en = 1;
	g_backup.enc_corr[0] = -12;
	g_backup.enc_corr[359] = 34;
	g_backup.can_init_flag = BACKUP_VAR_INIT_CODE;
	g_backup.can_baud = CAN_BAUD_500K;
	g_backup.can_id = 77;

	assert(conf_general_store_backup_data());
	assert_single_maintenance_cycle((int)(sizeof(backup_data) / 2U));

	backup_data readback;
	uint8_t *rb_bytes = (uint8_t *)&readback;
	for (size_t i = 0; i < sizeof(backup_data) / 2U; i++) {
		uint16_t hw = 0;
		assert(EE_ReadVariable((uint16_t)(TEST_EEPROM_BASE_BACKUP + i), &hw) == 0U);
		rb_bytes[2U * i] = (uint8_t)((hw >> 8) & 0xFFU);
		rb_bytes[2U * i + 1U] = (uint8_t)(hw & 0xFFU);
	}
	assert(readback.odometer == g_backup.odometer);
	assert(readback.runtime == g_backup.runtime);
	assert(readback.hw_config[0] == 0xABU && readback.hw_config[127] == 0xCDU);
	assert(readback.enc_corr_en == 1 && readback.enc_corr[0] == -12 && readback.enc_corr[359] == 34);
	assert(readback.can_baud == CAN_BAUD_500K && readback.can_id == 77);

	// 3. conf_general_init() with D-cache enabled on cold EEPROM:
	// EE_Init() runs with DCEN == 0 and DCRST == 0, then DCEN is restored.
	mock_reset();
	memset((void *)&g_backup, 0, sizeof(g_backup));
	conf_general_init();
	assert(mock.ee_init_calls == 1);
	assert(test_flash.ACR == FLASH_ACR_DCEN);
	assert(mock.dcache_disable_calls == 2); // 1 in EE_Init wrapper + 1 in store_backup_data
	assert(mock.dcache_enable_calls == 2);
	assert(mock.dcache_reset_calls == 4);
	assert(g_backup.odometer_init_flag == BACKUP_VAR_INIT_CODE);
	assert(g_backup.runtime_init_flag == BACKUP_VAR_INIT_CODE);
	assert(g_backup.hw_config_init_flag == BACKUP_VAR_INIT_CODE);
	assert(g_backup.enc_corr_init_flag == BACKUP_VAR_INIT_CODE);
	assert(g_backup.can_init_flag == BACKUP_VAR_INIT_CODE);
	assert(g_backup.can_baud == APPCONF_CAN_BAUD_RATE);
	assert(g_backup.can_id == HW_DEFAULT_ID);

	// 4. conf_general_init() with D-cache disabled on populated EEPROM:
	// recovers stored backup_data and leaves DCEN disabled.
	mock_reset_counters();
	test_flash.ACR = 0U;
	g_backup.can_id = 12U;
	assert(conf_general_store_backup_data());
	mock_reset_counters();
	memset((void *)&g_backup, 0, sizeof(g_backup));
	conf_general_init();
	assert(mock.ee_init_calls == 1);
	assert(test_flash.ACR == 0U);
	assert(mock.dcache_disable_calls == 0);
	assert(mock.dcache_enable_calls == 0);
	assert(mock.dcache_reset_calls == 2);
	assert(g_backup.can_id == 12U);

	// 5. conf_general_init() when EE_Init() fails:
	// must NOT read stale backup data from EEPROM; must fall back to defaults/RAM4.
	mock_reset_counters();
	mock.force_ee_init_status = NO_VALID_PAGE;
	memset((void *)&g_backup, 0, sizeof(g_backup));
	conf_general_init();
	assert(mock.ee_init_calls == 1);
	assert(mock.ee_read_calls == 0);
	assert(g_backup.can_id == HW_DEFAULT_ID);
	assert(g_backup.can_baud == APPCONF_CAN_BAUD_RATE);
	mock.force_ee_init_status = FLASH_COMPLETE;
}

int main(void) {
	assert(test_c_if_size() <= 2048U);
	assert(test_c_if_store_eeprom_vars_offset() < test_c_if_size());

	test_bounds_validation();
	test_zero_count_noop();
	test_single_element_wrapper_and_hw();
	test_bulk_80_words_single_cycle();
	test_bulk_256_words_full_range();
	test_motor_release_failure_and_dual_motor_window();
	test_partial_write_failure_and_torn_overwrite();
	test_page_boundary_transfer();
	test_native_lib_capability_fallback();
	test_concurrent_maintenance_serialization();
	test_dcache_and_backup_staging();

	printf("All eeprom_bulk tests passed (vesc_c_if size=%zu B, store_eeprom_vars offset=%zu).\n",
			test_c_if_size(), test_c_if_store_eeprom_vars_offset());
	return 0;
}
