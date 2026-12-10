#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ch.h"
#include "hal.h"
#include "stm32f4xx_conf.h"
#include "conf_general.h"
#include "main.h"
#include "timeout.h"
#include "shutdown.h"
#include "utils_sys.h"
#include "flash_helper.h"

/* Hardware register mocks */
IWDG_TypeDef mock_iwdg;
EXTI_TypeDef mock_exti;
PWR_TypeDef mock_pwr;
SCB_Type mock_scb;
NVIC_Type mock_nvic;
CrashInfo crash_info;
int USBD1;
int HW_UART_DEV;

/* System / interrupt state */
static uint32_t g_primask = 0;
static bool g_iwdg_write_enabled = false;
static bool g_timeout_thread_running = false;
static uint32_t g_iwdg_atomic_reconfig_checks = 0;
static uint32_t g_mtx_lock_calls = 0;
static uint32_t g_mtx_contended_waits = 0;
static uint32_t g_sample_hw_calls = 0;
static uint32_t g_disable_gate_calls = 0;
static uint32_t g_flash_erase_calls = 0;
static uint32_t g_flash_prog_calls = 0;
static uint32_t g_flash_unlock_calls = 0;
static bool g_flash_unlocked = false;
static bool g_motor_release_ok = true;
static uint16_t g_force_erase_result = FLASH_COMPLETE;
static uint16_t g_force_prog_result = FLASH_COMPLETE;

/* Simulated shutdown_thread holding m_sample_mutex across a 30 ms sleep */
static mutex_t *g_sample_mutex = NULL;
static bool g_sim_shutdown_holding_mutex = false;

static app_configuration g_app_conf = {
	.shutdown_mode = SHUTDOWN_MODE_TOGGLE_BUTTON_ONLY,
	.controller_id = 0,
};

bool conf_general_store_backup_data(void) { return true; }

void chSysLock(void) {
	g_primask = 1;
}

void chSysUnlock(void) {
	g_primask = 0;
}

void chSysDisable(void) {
	g_primask = 1;
}

syssts_t port_get_irq_status(void) {
	return g_primask;
}

bool port_irq_enabled(syssts_t sts) {
	return (sts & 1U) == 0U;
}

syssts_t chSysGetStatusAndLockX(void) {
	syssts_t sts = port_get_irq_status();
	if (port_irq_enabled(sts)) {
		chSysLock();
	}
	return sts;
}

void chSysRestoreStatusX(syssts_t sts) {
	if (port_irq_enabled(sts)) {
		chSysUnlock();
	}
}

void chMtxObjectInit(mutex_t *mp) {
	mp->locked = false;
	mp->lock_count = 0;
	if (g_sample_mutex == NULL) {
		g_sample_mutex = mp;
	}
}

void chMtxLock(mutex_t *mp) {
	g_mtx_lock_calls++;

	/* Must NEVER call chMtxLock with PRIMASK=1: deadlocks if contended and
	 * chSysUnlock() unconditionally re-enables interrupts on exit. */
	if (g_primask != 0) {
		fprintf(stderr, "FAIL: chMtxLock() called with PRIMASK=1!\n");
		abort();
	}

	if (mp->locked) {
		g_mtx_contended_waits++;
		if (g_sim_shutdown_holding_mutex && g_sample_mutex == mp) {
			/* Simulate 30 ms sleep completing because SysTick/interrupts are enabled */
			g_sim_shutdown_holding_mutex = false;
			mp->locked = false;
		} else {
			fprintf(stderr, "FAIL: unexpected mutex deadlock!\n");
			abort();
		}
	}

	chSysLock();
	mp->locked = true;
	mp->lock_count++;
	chSysUnlock();
}

void chMtxUnlock(mutex_t *mp) {
	chSysLock();
	assert(mp->locked);
	mp->locked = false;
	chSysUnlock();
}

void chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)wsp;
	(void)size;
	(void)prio;
	(void)pf;
	(void)arg;
}

void chThdSleepMilliseconds(uint32_t msec) {
	(void)msec;
}

void chRegSetThreadName(const char *name) {
	(void)name;
}

thread_t *chThdGetSelfX(void) {
	static thread_t self;
	return &self;
}

systime_t chVTGetSystemTimeX(void) {
	return 0;
}

systime_t chVTTimeElapsedSinceX(systime_t start) {
	(void)start;
	return 0;
}

uint32_t __get_PSP(void) {
	return 0;
}

bool palReadPad(void *port, int pin) {
	(void)port;
	(void)pin;
	return false;
}

void palSetPadMode(void *port, int pin, int mode) {
	(void)port;
	(void)pin;
	(void)mode;
}

void usbDisconnectBus(void *usbp) { (void)usbp; }
void usbStop(void *usbp) { (void)usbp; }
void sdStop(void *sdp) { (void)sdp; }

void IWDG_WriteAccessCmd(uint16_t write_access) {
	if (g_timeout_thread_running) {
		assert(g_primask == 1);
		g_iwdg_atomic_reconfig_checks++;
	}
	mock_iwdg.KR = write_access;
	g_iwdg_write_enabled = (write_access == IWDG_WriteAccess_Enable);
}

void IWDG_SetPrescaler(uint8_t prescaler) {
	if (g_timeout_thread_running) {
		assert(g_primask == 1);
	}
	assert(g_iwdg_write_enabled);
	mock_iwdg.PR = prescaler;
}

void IWDG_SetReload(uint16_t reload) {
	if (g_timeout_thread_running) {
		assert(g_primask == 1);
	}
	assert(g_iwdg_write_enabled);
	mock_iwdg.RLR = reload;
}

void IWDG_ReloadCounter(void) {
	mock_iwdg.KR = 0xAAAA;
	g_iwdg_write_enabled = false;
}

void IWDG_Enable(void) {
	mock_iwdg.KR = 0xCCCC;
}

void FLASH_Unlock(void) {
	assert(g_primask == 1);
	assert(utils_sys_is_locked());
	g_flash_unlocked = true;
	g_flash_unlock_calls++;
}

void FLASH_Lock(void) {
	g_flash_unlocked = false;
}

void FLASH_ClearFlag(uint32_t flags) {
	(void)flags;
}

void test_disable_gate(void) {
	g_disable_gate_calls++;
}

uint16_t FLASH_EraseSector(uint32_t sector, uint8_t voltage_range) {
	(void)sector;
	(void)voltage_range;
	g_flash_erase_calls++;
	assert(g_flash_unlocked);
	assert(g_primask == 1);
	assert(utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_256);
	assert(mock_iwdg.RLR == 4000);
	/* Shutdown sampling must remain disabled without touching mutex under PRIMASK=1 */
	assert(shutdown_sample_button() == false);
	return g_force_erase_result;
}

uint16_t FLASH_ProgramByte(uint32_t address, uint8_t data) {
	(void)address;
	(void)data;
	g_flash_prog_calls++;
	assert(g_flash_unlocked);
	assert(g_primask == 1);
	assert(utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_256);
	assert(mock_iwdg.RLR == 4000);
	assert(shutdown_sample_button() == false);
	return g_force_prog_result;
}

uint16_t FLASH_ProgramWord(uint32_t address, uint32_t data) {
	(void)address;
	(void)data;
	return FLASH_COMPLETE;
}

void RCC_AHB1PeriphClockCmd(uint32_t periph, int state) {
	(void)periph;
	(void)state;
}

void NVIC_SystemReset(void) {}
void __set_MSP(uint32_t topOfMainStack) { (void)topOfMainStack; }

void mc_interface_release_motor_override(void) {}
void mc_interface_release_motor_override_both(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int motor) { (void)motor; }
void mc_interface_set_brake_current(float current) { (void)current; }
void mc_interface_ignore_input_both(int time_ms) { (void)time_ms; }
bool mc_interface_wait_for_motor_release_both(float timeout) {
	(void)timeout;
	/* Verify flash is not unlocked before motor release completes. */
	assert(!g_flash_unlocked);
	return g_motor_release_ok;
}
uint64_t mc_interface_get_odometer(void) { return 0; }
const app_configuration *app_get_configuration(void) { return &g_app_conf; }
uint16_t crc16(uint8_t *buf, unsigned int len) { (void)buf; (void)len; return 0; }
void crc32_reset(void) {}
uint32_t crc32(const uint32_t *buf, uint32_t len) { (void)buf; (void)len; return 0; }
uint32_t buffer_get_uint32(const uint8_t *buffer, int32_t *index) { (void)buffer; *index += 4; return 0; }
uint16_t buffer_get_uint16(const uint8_t *buffer, int32_t *index) { (void)buffer; *index += 2; return 0; }

bool test_hw_sample_shutdown(void) {
	g_sample_hw_calls++;
	return true;
}

int main(void) {
	shutdown_init();
	timeout_init();
	g_timeout_thread_running = true;

	assert(g_sample_mutex != NULL);
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);

	/* 1. Flash erase + write while shutdown_thread holds m_sample_mutex across
	 * a 30 ms sleep: verify PRIMASK=0 while waiting on m_sample_mutex,
	 * PRIMASK=1 during flash ops, and sampling disabled during flash ops. */
	uint32_t sample_calls_before = g_sample_hw_calls;
	g_sample_mutex->locked = true;
	g_sim_shutdown_holding_mutex = true;
	assert(flash_helper_erase_new_app(1024) == FLASH_COMPLETE);
	assert(g_mtx_contended_waits == 1);
	assert(!g_sim_shutdown_holding_mutex);
	assert(!g_sample_mutex->locked);
	assert(g_flash_erase_calls == 1);
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);

	uint8_t data[8] = {0xAA, 0xBB, 0xCC, 0xDD, 1, 2, 3, 4};
	g_sample_mutex->locked = true;
	g_sim_shutdown_holding_mutex = true;
	assert(flash_helper_write_nvm(data, sizeof(data), 0) == true);
	assert(g_mtx_contended_waits == 2);
	assert(g_flash_prog_calls == sizeof(data));
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);
	assert(g_sample_hw_calls == sample_calls_before);

	/* Sampling works again after flash write completes */
	assert(shutdown_sample_button() == true);
	assert(g_sample_hw_calls == sample_calls_before + 1);

	/* An unavailable shutdown sample cannot be treated as confirmation while
	 * watchdog maintenance has sampling disabled. */
	shutdown_set_sampling_disabled(true);
	uint32_t gate_calls_before = g_disable_gate_calls;
	uint32_t shutdown_samples_before = g_sample_hw_calls;
	assert(!do_shutdown(true));
	assert(g_disable_gate_calls == gate_calls_before);
	assert(g_sample_hw_calls == shutdown_samples_before);
	shutdown_set_sampling_disabled(false);

	/* 2. Flash error paths must unlock before timeout_configure_IWDT() */
	g_force_erase_result = FLASH_ERROR_PROGRAM;
	assert(flash_helper_erase_new_app(1024) == FLASH_ERROR_PROGRAM);
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);
	g_force_erase_result = FLASH_COMPLETE;

	g_force_prog_result = FLASH_ERROR_PROGRAM;
	assert(flash_helper_write_nvm(data, sizeof(data), 0) == false);
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);
	g_force_prog_result = FLASH_COMPLETE;

	/* 3. Defensive check: if a caller calls timeout_configure_IWDT_slowest() or
	 * shutdown_set_sampling_disabled() under utils_sys_lock_cnt() or chSysLock()
	 * (even with m_sample_mutex currently held), chMtxLock() MUST NOT be called
	 * and PRIMASK=1 MUST NOT be cleared. */
	uint32_t mtx_before = g_mtx_lock_calls;
	g_sample_mutex->locked = true;
	utils_sys_lock_cnt();
	assert(g_primask == 1);
	assert(utils_sys_is_locked());
	timeout_configure_IWDT_slowest();
	assert(g_mtx_lock_calls == mtx_before);
	assert(g_primask == 1);
	assert(utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_256);
	assert(mock_iwdg.RLR == 4000);
	timeout_configure_IWDT();
	assert(g_mtx_lock_calls == mtx_before);
	assert(g_primask == 1);
	assert(utils_sys_is_locked());
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);
	utils_sys_unlock_cnt();
	g_sample_mutex->locked = false;
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());

	/* Direct chSysLock() without utils_sys_lock_cnt() */
	mtx_before = g_mtx_lock_calls;
	chSysLock();
	assert(utils_sys_is_locked());
	timeout_configure_IWDT_slowest();
	assert(g_mtx_lock_calls == mtx_before);
	assert(g_primask == 1);
	assert(mock_iwdg.PR == IWDG_Prescaler_256);
	assert(mock_iwdg.RLR == 4000);
	timeout_configure_IWDT();
	assert(g_mtx_lock_calls == mtx_before);
	assert(g_primask == 1);
	assert(mock_iwdg.PR == IWDG_Prescaler_4);
	assert(mock_iwdg.RLR == 140);
	chSysUnlock();
	assert(g_primask == 0);
	assert(!utils_sys_is_locked());
	assert(!g_flash_unlocked);

	/* 4. Motor release timeout must not unlock flash or touch IWDG/mutex */
	uint32_t unlocks_before = g_flash_unlock_calls;
	g_motor_release_ok = false;
	assert(flash_helper_erase_new_app(1024) == 100);
	assert(flash_helper_erase_bootloader() == 100);
	assert(flash_helper_write_nvm(data, sizeof(data), 0) == false);
	assert(g_flash_unlock_calls == unlocks_before);
	assert(!g_flash_unlocked);
	g_motor_release_ok = true;

	printf("All iwdt_shutdown_deadlock tests passed (%u mtx locks, %u contended waits, %u IWDG atomic checks).\n",
	       g_mtx_lock_calls, g_mtx_contended_waits, g_iwdg_atomic_reconfig_checks);
	return 0;
}
