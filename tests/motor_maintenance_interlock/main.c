/*
 * Host regression and concurrency tests for the explicit motor-safety
 * maintenance interlock in motor/mc_interface.c and flash_helper.c.
 *
 * Built and executed in both single-motor and HW_HAS_DUAL_MOTORS modes.
 */

#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ch.h"
#include "hal.h"
#include "stm32f4xx_conf.h"
#include "utils_sys.h"
#include "timeout.h"
#include "hw.h"
#include "conf_general.h"
#include "mc_interface.h"
#include "flash_helper.h"
#include "mcpwm_dc.h"
#include "mcpwm_foc.h"
#include "events.h"
#include "main.h"

/* Thread-local ChibiOS thread descriptor for per-thread motor selection */
static _Thread_local thread_t tls_thread = { .motor_selected = 1 };

/* Simulated hardware/RTOS state */
mock_pwr_t mock_pwr = { 0 };
mock_scb_t mock_scb = { 0 };
mock_nvic_t mock_nvic = { 0 };
mock_tim_t mock_tim1 = { 0 };
mock_tim_t mock_tim8 = { 0 };
mock_iwdg_t mock_iwdg = { 0 };
mock_exti_t mock_exti = { 0 };
crash_info_t crash_info = { 0 };
USBDriver USBD1 = 0;
SerialDriver SD1 = 0;
volatile backup_data g_backup = { 0 };

static pthread_mutex_t g_sys_lock_mtx = PTHREAD_MUTEX_INITIALIZER;
static _Thread_local int g_sys_lock_depth = 0;
static atomic_int g_global_sys_lock_depth = 0;

static atomic_uint g_virtual_ticks = 0;
static atomic_bool g_use_virtual_clock = false;

static atomic_int g_motor_state[2] = { MC_STATE_OFF, MC_STATE_OFF };
static atomic_int g_release_delay_ms[2] = { 0, 0 };
static atomic_uint g_release_cmd_time_ms[2] = { 0, 0 };
static atomic_bool g_release_pending[2] = { false, false };
static atomic_bool g_motor_stuck_running[2] = { false, false };

static atomic_uint g_energize_calls = 0;
static atomic_uint g_energize_while_flash_unlocked = 0;
static atomic_uint g_energize_while_inhibited = 0;
static atomic_uint g_flash_unlock_calls = 0;
static atomic_uint g_flash_lock_calls = 0;
static atomic_uint g_flash_program_calls = 0;
static atomic_uint g_flash_erase_calls = 0;
static atomic_uint g_flash_safety_violations = 0;
static atomic_bool g_flash_unlocked = false;
static atomic_uint g_iwdt_slowest_calls = 0;
static atomic_uint g_iwdt_normal_calls = 0;
static atomic_bool g_shutdown_sampling_disabled = false;
static atomic_uint g_shutdown_in_syslock_violations = 0;
static atomic_bool g_mcpwm_initialized[2] = { true, true };
static atomic_uint g_uninit_release_violations = 0;
static motor_all_state_t g_mock_foc_state[2];

static atomic_int g_inject_reenergize_on_syslock_nth = 0;
static atomic_bool g_inject_flash_error = false;
static atomic_bool g_tick_spam_timeout_thread = false;

static int g_failures = 0;

#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		g_failures++; \
	} \
} while (0)

/* Include the real firmware sources directly so tests and mutations exercise them verbatim */
#include "../../motor/mc_interface.c"
#include "../../timeout.c"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wint-to-pointer-cast"
#pragma GCC diagnostic ignored "-Wpointer-to-int-cast"
#include "../../flash_helper.c"
#pragma GCC diagnostic pop

/* ---------- Mock / RTOS implementations ---------- */

thread_t *chThdGetSelfX(void) {
	return &tls_thread;
}

systime_t chVTGetSystemTimeX(void) {
	if (atomic_load(&g_use_virtual_clock)) {
		return atomic_load(&g_virtual_ticks);
	}
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	uint64_t ticks = ((uint64_t)ts.tv_sec * CH_CFG_ST_FREQUENCY) +
			((uint64_t)ts.tv_nsec / (1000000000ULL / CH_CFG_ST_FREQUENCY));
	return (systime_t)ticks;
}

static void sim_advance_motors_ms(uint32_t now_ms) {
	for (int i = 0; i < 2; i++) {
		if (atomic_load(&g_release_pending[i]) && !atomic_load(&g_motor_stuck_running[i])) {
			uint32_t start = atomic_load(&g_release_cmd_time_ms[i]);
			int delay = atomic_load(&g_release_delay_ms[i]);
			if ((int32_t)(now_ms - start) >= delay) {
				atomic_store(&g_motor_state[i], MC_STATE_OFF);
				atomic_store(&g_release_pending[i], false);
			}
		}
	}
}

void chThdSleepMilliseconds(uint32_t ms) {
	if (atomic_load(&g_use_virtual_clock)) {
		uint32_t ticks = atomic_fetch_add(&g_virtual_ticks, MS2ST(ms)) + MS2ST(ms);
		uint32_t now_ms = ST2MS(ticks);
		sim_advance_motors_ms(now_ms);

		if (atomic_load(&g_tick_spam_timeout_thread)) {
			/* Simulate timeout_thread firing every sleep tick */
			int saved = mc_interface_get_motor_thread();
			mc_interface_unlock();
			mc_interface_select_motor_thread(1);
			mc_interface_set_brake_current(15.0f);
			mc_interface_set_current(20.0f);
#ifdef HW_HAS_DUAL_MOTORS
			mc_interface_select_motor_thread(2);
			mc_interface_set_brake_current(15.0f);
			mc_interface_set_current(20.0f);
#endif
			mc_interface_ignore_input_both(20);
			mc_interface_select_motor_thread(saved);
		}
	} else {
		usleep((useconds_t)(ms * 1000U));
		sim_advance_motors_ms(ST2MS(chVTGetSystemTimeX()));
	}
}

void chMtxLock(mutex_t *mp) {
	pthread_mutex_lock(&mp->mtx);
}

void chMtxUnlock(mutex_t *mp) {
	pthread_mutex_unlock(&mp->mtx);
}

void utils_sys_lock_cnt(void) {
	if (g_sys_lock_depth == 0) {
		pthread_mutex_lock(&g_sys_lock_mtx);
	}
	g_sys_lock_depth++;
	atomic_fetch_add(&g_global_sys_lock_depth, 1);

	/* Optional fault injection: simulate a rogue motor re-energization right before
	 * flash maintenance enters its critical section (between acquire and sys_lock). */
	int nth = atomic_load(&g_inject_reenergize_on_syslock_nth);
	if (nth > 0 && atomic_fetch_sub(&g_inject_reenergize_on_syslock_nth, 1) == 1) {
#ifdef HW_HAS_DUAL_MOTORS
		atomic_store(&g_motor_state[1], MC_STATE_RUNNING);
#else
		atomic_store(&g_motor_state[0], MC_STATE_RUNNING);
#endif
	}
}

void utils_sys_unlock_cnt(void) {
	atomic_fetch_sub(&g_global_sys_lock_depth, 1);
	g_sys_lock_depth--;
	if (g_sys_lock_depth == 0) {
		pthread_mutex_unlock(&g_sys_lock_mtx);
	}
}

void chSysLock(void) { utils_sys_lock_cnt(); }
void chSysUnlock(void) { utils_sys_unlock_cnt(); }
syssts_t chSysGetStatusAndLockX(void) { utils_sys_lock_cnt(); return 0; }
void chSysRestoreStatusX(syssts_t sts) { (void)sts; utils_sys_unlock_cnt(); }
systime_t chVTTimeElapsedSinceX(systime_t start) { return chVTGetSystemTimeX() - start; }
void chSysDisable(void) {}
void events_add(const char *name, float param) { (void)name; (void)param; }

void IWDG_WriteAccessCmd(uint16_t access) { (void)access; }
void IWDG_SetPrescaler(uint8_t prescaler) {
	if (prescaler == IWDG_Prescaler_256) {
		atomic_fetch_add(&g_iwdt_slowest_calls, 1);
	} else if (prescaler == IWDG_Prescaler_4) {
		atomic_fetch_add(&g_iwdt_normal_calls, 1);
	}
}
void IWDG_SetReload(uint16_t reload) { (void)reload; }
void IWDG_ReloadCounter(void) {}
void IWDG_Enable(void) {}
int palReadPad(int port, int pad) { (void)port; (void)pad; return 0; }

void shutdown_set_sampling_disabled_stub(bool disabled) {
	if (g_sys_lock_depth > 0) {
		atomic_fetch_add(&g_shutdown_in_syslock_violations, 1);
	}
	atomic_store(&g_shutdown_sampling_disabled, disabled);
}

static int current_motor_idx(void) {
#ifdef HW_HAS_DUAL_MOTORS
	return (mc_interface_motor_now() == 2) ? 1 : 0;
#else
	return 0;
#endif
}

int mcpwm_foc_isr_motor(void) { return 0; }
bool mcpwm_dc_init_done(void) { return atomic_load(&g_mcpwm_initialized[current_motor_idx()]); }
bool mcpwm_foc_init_done(void) { return atomic_load(&g_mcpwm_initialized[current_motor_idx()]); }
const motor_all_state_t *mcpwm_foc_get_motor_state(bool is_second_motor) {
	return &g_mock_foc_state[is_second_motor ? 1 : 0];
}
bool mcpwm_foc_get_1dof_active(void) { return false; }
bool mcpwm_foc_is_shorted(bool is_second_motor) { (void)is_second_motor; return false; }
void mcpwm_foc_short_phases(bool is_second_motor) { (void)is_second_motor; }
void mcpwm_foc_update_openloop_phase(float current, float phase) { (void)current; (void)phase; }

mc_state mcpwm_dc_get_state(void) {
	return (mc_state)atomic_load(&g_motor_state[current_motor_idx()]);
}

mc_state mcpwm_foc_get_state(void) {
	return (mc_state)atomic_load(&g_motor_state[current_motor_idx()]);
}

static void record_motor_release(int idx) {
	if (atomic_load(&g_motor_stuck_running[idx])) {
		return;
	}
	if (atomic_load(&g_release_delay_ms[idx]) <= 0) {
		atomic_store(&g_motor_state[idx], MC_STATE_OFF);
		atomic_store(&g_release_pending[idx], false);
	} else if (!atomic_load(&g_release_pending[idx]) &&
			atomic_load(&g_motor_state[idx]) != MC_STATE_OFF) {
		atomic_store(&g_release_cmd_time_ms[idx], ST2MS(chVTGetSystemTimeX()));
		atomic_store(&g_release_pending[idx], true);
	}
}

void mcpwm_dc_release_motor(void) {
	int idx = current_motor_idx();
	if (!atomic_load(&g_mcpwm_initialized[idx])) {
		atomic_fetch_add(&g_uninit_release_violations, 1);
	}
	record_motor_release(idx);
}
void mcpwm_foc_release_motor(void) {
	int idx = current_motor_idx();
	if (!atomic_load(&g_mcpwm_initialized[idx])) {
		atomic_fetch_add(&g_uninit_release_violations, 1);
	}
	record_motor_release(idx);
}
void mcpwm_dc_stop_pwm(void) { record_motor_release(current_motor_idx()); }

static void record_motor_energize(int idx) {
	atomic_fetch_add(&g_energize_calls, 1);
	if (atomic_load(&g_flash_unlocked)) {
		atomic_fetch_add(&g_energize_while_flash_unlocked, 1);
	}
	if (mc_interface_maintenance_is_inhibited()) {
		atomic_fetch_add(&g_energize_while_inhibited, 1);
	}
	atomic_store(&g_release_pending[idx], false);
	atomic_store(&g_motor_state[idx], MC_STATE_RUNNING);
}

void mcpwm_dc_set_duty(float d) { (void)d; record_motor_energize(current_motor_idx()); }
void mcpwm_foc_set_duty(float d) { (void)d; record_motor_energize(current_motor_idx()); }
void mcpwm_dc_set_current(float c) { (void)c; record_motor_energize(current_motor_idx()); }
void mcpwm_foc_set_current(float c) { (void)c; record_motor_energize(current_motor_idx()); }
void mcpwm_dc_set_brake_current(float c) { (void)c; record_motor_energize(current_motor_idx()); }
void mcpwm_foc_set_brake_current(float c) { (void)c; record_motor_energize(current_motor_idx()); }

static void check_flash_safety_invariants(void) {
	if (!mc_interface_maintenance_is_inhibited() ||
			!mc_interface_are_motors_released() ||
			atomic_load(&g_global_sys_lock_depth) <= 0) {
		atomic_fetch_add(&g_flash_safety_violations, 1);
	}
}

void FLASH_Unlock(void) {
	check_flash_safety_invariants();
	atomic_store(&g_flash_unlocked, true);
	atomic_fetch_add(&g_flash_unlock_calls, 1);
}

void FLASH_Lock(void) {
	atomic_store(&g_flash_unlocked, false);
	atomic_fetch_add(&g_flash_lock_calls, 1);
}

void FLASH_ClearFlag(uint32_t flag) { (void)flag; }

FLASH_Status FLASH_EraseSector(uint32_t sector, uint8_t vr) {
	(void)sector; (void)vr;
	check_flash_safety_invariants();
	atomic_fetch_add(&g_flash_erase_calls, 1);
	return atomic_load(&g_inject_flash_error) ? FLASH_ERROR_OPERATION : FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramByte(uint32_t addr, uint8_t data) {
	(void)addr; (void)data;
	check_flash_safety_invariants();
	atomic_fetch_add(&g_flash_program_calls, 1);
	return atomic_load(&g_inject_flash_error) ? FLASH_ERROR_PROGRAM : FLASH_COMPLETE;
}

/* ---------- Test helpers ---------- */

static void reset_env(bool virtual_clock) {
	atomic_store(&g_use_virtual_clock, virtual_clock);
	atomic_store(&g_virtual_ticks, 0);
	atomic_store(&g_motor_state[0], MC_STATE_OFF);
	atomic_store(&g_motor_state[1], MC_STATE_OFF);
	atomic_store(&g_release_delay_ms[0], 0);
	atomic_store(&g_release_delay_ms[1], 0);
	atomic_store(&g_release_cmd_time_ms[0], 0);
	atomic_store(&g_release_cmd_time_ms[1], 0);
	atomic_store(&g_release_pending[0], false);
	atomic_store(&g_release_pending[1], false);
	atomic_store(&g_motor_stuck_running[0], false);
	atomic_store(&g_motor_stuck_running[1], false);

	atomic_store(&g_energize_calls, 0);
	atomic_store(&g_energize_while_flash_unlocked, 0);
	atomic_store(&g_energize_while_inhibited, 0);
	atomic_store(&g_flash_unlock_calls, 0);
	atomic_store(&g_flash_lock_calls, 0);
	atomic_store(&g_flash_program_calls, 0);
	atomic_store(&g_flash_erase_calls, 0);
	atomic_store(&g_flash_safety_violations, 0);
	atomic_store(&g_flash_unlocked, false);
	atomic_store(&g_iwdt_slowest_calls, 0);
	atomic_store(&g_iwdt_normal_calls, 0);
	atomic_store(&g_shutdown_sampling_disabled, false);
	atomic_store(&g_shutdown_in_syslock_violations, 0);
	atomic_store(&g_mcpwm_initialized[0], true);
	atomic_store(&g_mcpwm_initialized[1], true);
	atomic_store(&g_uninit_release_violations, 0);
	init_done = true;
	atomic_store(&g_inject_reenergize_on_syslock_nth, 0);
	atomic_store(&g_inject_flash_error, false);
	atomic_store(&g_tick_spam_timeout_thread, false);

	__atomic_store_n(&m_maintenance_inhibit_count, 0U, __ATOMIC_RELEASE);
	m_maintenance_post_ignore_ms = 0;
	memset((void *)&m_motor_1, 0, sizeof(m_motor_1));
	m_motor_1.m_conf.motor_type = MOTOR_TYPE_FOC;
#ifdef HW_HAS_DUAL_MOTORS
	memset((void *)&m_motor_2, 0, sizeof(m_motor_2));
	m_motor_2.m_conf.motor_type = MOTOR_TYPE_FOC;
#endif
	mc_interface_select_motor_thread(1);
}

/* ---------- Tests ---------- */

static void test_clobber_resistance_timeout_thread(void) {
	reset_env(true);

	CHECK(mc_interface_maintenance_inhibit_acquire(3.0f), "acquire should succeed when motors off");
	CHECK(mc_interface_maintenance_is_inhibited(), "interlock must be active");

	/* Simulate timeout_thread calling unlock, brake current, and ignore_input_both(20) */
	mc_interface_unlock();
	mc_interface_ignore_input_both(20);
	m_motor_1.m_ignore_iterations = 0;
#ifdef HW_HAS_DUAL_MOTORS
	m_motor_2.m_ignore_iterations = 0;
#endif

	CHECK(mc_interface_maintenance_is_inhibited(),
			"ignore_input_both(20) / countdown expiry must not clear maintenance interlock");
	CHECK(mc_interface_try_input() != 0, "try_input must stay blocked");

	mc_interface_select_motor_thread(1);
	mc_interface_set_brake_current(15.0f);
	mc_interface_set_current(10.0f);
	mc_interface_set_duty(0.5f);
#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	mc_interface_set_brake_current(15.0f);
	mc_interface_set_current(10.0f);
	mc_interface_set_duty(0.5f);
	mc_interface_select_motor_thread(1);
#endif
	CHECK(atomic_load(&g_energize_calls) == 0U,
			"no motor energizing calls may pass while interlock is active");
	CHECK(mc_interface_maintenance_is_safe(), "motors must stay released");

	/* Releasing must install post_ignore_ms without shrinking a larger fault ignore window */
	m_motor_1.m_ignore_iterations = 500;
	mc_interface_maintenance_inhibit_release(100);
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock must clear on release");
	CHECK(m_motor_1.m_ignore_iterations == 500,
			"release must not shrink a longer existing ignore window (got %d)",
			m_motor_1.m_ignore_iterations);
#ifdef HW_HAS_DUAL_MOTORS
	CHECK(m_motor_2.m_ignore_iterations == 100,
			"release must install post_ignore_ms when smaller (got %d)",
			m_motor_2.m_ignore_iterations);
#endif
}

static void test_long_release_wait_never_expires(void) {
	reset_env(true);

	atomic_store(&g_motor_state[0], MC_STATE_RUNNING);
	atomic_store(&g_release_delay_ms[0], 2800);
#ifdef HW_HAS_DUAL_MOTORS
	atomic_store(&g_motor_state[1], MC_STATE_RUNNING);
	/* Exceeds the old 5000 ms countdown window */
	atomic_store(&g_release_delay_ms[1], 5500);
#endif
	atomic_store(&g_tick_spam_timeout_thread, true);

	CHECK(mc_interface_maintenance_inhibit_acquire(6.0f),
			"acquire(6.0f) must hold inhibit beyond 5000 ms until all motors stop");
	CHECK(mc_interface_maintenance_is_safe(), "motors must be released and inhibited");
	CHECK(atomic_load(&g_energize_calls) == 0U,
			"spamming timeout_thread + current cmds during 5.5s wait must not energize motors");

	mc_interface_maintenance_inhibit_release(100);
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock cleared after release");
}

static void test_timeout_unwinds_and_nan_safe(void) {
	reset_env(true);

	atomic_store(&g_motor_state[0], MC_STATE_RUNNING);
	atomic_store(&g_motor_stuck_running[0], true);

	CHECK(!mc_interface_maintenance_inhibit_acquire(0.05f),
			"acquire must fail when motor refuses to release");
	CHECK(!mc_interface_maintenance_is_inhibited(),
			"failed acquire must unwind refcount");
	CHECK(mc_interface_try_input() == 0,
			"normal motor input must not remain stuck inhibited after failed acquire");

	/* NaN and negative timeout must fail closed immediately without hanging */
	CHECK(!mc_interface_maintenance_inhibit_acquire(NAN), "NaN timeout must fail closed");
	CHECK(!mc_interface_maintenance_is_inhibited(), "NaN timeout must unwind refcount");
	CHECK(!mc_interface_maintenance_inhibit_acquire(-1.0f), "negative timeout must fail closed");
	CHECK(!mc_interface_maintenance_is_inhibited(), "negative timeout must unwind refcount");
}

static void test_refcount_overlapping_holders(void) {
	reset_env(true);

	CHECK(mc_interface_maintenance_inhibit_acquire(1.0f), "first acquire");
	CHECK(mc_interface_maintenance_inhibit_acquire(1.0f), "second acquire");

	/* An earlier flash failure must preserve its longer settle window until the
	 * last overlapping holder releases, even if that holder requests only 100ms. */
	mc_interface_maintenance_inhibit_release(5000);
	CHECK(mc_interface_maintenance_is_inhibited(),
			"interlock must remain active while second holder still holds it");
	CHECK(mc_interface_try_input() != 0, "input must remain blocked");
	CHECK(m_motor_1.m_ignore_iterations == 0,
			"post_ignore_ms must wait until final holder releases");
#ifdef HW_HAS_DUAL_MOTORS
	CHECK(m_motor_2.m_ignore_iterations == 0,
			"motor 2 post_ignore_ms must wait until final holder releases");
#endif

	mc_interface_maintenance_inhibit_release(100);
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock clears on final release");
	CHECK(m_motor_1.m_ignore_iterations == 5000,
			"longest post_ignore_ms applied on final release (got %d)", m_motor_1.m_ignore_iterations);
#ifdef HW_HAS_DUAL_MOTORS
	CHECK(m_motor_2.m_ignore_iterations == 5000,
			"longest post_ignore_ms applied to motor 2 (got %d)", m_motor_2.m_ignore_iterations);
#endif

	/* A completed cycle must not leak its pending timeout into the next one. */
	m_motor_1.m_ignore_iterations = 0;
#ifdef HW_HAS_DUAL_MOTORS
	m_motor_2.m_ignore_iterations = 0;
#endif
	CHECK(mc_interface_maintenance_inhibit_acquire(1.0f), "next-cycle acquire");
	mc_interface_maintenance_inhibit_release(100);
	CHECK(m_motor_1.m_ignore_iterations == 100,
			"completed cooldown must reset before the next cycle (got %d)", m_motor_1.m_ignore_iterations);
#ifdef HW_HAS_DUAL_MOTORS
	CHECK(m_motor_2.m_ignore_iterations == 100,
			"motor 2 cooldown must reset before the next cycle (got %d)", m_motor_2.m_ignore_iterations);
#endif
}

static void test_flash_helper_final_check_and_error_paths(void) {
	/* Case A: motor fails to release -> FLASH_Unlock must NEVER be called */
	reset_env(true);
	atomic_store(&g_motor_state[0], MC_STATE_RUNNING);
	atomic_store(&g_motor_stuck_running[0], true);

	uint8_t buf[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
	CHECK(!flash_helper_write_nvm(buf, sizeof(buf), 0),
			"write_nvm must fail when motor stays running");
	CHECK(atomic_load(&g_flash_unlock_calls) == 0U,
			"FLASH_Unlock must not be called when motor release times out");
	CHECK(atomic_load(&g_flash_program_calls) == 0U,
			"FLASH_ProgramByte must not be called on timeout");
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock unwound");

	/* Case B: motor re-energizes right between acquire (1st sys_lock) and
	 * timeout_flash_lock critical section (after IWDT_slowest) ->
	 * final mc_interface_maintenance_is_safe() check must abort before FLASH_Unlock
	 * and unwind IWDT + shutdown sampling outside the system lock. */
	reset_env(true);
	atomic_store(&g_inject_reenergize_on_syslock_nth, 2);

	CHECK(flash_helper_erase_new_app(1024) == 100U,
			"erase_new_app must return 100 when final safety re-check fails");
	CHECK(atomic_load(&g_flash_unlock_calls) == 0U,
			"FLASH_Unlock must be blocked by final safety re-check");
	CHECK(atomic_load(&g_flash_erase_calls) == 0U,
			"FLASH_EraseSector must be blocked by final safety re-check");
	CHECK(atomic_load(&g_iwdt_slowest_calls) == 1U && atomic_load(&g_iwdt_normal_calls) == 1U,
			"IWDG slow mode must be restored on final safety check failure (%u vs %u)",
			atomic_load(&g_iwdt_slowest_calls), atomic_load(&g_iwdt_normal_calls));
	CHECK(!atomic_load(&g_shutdown_sampling_disabled),
			"shutdown sampling must be re-enabled on final safety check failure");
	CHECK(atomic_load(&g_shutdown_in_syslock_violations) == 0U,
			"SHUTDOWN_SET_SAMPLING_DISABLED must never be called inside system lock");
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock unwound");

	/* Case C: normal write_nvm succeeds with invariants verified */
	reset_env(true);
	CHECK(flash_helper_write_nvm(buf, sizeof(buf), 0), "normal write_nvm must succeed");
	CHECK(atomic_load(&g_flash_unlock_calls) == 1U && atomic_load(&g_flash_lock_calls) == 1U,
			"flash must be unlocked and re-locked once");
	CHECK(atomic_load(&g_flash_program_calls) == sizeof(buf), "all bytes programmed");
	CHECK(atomic_load(&g_flash_safety_violations) == 0U, "zero flash safety violations");
	CHECK(m_motor_1.m_ignore_iterations == 100, "100 ms post-flash settle window installed");

	/* Case D: flash program error locks flash and installs 5000 ms settle window */
	reset_env(true);
	atomic_store(&g_inject_flash_error, true);
	CHECK(!flash_helper_write_nvm(buf, sizeof(buf), 0), "write_nvm must fail on flash error");
	CHECK(atomic_load(&g_flash_unlock_calls) == 1U && atomic_load(&g_flash_lock_calls) == 1U,
			"flash must still be re-locked on error");
	CHECK(!atomic_load(&g_flash_unlocked), "flash must not remain unlocked");
	CHECK(m_motor_1.m_ignore_iterations == 5000, "5000 ms post-error settle window installed");
	CHECK(atomic_load(&g_shutdown_in_syslock_violations) == 0U,
			"SHUTDOWN_SET_SAMPLING_DISABLED must never be called inside system lock");
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock released on error");

	/* Case E: erase_sector error (via flash_helper_erase_bootloader) keeps 5000 ms settle window */
	reset_env(true);
	atomic_store(&g_inject_flash_error, true);
	CHECK(flash_helper_erase_bootloader() != FLASH_COMPLETE, "erase_bootloader must propagate error");
	CHECK(m_motor_1.m_ignore_iterations == 5000, "5000 ms post-error settle window on erase_sector failure");
	CHECK(!atomic_load(&g_shutdown_sampling_disabled), "shutdown sampling re-enabled after erase error");
	CHECK(!mc_interface_maintenance_is_inhibited(), "interlock released on erase error");
}

static atomic_bool g_stress_stop = false;

static void *worker_flash_helper(void *arg) {
	(void)arg;
	uint8_t data[16] = { 0xA5 };
	for (int i = 0; i < 60; i++) {
		bool ok = flash_helper_write_nvm(data, sizeof(data), 0);
		if (!ok) {
			CHECK(false, "flash_helper_write_nvm unexpectedly failed during stress");
		}
		usleep(200);
	}
	return NULL;
}

static void *worker_eeprom_sim(void *arg) {
	(void)arg;
	for (int i = 0; i < 60; i++) {
		if (timeout_flash_lock()) {
			FLASH_ProgramByte(0x08004000U, 0x5AU);
			timeout_flash_unlock(100);
		}
		usleep(150);
	}
	return NULL;
}

static void *worker_timeout_spam(void *arg) {
	(void)arg;
	while (!atomic_load(&g_stress_stop)) {
		utils_sys_lock_cnt();
		mc_interface_unlock();
		mc_interface_select_motor_thread(1);
		mc_interface_set_brake_current(15.0f);
#ifdef HW_HAS_DUAL_MOTORS
		mc_interface_select_motor_thread(2);
		mc_interface_set_brake_current(15.0f);
#endif
		mc_interface_ignore_input_both(20);
		utils_sys_unlock_cnt();
		usleep(50);
	}
	return NULL;
}

static void *worker_drive_spam(void *arg) {
	(void)arg;
	while (!atomic_load(&g_stress_stop)) {
		utils_sys_lock_cnt();
		mc_interface_select_motor_thread(1);
		mc_interface_set_current(12.0f);
		mc_interface_set_duty(0.25f);
#ifdef HW_HAS_DUAL_MOTORS
		mc_interface_select_motor_thread(2);
		mc_interface_set_current(12.0f);
		mc_interface_set_duty(0.25f);
#endif
		utils_sys_unlock_cnt();
		usleep(50);
	}
	return NULL;
}

static void test_pthread_concurrency_stress(void) {
	reset_env(false);
	atomic_store(&g_stress_stop, false);

	pthread_t t_flash, t_eeprom, t_timeout, t_drive;
	pthread_create(&t_timeout, NULL, worker_timeout_spam, NULL);
	pthread_create(&t_drive, NULL, worker_drive_spam, NULL);
	pthread_create(&t_flash, NULL, worker_flash_helper, NULL);
	pthread_create(&t_eeprom, NULL, worker_eeprom_sim, NULL);

	pthread_join(t_flash, NULL);
	pthread_join(t_eeprom, NULL);
	atomic_store(&g_stress_stop, true);
	pthread_join(t_timeout, NULL);
	pthread_join(t_drive, NULL);

	CHECK(atomic_load(&g_flash_safety_violations) == 0U,
			"zero flash safety violations under concurrent stress (got %u)",
			atomic_load(&g_flash_safety_violations));
	CHECK(atomic_load(&g_energize_while_flash_unlocked) == 0U,
			"motor must never energize while flash is unlocked (got %u)",
			atomic_load(&g_energize_while_flash_unlocked));
	CHECK(!mc_interface_maintenance_is_inhibited(),
			"interlock refcount must return to 0 after all workers finish");
	CHECK(atomic_load(&g_flash_unlock_calls) == atomic_load(&g_flash_lock_calls),
			"flash unlock/lock counts must match (%u vs %u)",
			atomic_load(&g_flash_unlock_calls), atomic_load(&g_flash_lock_calls));
}

static void test_pre_init_release_override_guarded(void) {
	reset_env(true);
	atomic_store(&g_mcpwm_initialized[0], false);
	atomic_store(&g_mcpwm_initialized[1], false);
	m_motor_1.m_conf.motor_type = MOTOR_TYPE_DC;
#ifdef HW_HAS_DUAL_MOTORS
	m_motor_2.m_conf.motor_type = MOTOR_TYPE_FOC;
#endif

	CHECK(mc_interface_maintenance_inhibit_acquire(3.0f),
			"pre-init maintenance inhibit must succeed without touching uninitialized motor hardware");
	CHECK(atomic_load(&g_uninit_release_violations) == 0U,
			"mc_interface_release_motor_override must skip uninitialized mcpwm_dc/mcpwm_foc (got %u violations)",
			atomic_load(&g_uninit_release_violations));
	mc_interface_maintenance_inhibit_release(100);

	m_motor_1.m_conf.motor_type = MOTOR_TYPE_FOC;
#ifdef HW_HAS_DUAL_MOTORS
	m_motor_2.m_conf.motor_type = MOTOR_TYPE_DC;
#endif
	CHECK(mc_interface_maintenance_inhibit_acquire(3.0f),
			"pre-init FOC maintenance inhibit must succeed cleanly");
	CHECK(atomic_load(&g_uninit_release_violations) == 0U,
			"mc_interface_release_motor_override must skip uninitialized FOC/DC (got %u violations)",
			atomic_load(&g_uninit_release_violations));
	mc_interface_maintenance_inhibit_release(100);
}

int main(void) {
	test_pre_init_release_override_guarded();
	test_clobber_resistance_timeout_thread();
	test_long_release_wait_never_expires();
	test_timeout_unwinds_and_nan_safe();
	test_refcount_overlapping_holders();
	test_flash_helper_final_check_and_error_paths();
	test_pthread_concurrency_stress();

	if (g_failures > 0) {
		fprintf(stderr, "FAILED: %d failure(s)\n", g_failures);
		return 1;
	}

#ifdef HW_HAS_DUAL_MOTORS
	printf("PASS: all motor maintenance interlock tests passed (HW_HAS_DUAL_MOTORS)\n");
#else
	printf("PASS: all motor maintenance interlock tests passed (single-motor)\n");
#endif
	return 0;
}
