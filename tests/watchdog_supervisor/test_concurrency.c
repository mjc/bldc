/*
 * Real POSIX pthread concurrency test for timeout.c maintenance ownership.
 *
 * Backs ChibiOS chMtxLock()/chMtxUnlock() with a real pthread_mutex_t and
 * races competing flash-maintenance and diagnostic callers against a live
 * supervisor/feeder thread. A single-core CPU mutex (g_core_mtx) models the
 * single-core STM32 execution constraint: workers release the CPU whenever
 * sleeping or blocking on wdt_maint_mtx (allowing genuine interleaving and
 * preemption), while holding the CPU during non-blocking steps and across
 * utils_sys_lock_cnt() critical sections just like Cortex-M4 PRIMASK.
 */

#define _POSIX_C_SOURCE 200809L
#define _GNU_SOURCE

#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "test_stubs.h"

mock_iwdg_regs_t mock_iwdg_regs;
mock_exti_regs_t mock_exti_regs;
CrashInfo crash_info;

static pthread_mutex_t g_core_mtx = PTHREAD_MUTEX_INITIALIZER;
static uint32_t g_sys_ticks = 1000u;
static int g_sys_lock_cnt = 0;
static bool g_shutdown_sampling_disabled = false;
static uint32_t g_shutdown_under_lock_errors = 0;
static uint32_t g_halt_count = 0;
static int g_ignore_input_ms = 0;
static uint32_t g_iwdg_reloads = 0;

/* Shared peripheral invariants checked under competing flash callers */
static int g_active_owners = 0;
static int g_flash_unlocked = 0;
static uint32_t g_overlap_errors = 0;
static uint32_t g_flash_race_errors = 0;
static uint32_t g_ignore_clobber_errors = 0;
static uint32_t g_contended_acquisitions = 0;
static bool g_stop_feeder = false;
static int g_selected_motor = 1;
static mc_state g_motor_state[2] = {MC_STATE_OFF, MC_STATE_OFF};

static void sleep_us(uint32_t us) {
	struct timespec ts;
	ts.tv_sec = (time_t)(us / 1000000u);
	ts.tv_nsec = (long)((us % 1000000u) * 1000u);
	nanosleep(&ts, NULL);
}

static void worker_sleep_us(uint32_t us) {
	/* Yield the simulated single core while sleeping outside utils_sys_lock_cnt(). */
	pthread_mutex_unlock(&g_core_mtx);
	sleep_us(us);
	pthread_mutex_lock(&g_core_mtx);
}

mock_iwdg_regs_t *mock_iwdg_access(void) {
	return &mock_iwdg_regs;
}

systime_t chVTGetSystemTimeX(void) {
	return __atomic_load_n(&g_sys_ticks, __ATOMIC_ACQUIRE);
}

void chSysLock(void) {}
void chSysUnlock(void) {}

void chMtxLock(mutex_t *mp) {
	/* Never hold g_core_mtx while blocking on a ChibiOS mutex. */
	pthread_mutex_unlock(&g_core_mtx);
	int result = pthread_mutex_trylock(&mp->mtx);
	if (result == EBUSY) {
		__atomic_fetch_add(&g_contended_acquisitions, 1u, __ATOMIC_RELAXED);
		pthread_mutex_lock(&mp->mtx);
	} else if (result != 0) {
		fprintf(stderr, "FAIL: pthread_mutex_trylock returned %d\n", result);
		abort();
	}
	pthread_mutex_lock(&g_core_mtx);
}

void chMtxUnlock(mutex_t *mp) {
	pthread_mutex_unlock(&mp->mtx);
}

void utils_sys_lock_cnt(void) {
	/* Already running on the single core; increment lock depth so no sleep yields it. */
	__atomic_fetch_add(&g_sys_lock_cnt, 1, __ATOMIC_ACQ_REL);
}

void utils_sys_unlock_cnt(void) {
	if (__atomic_load_n(&g_sys_lock_cnt, __ATOMIC_ACQUIRE) > 0) {
		__atomic_fetch_sub(&g_sys_lock_cnt, 1, __ATOMIC_ACQ_REL);
	}
}

void chSysHalt(const char *reason) {
	(void)reason;
	__atomic_fetch_add(&g_halt_count, 1u, __ATOMIC_RELAXED);
}

void chRegSetThreadName(const char *name) { (void)name; }

void chThdSleepMilliseconds(uint32_t ms) {
	/* Real OS sleep (scaled to 200 us per simulated ms for fast execution) */
	worker_sleep_us(ms * 200u);
}

systime_t chThdSleepUntilWindowed(systime_t prev, systime_t next) {
	(void)prev;
	return next;
}

void *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)size;
	(void)prio;
	(void)pf;
	(void)arg;
	return wsp;
}

void IWDG_WriteAccessCmd(uint16_t access) { (void)access; }
void IWDG_SetPrescaler(uint8_t prescaler) { (void)prescaler; }
void IWDG_SetReload(uint16_t reload) { (void)reload; }
void IWDG_ReloadCounter(void) {
	__atomic_fetch_add(&g_iwdg_reloads, 1u, __ATOMIC_RELAXED);
}
void IWDG_Enable(void) {}

void SHUTDOWN_SET_SAMPLING_DISABLED(bool disabled) {
	if (__atomic_load_n(&g_sys_lock_cnt, __ATOMIC_ACQUIRE) > 0) {
		__atomic_fetch_add(&g_shutdown_under_lock_errors, 1u, __ATOMIC_RELAXED);
	}
	__atomic_store_n(&g_shutdown_sampling_disabled, disabled, __ATOMIC_RELEASE);
}

int palReadPad(int port, int pin) { (void)port; (void)pin; return 0; }
float ADC_VOLTS(int ind) { (void)ind; return 0.0f; }
void mc_interface_release_motor_override(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int motor) { g_selected_motor = motor; }
int mc_interface_get_motor_thread(void) { return g_selected_motor; }
mc_state mc_interface_get_state(void) { return g_motor_state[g_selected_motor - 1]; }
void mc_interface_set_brake_current(float current) { (void)current; }
void mc_interface_ignore_input_both(int time_ms) {
	__atomic_store_n(&g_ignore_input_ms, time_ms, __ATOMIC_RELEASE);
}

#include "../../timeout.c"

static void *feeder_supervisor_thread(void *arg) {
	(void)arg;
	uint32_t ms = 0;
	while (!__atomic_load_n(&g_stop_feeder, __ATOMIC_ACQUIRE)) {
		sleep_us(200u); /* 1 simulated ms */
		pthread_mutex_lock(&g_core_mtx);
		/* Advance SysTick and run supervisor only when the single core is free */
		__atomic_fetch_add(&g_sys_ticks, MS2ST(1), __ATOMIC_RELEASE);
		ms++;
		timeout_feed_WDT(THREAD_MCPWM);
		if ((ms % 5u) == 0u) {
			timeout_feed_WDT(THREAD_CANBUS);
		}
		if ((ms % 10u) == 0u) {
			timeout_thread_step();
		}
		wdt_supervisor_check_and_kick();
		pthread_mutex_unlock(&g_core_mtx);
	}
	return NULL;
}

typedef struct {
	int id;
	int iterations;
	int successes;
} worker_arg_t;

static void *flash_worker_thread(void *arg) {
	worker_arg_t *w = (worker_arg_t *)arg;
	pthread_mutex_lock(&g_core_mtx);
	for (int i = 0; i < w->iterations; i++) {
		if (!timeout_wdt_maintenance_acquire()) {
			continue;
		}

		/* Verify exclusive ownership across motor preparation + flash access */
		int owners = __atomic_fetch_add(&g_active_owners, 1, __ATOMIC_ACQ_REL) + 1;
		if (owners != 1) {
			__atomic_fetch_add(&g_overlap_errors, 1u, __ATOMIC_RELAXED);
		}

		mc_interface_ignore_input_both(5000);
		worker_sleep_us(150u); /* Simulate motor-release wait while holding maintenance ownership */

		if (__atomic_load_n(&g_ignore_input_ms, __ATOMIC_ACQUIRE) != 5000) {
			__atomic_fetch_add(&g_ignore_clobber_errors, 1u, __ATOMIC_RELAXED);
		}

		if (!timeout_wdt_maintenance_enter()) {
			mc_interface_ignore_input_both(100);
			__atomic_fetch_sub(&g_active_owners, 1, __ATOMIC_ACQ_REL);
			timeout_wdt_maintenance_release();
			continue;
		}

		/* Simulate FLASH_Unlock -> program -> FLASH_Lock strictly inside enter/exit
		 * while holding g_core_mtx (modeling PRIMASK / utils_sys_lock_cnt()). */
		int unlocked = __atomic_fetch_add(&g_flash_unlocked, 1, __ATOMIC_ACQ_REL) + 1;
		if (unlocked != 1) {
			__atomic_fetch_add(&g_flash_race_errors, 1u, __ATOMIC_RELAXED);
		}
		sleep_us(250u); /* Hold core across flash programming under locked scheduler */
		if (__atomic_load_n(&g_flash_unlocked, __ATOMIC_ACQUIRE) != 1) {
			__atomic_fetch_add(&g_flash_race_errors, 1u, __ATOMIC_RELAXED);
		}
		if (__atomic_load_n(&g_ignore_input_ms, __ATOMIC_ACQUIRE) != 5000) {
			__atomic_fetch_add(&g_ignore_clobber_errors, 1u, __ATOMIC_RELAXED);
		}
		__atomic_fetch_sub(&g_flash_unlocked, 1, __ATOMIC_ACQ_REL);

		mc_interface_ignore_input_both(100);
		__atomic_fetch_sub(&g_active_owners, 1, __ATOMIC_ACQ_REL);
		timeout_wdt_maintenance_exit();
		w->successes++;
	}
	pthread_mutex_unlock(&g_core_mtx);
	return NULL;
}

static void *diagnostic_worker_thread(void *arg) {
	worker_arg_t *w = (worker_arg_t *)arg;
	pthread_mutex_lock(&g_core_mtx);
	for (int i = 0; i < w->iterations; i++) {
		if (!timeout_wdt_diagnostic_enter()) {
			continue;
		}
		int owners = __atomic_fetch_add(&g_active_owners, 1, __ATOMIC_ACQ_REL) + 1;
		if (owners != 1) {
			__atomic_fetch_add(&g_overlap_errors, 1u, __ATOMIC_RELAXED);
		}
		worker_sleep_us(200u); /* Simulate double-pulse test without holding sys lock */
		__atomic_fetch_sub(&g_active_owners, 1, __ATOMIC_ACQ_REL);
		timeout_wdt_diagnostic_exit();
		w->successes++;
	}
	pthread_mutex_unlock(&g_core_mtx);
	return NULL;
}

static bool join_with_timeout(pthread_t thread, const char *name) {
	struct timespec deadline;
	clock_gettime(CLOCK_REALTIME, &deadline);
	deadline.tv_sec += 30;
	int result = pthread_timedjoin_np(thread, NULL, &deadline);
	if (result != 0) {
		fprintf(stderr, "FAIL: timed out joining %s (pthread error %d)\n", name, result);
		return false;
	}
	return true;
}

int main(void) {
	timeout_init();

	pthread_t feeder;
	pthread_t w1, w2, w_diag;
	worker_arg_t a1 = { .id = 1, .iterations = 30, .successes = 0 };
	worker_arg_t a2 = { .id = 2, .iterations = 30, .successes = 0 };
	worker_arg_t a_diag = { .id = 3, .iterations = 20, .successes = 0 };

	if (pthread_create(&feeder, NULL, feeder_supervisor_thread, NULL) != 0) {
		fprintf(stderr, "FAIL: failed to create feeder thread\n");
		return 1;
	}

	/* Hold real maintenance ownership until a worker is observed blocked on it.
	 * This guarantees the test exercises contention instead of relying on host
	 * thread scheduling to overlap the stress workers. */
	pthread_mutex_lock(&g_core_mtx);
	if (!timeout_wdt_maintenance_acquire()) {
		fprintf(stderr, "FAIL: could not acquire setup maintenance ownership\n");
		return 1;
	}
	if (pthread_create(&w1, NULL, flash_worker_thread, &a1) != 0 ||
			pthread_create(&w2, NULL, flash_worker_thread, &a2) != 0 ||
			pthread_create(&w_diag, NULL, diagnostic_worker_thread, &a_diag) != 0) {
		fprintf(stderr, "FAIL: failed to create worker threads\n");
		return 1;
	}
	for (unsigned int tries = 0; tries < 1000u &&
			__atomic_load_n(&g_contended_acquisitions, __ATOMIC_ACQUIRE) == 0u; tries++) {
		worker_sleep_us(1000u);
	}
	if (__atomic_load_n(&g_contended_acquisitions, __ATOMIC_ACQUIRE) == 0u) {
		fprintf(stderr, "FAIL: no worker attempted maintenance while another caller owned it\n");
		return 1;
	}
	timeout_wdt_maintenance_release();
	pthread_mutex_unlock(&g_core_mtx);

	if (!join_with_timeout(w1, "flash worker 1") ||
			!join_with_timeout(w2, "flash worker 2") ||
			!join_with_timeout(w_diag, "diagnostic worker")) {
		return 1;
	}
	__atomic_store_n(&g_stop_feeder, true, __ATOMIC_RELEASE);
	if (!join_with_timeout(feeder, "supervisor feeder")) {
		return 1;
	}

	int failures = 0;
	if (a1.successes != a1.iterations || a2.successes != a2.iterations ||
			a_diag.successes != a_diag.iterations) {
		fprintf(stderr, "FAIL: expected %d+%d+%d successes, got %d+%d+%d\n",
				a1.iterations, a2.iterations, a_diag.iterations,
				a1.successes, a2.successes, a_diag.successes);
		failures++;
	}
	if (g_overlap_errors != 0u) {
		fprintf(stderr, "FAIL: concurrent maintenance ownership overlap (%u)\n", g_overlap_errors);
		failures++;
	}
	if (g_contended_acquisitions == 0u) {
		fprintf(stderr, "FAIL: maintenance ownership contention was not exercised\n");
		failures++;
	}
	if (g_flash_race_errors != 0u) {
		fprintf(stderr, "FAIL: flash unlock/lock race detected (%u)\n", g_flash_race_errors);
		failures++;
	}
	if (g_ignore_clobber_errors != 0u) {
		fprintf(stderr, "FAIL: motor inhibition clobbered across threads (%u)\n", g_ignore_clobber_errors);
		failures++;
	}
	if (g_shutdown_under_lock_errors != 0u) {
		fprintf(stderr, "FAIL: SHUTDOWN_SET_SAMPLING_DISABLED called under sys lock (%u)\n",
				g_shutdown_under_lock_errors);
		failures++;
	}
	if (g_halt_count != 0u) {
		fprintf(stderr, "FAIL: unexpected chSysHalt (%u)\n", g_halt_count);
		failures++;
	}
	if (g_active_owners != 0 || g_flash_unlocked != 0 || g_sys_lock_cnt != 0) {
		fprintf(stderr, "FAIL: leaked state (owners=%d flash=%d sys_lock=%d)\n",
				g_active_owners, g_flash_unlocked, g_sys_lock_cnt);
		failures++;
	}

	if (failures > 0) {
		return 1;
	}
	printf("PASS: pthread maintenance API concurrency test passed (%d concurrent transactions, %u IWDG kicks)\n",
			a1.successes + a2.successes + a_diag.successes, g_iwdg_reloads);
	return 0;
}
