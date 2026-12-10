/*
	Copyright 2016 - 2021 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#include "timeout.h"
#include "mc_interface.h"
#include "stm32f4xx_conf.h"
#include "shutdown.h"
#include "utils.h"
#include "main.h"

// Watchdog supervisor configuration.
// Runs above HW IMU, CAN RX (NORMALPRIO + 1), encoder routine_thread
// (NORMALPRIO + 5), and max LispBM native library priority (NORMALPRIO + 5),
// while staying well below fault_stop_thread (HIGHPRIO - 3) and USB OTG
// (HIGHPRIO - 1).
// WDT_DEADLINE_TIMEOUT is 2x timeout_thread's 10 ms period at NORMALPRIO,
// absorbing one delayed cycle while bounding timeout-thread stall duration
// independently of mc_interface_ignore_input_both(20)'s iteration counter.
#define WDT_SUPERVISOR_PRIO			(NORMALPRIO + 6)
#define WDT_SUPERVISOR_PERIOD		MS2ST(1)
#define WDT_DEADLINE_MCPWM			MS2ST(10)
#define WDT_DEADLINE_CANBUS			MS2ST(25)
#define WDT_DEADLINE_TIMEOUT		MS2ST(20)
// Bounded backpressure wait for RECOVERY -> NORMAL before entering flash maintenance.
// Slightly exceeds the longest monitored deadline (25 ms) so healthy subsystems
// complete recovery while stalled ones let wdt_supervisor_thread stop kicking IWDG.
#define WDT_RECOVERY_WAIT_TIMEOUT	MS2ST(30)
// RM0090 §21.3.3: IWDG PVU/RVU clear within 5 LSI cycles (~294 us at 17 kHz min).
// Cap polling so a stuck status flag cannot hang or feed IWDG indefinitely.
#define IWDG_SR_POLL_LIMIT			100000U

// Explicit watchdog supervision state machine:
// NORMAL -> MAINTENANCE -> RECOVERY -> NORMAL.
typedef enum {
	WDT_STATE_NORMAL = 0,
	WDT_STATE_MAINTENANCE,
	WDT_STATE_RECOVERY
} wdt_state_t;

// Private variables
static volatile bool init_done = false;
static volatile systime_t timeout_msec;
static volatile systime_t last_update_time;
static volatile float timeout_brake_current;
static volatile KILL_SW_MODE timeout_kill_sw_mode;
static volatile bool has_timeout;
static volatile bool kill_sw_active;
static volatile bool kill_sw_ext_set = false;
static systime_t feed_timestamp[MAX_THREADS_MONITOR];
static systime_t timeout_thread_timestamp;

typedef struct {
	const systime_t *ts;
	systime_t deadline;
} wdt_channel_cfg_t;

static const wdt_channel_cfg_t wdt_channels[] = {
	{ &feed_timestamp[THREAD_MCPWM], WDT_DEADLINE_MCPWM },
#if CAN_ENABLE
	{ &feed_timestamp[THREAD_CANBUS], WDT_DEADLINE_CANBUS },
#endif
	{ &timeout_thread_timestamp, WDT_DEADLINE_TIMEOUT },
};

#define WDT_NUM_CHANNELS			(sizeof(wdt_channels) / sizeof(wdt_channels[0]))
static uint32_t wdt_state = WDT_STATE_NORMAL;
static systime_t wdt_recovery_baseline[WDT_NUM_CHANNELS];
static systime_t wdt_recovery_start = 0;
static bool wdt_recovery_miss_recorded = false;
static uint32_t wdt_recovery_deadline_misses = 0;
static bool wdt_bootloader_handoff = false;
static MUTEX_DECL(wdt_maint_mtx);

// Threads
static THD_WORKING_AREA(timeout_thread_wa, 256);
static THD_WORKING_AREA(wdt_supervisor_thread_wa, 256);
static THD_FUNCTION(timeout_thread, arg);
static THD_FUNCTION(wdt_supervisor_thread, arg);

static void wdt_reset_feed_timestamps(void) {
	systime_t now = chVTGetSystemTimeX();
	__atomic_signal_fence(__ATOMIC_RELEASE);
	for (int i = 0; i < MAX_THREADS_MONITOR; i++) {
		__atomic_store_n(&feed_timestamp[i], now, __ATOMIC_RELAXED);
	}
	__atomic_store_n(&timeout_thread_timestamp, now, __ATOMIC_RELAXED);
}

static bool wdt_channel_timestamp_is_fresh(size_t idx) {
	systime_t last = __atomic_load_n(wdt_channels[idx].ts, __ATOMIC_RELAXED);
	__atomic_signal_fence(__ATOMIC_ACQUIRE);
	systime_t now = chVTGetSystemTimeX();

	// Reading last before now on this single-core Cortex-M4 guarantees
	// now >= last modulo 2^32 (an ISR preempting between the reads can only
	// advance now), so unsigned subtraction wraps cleanly across 0xFFFFFFFF -> 0
	// without signed half-range ambiguity.
	return (systime_t)(now - last) < wdt_channels[idx].deadline;
}

static bool wdt_all_channels_fresh(void) {
	for (size_t i = 0; i < WDT_NUM_CHANNELS; i++) {
		if (!wdt_channel_timestamp_is_fresh(i)) {
			return false;
		}
	}
	return true;
}

// Intentional recoverable freshness supervision: the 1 ms supervisor records
// an observed recovery-deadline miss once per window and withholds
// IWDG_ReloadCounter(). A deadline that expires and recovers between samples is
// not observed. If a delayed subsystem resumes before hardware IWDG expires,
// supervision resumes instead of forcing a reset.
static bool wdt_recovery_channels_ok(bool *all_recovered_out) {
	bool all_recovered = true;

	for (size_t i = 0; i < WDT_NUM_CHANNELS; i++) {
		systime_t last = __atomic_load_n(wdt_channels[i].ts, __ATOMIC_RELAXED);
		__atomic_signal_fence(__ATOMIC_ACQUIRE);
		systime_t now = chVTGetSystemTimeX();

		if (last != wdt_recovery_baseline[i]) {
			if ((systime_t)(now - last) >= wdt_channels[i].deadline) {
				return false;
			}
		} else {
			all_recovered = false;
			if ((systime_t)(now - wdt_recovery_start) >= wdt_channels[i].deadline) {
				return false;
			}
		}
	}

	if (all_recovered_out != NULL) {
		*all_recovered_out = all_recovered;
	}
	return true;
}

static void wdt_try_complete_recovery(void) {
	bool all_recovered = false;
	if (wdt_recovery_channels_ok(&all_recovered) && all_recovered) {
		uint32_t expected = WDT_STATE_RECOVERY;
		(void)__atomic_compare_exchange_n(&wdt_state, &expected, WDT_STATE_NORMAL,
				false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
	}
}

static bool wdt_supervisor_check_and_kick(void) {
	uint32_t state = __atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE);
	if (state == WDT_STATE_MAINTENANCE) {
		return false;
	}

	if (state == WDT_STATE_RECOVERY) {
		bool all_recovered = false;
		if (!wdt_recovery_channels_ok(&all_recovered)) {
			if (!wdt_recovery_miss_recorded) {
				wdt_recovery_miss_recorded = true;
				__atomic_store_n(&wdt_recovery_deadline_misses,
						wdt_recovery_deadline_misses + 1u, __ATOMIC_RELAXED);
			}
			return false;
		}
		if (all_recovered) {
			uint32_t expected = WDT_STATE_RECOVERY;
			(void)__atomic_compare_exchange_n(&wdt_state, &expected, WDT_STATE_NORMAL,
					false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
		}
	} else {
		if (!wdt_all_channels_fresh()) {
			return false;
		}
	}

	IWDG_ReloadCounter();
	return true;
}

static bool iwdg_wait_sr_clear(void) {
	for (uint32_t i = 0; i < IWDG_SR_POLL_LIMIT; i++) {
		if (((IWDG->SR & IWDG_SR_RVU) == 0) && ((IWDG->SR & IWDG_SR_PVU) == 0)) {
			return true;
		}
	}
	return false;
}

static systime_t wdt_supervisor_sleep_step(systime_t prev) {
	systime_t now = chVTGetSystemTimeX();
	if ((systime_t)(now - prev) >= WDT_SUPERVISOR_PERIOD) {
		prev = now;
	}
	return chThdSleepUntilWindowed(prev, prev + WDT_SUPERVISOR_PERIOD);
}

void timeout_init(void) {
	timeout_msec = 1000;
	last_update_time = 0;
	timeout_brake_current = 0.0;
	timeout_kill_sw_mode = KILL_SW_MODE_DISABLED;
	has_timeout = false;
	kill_sw_active = false;
	wdt_reset_feed_timestamps();
	for (size_t i = 0; i < WDT_NUM_CHANNELS; i++) {
		wdt_recovery_baseline[i] = 0;
	}
	wdt_recovery_start = 0;
	wdt_recovery_miss_recorded = false;
	__atomic_store_n(&wdt_recovery_deadline_misses, 0u, __ATOMIC_RELAXED);
	wdt_bootloader_handoff = false;
	__atomic_store_n(&wdt_state, WDT_STATE_NORMAL, __ATOMIC_RELEASE);
	init_done = true;

	IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);

	// IWDG counter clock: LSI/4
	IWDG_SetPrescaler(IWDG_Prescaler_4);

	/* Set counter reload value to obtain 12ms IWDG TimeOut.
	 *
	 * LSI timer per datasheet is 32KHz typical, but 17KHz min
	 * and 47KHz max over the complete range of operating conditions,
	 * so reload time must ensure watchdog will work correctly under
	 * all conditions.
	 *
	 * Watchdog supervisor runs every 1ms at WDT_SUPERVISOR_PRIO, giving
	 * 11ms nominal margin against the 12ms worst-case timeout when the
	 * wdt clock runs at max freq (47KHz) due to oscillator tolerances.
	 *
	 * t_IWDG(ms) = t_LSI(ms) * 4 * 2^(IWDG_PR[2:0]) * (IWDG_RLR[11:0] + 1)
	 * t_LSI(ms) [MAX] = 0.021276ms
	 * 12ms = 0.0212765 * 4 * 1 * (140 + 1)
	 *
	 * Counter Reload Value = 140
	 *
	 * When LSI clock runs the slowest, the IWDG will expire every 33.17ms
	*/
	IWDG_SetReload(140);

	IWDG_ReloadCounter();

	/* Enable IWDG (the LSI oscillator will be enabled by hardware) */
	IWDG_Enable();

	chThdCreateStatic(wdt_supervisor_thread_wa, sizeof(wdt_supervisor_thread_wa),
			WDT_SUPERVISOR_PRIO, wdt_supervisor_thread, NULL);
	chThdCreateStatic(timeout_thread_wa, sizeof(timeout_thread_wa),
			NORMALPRIO, timeout_thread, NULL);
}

void timeout_configure(systime_t timeout, float brake_current, KILL_SW_MODE kill_sw_mode) {
	timeout_msec = timeout;
	timeout_brake_current = brake_current;
	timeout_kill_sw_mode = kill_sw_mode;
}

void timeout_reset(void) {
	last_update_time = chVTGetSystemTimeX();
}

bool timeout_has_timeout(void) {
	return has_timeout;
}

float timeout_secs_since_update(void) {
	return UTILS_AGE_S(last_update_time);
}

bool timeout_kill_sw_active(void) {
	return kill_sw_active;
}

systime_t timeout_get_timeout_msec(void) {
	return timeout_msec;
}

float timeout_get_brake_current(void) {
	return timeout_brake_current;
}

KILL_SW_MODE timeout_get_kill_sw_mode(void) {
	return timeout_kill_sw_mode;
}

void timeout_set_kill_sw_ext(bool kill_set) {
	kill_sw_ext_set = kill_set;
}

void timeout_feed_WDT(uint8_t index) {
	if (index < MAX_THREADS_MONITOR) {
		systime_t now = chVTGetSystemTimeX();
		__atomic_signal_fence(__ATOMIC_RELEASE);
		__atomic_store_n(&feed_timestamp[index], now, __ATOMIC_RELAXED);
	}
}

static bool wdt_iwdg_enter_slowest(void) {
	__atomic_store_n(&wdt_state, WDT_STATE_MAINTENANCE, __ATOMIC_RELEASE);

	// Reload once before waiting so a stuck IWDG->SR flag cannot keep feeding
	// the watchdog indefinitely.
	IWDG_ReloadCounter();
	if (!iwdg_wait_sr_clear()) {
		chSysHalt("IWDG config timeout");
		return false;
	}

	// Unlock register
	IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
	// Update configuration
	IWDG_SetReload(4000);
	IWDG_SetPrescaler(IWDG_Prescaler_256);

	// Wait for the new configuration to be taken into account
	if (!iwdg_wait_sr_clear()) {
		chSysHalt("IWDG config timeout");
		return false;
	}

	IWDG_ReloadCounter();
	return true;
}

static bool wdt_iwdg_restore_normal(void) {
	__atomic_store_n(&wdt_state, WDT_STATE_MAINTENANCE, __ATOMIC_RELEASE);

	IWDG_ReloadCounter();
	if (!iwdg_wait_sr_clear()) {
		chSysHalt("IWDG config timeout");
		return false;
	}

	// Unlock register
	IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
	// Update configuration
	IWDG_SetReload(140);
	IWDG_SetPrescaler(IWDG_Prescaler_4);

	// Wait for the new configuration to be taken into account
	if (!iwdg_wait_sr_clear()) {
		chSysHalt("IWDG config timeout");
		return false;
	}

	IWDG_ReloadCounter();

	// Transition MAINTENANCE -> RECOVERY: snapshot each mandatory channel's
	// current timestamp and require genuine post-maintenance progress within
	// its deadline before returning to NORMAL or authorizing another flash cycle.
	for (size_t i = 0; i < WDT_NUM_CHANNELS; i++) {
		wdt_recovery_baseline[i] = __atomic_load_n(wdt_channels[i].ts, __ATOMIC_RELAXED);
	}
	__atomic_signal_fence(__ATOMIC_ACQUIRE);
	wdt_recovery_start = chVTGetSystemTimeX();
	wdt_recovery_miss_recorded = false;
	__atomic_store_n(&wdt_state, WDT_STATE_RECOVERY, __ATOMIC_RELEASE);
	return true;
}

uint32_t timeout_wdt_get_recovery_deadline_misses(void) {
	return __atomic_load_n(&wdt_recovery_deadline_misses, __ATOMIC_RELAXED);
}

static bool wdt_wait_for_normal_and_fresh(systime_t wait_start) {
	for (;;) {
		uint32_t state = __atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE);
		if (state == WDT_STATE_RECOVERY) {
			wdt_try_complete_recovery();
			state = __atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE);
		}
		if (state == WDT_STATE_NORMAL && wdt_all_channels_fresh()) {
			return true;
		}
		if ((systime_t)(chVTGetSystemTimeX() - wait_start) >= WDT_RECOVERY_WAIT_TIMEOUT) {
			return false;
		}
		chThdSleepMilliseconds(1);
	}
}

// Called with the scheduler locked so a command cannot energize either motor
// between the final safe-state check and watchdog maintenance admission.
static bool wdt_motors_released(void) {
	int motor_last = mc_interface_get_motor_thread();
	mc_interface_select_motor_thread(1);
	bool released = mc_interface_get_state() == MC_STATE_OFF;
#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_select_motor_thread(2);
	released = released && mc_interface_get_state() == MC_STATE_OFF;
#endif
	mc_interface_select_motor_thread(motor_last);
	return released;
}

// Synchronous, non-real-time admission: acquires wdt_maint_mtx (not included in
// WDT_RECOVERY_WAIT_TIMEOUT) and then waits up to WDT_RECOVERY_WAIT_TIMEOUT for
// prior recovery completion and fresh mandatory channels.
bool timeout_wdt_maintenance_acquire(void) {
	chMtxLock(&wdt_maint_mtx);

	if (wdt_bootloader_handoff) {
		chMtxUnlock(&wdt_maint_mtx);
		return false;
	}

	if (!init_done) {
		return true;
	}

	// Backpressure before motor release or locking the scheduler: if a previous
	// maintenance cycle is still in RECOVERY (or a channel is transiently stale),
	// yield so mandatory subsystems can run and demonstrate genuine progress.
	if (!wdt_wait_for_normal_and_fresh(chVTGetSystemTimeX())) {
		chMtxUnlock(&wdt_maint_mtx);
		return false;
	}

	return true;
}

bool timeout_wdt_maintenance_enter(void) {
	if (wdt_bootloader_handoff) {
		return false;
	}

	if (!init_done) {
		SHUTDOWN_SET_SAMPLING_DISABLED(true);
		utils_sys_lock_cnt();
		if (!wdt_motors_released()) {
			utils_sys_unlock_cnt();
			SHUTDOWN_SET_SAMPLING_DISABLED(false);
			return false;
		}
		return true;
	}

	systime_t wait_start = chVTGetSystemTimeX();
	for (;;) {
		if (!wdt_wait_for_normal_and_fresh(wait_start)) {
			return false;
		}

		// Disable shutdown sampling before utils_sys_lock_cnt() so
		// HW_SHUTDOWN_HOLD_ON mutexes are never acquired inside chSysLock().
		systime_t sampling_wait_start = chVTGetSystemTimeX();
		SHUTDOWN_SET_SAMPLING_DISABLED(true);
		wait_start += (systime_t)(chVTGetSystemTimeX() - sampling_wait_start);
		utils_sys_lock_cnt();

		// Final TOCTOU freshness check with interrupts masked so maintenance
		// cannot start with an expired mandatory heartbeat (for instance if
		// SHUTDOWN_SET_SAMPLING_DISABLED waited on a mutex).
		bool channels_fresh = __atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) == WDT_STATE_NORMAL &&
				wdt_all_channels_fresh();
		bool motors_released = channels_fresh && wdt_motors_released();
		if (channels_fresh && motors_released) {
			if (!wdt_iwdg_enter_slowest()) {
				utils_sys_unlock_cnt();
				SHUTDOWN_SET_SAMPLING_DISABLED(false);
				return false;
			}
			return true;
		}
		if (channels_fresh && !motors_released) {
			utils_sys_unlock_cnt();
			SHUTDOWN_SET_SAMPLING_DISABLED(false);
			return false;
		}

		utils_sys_unlock_cnt();
		sampling_wait_start = chVTGetSystemTimeX();
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
		wait_start += (systime_t)(chVTGetSystemTimeX() - sampling_wait_start);
		if ((systime_t)(chVTGetSystemTimeX() - wait_start) >= WDT_RECOVERY_WAIT_TIMEOUT) {
			return false;
		}
		chThdSleepMilliseconds(1);
	}
}

void timeout_wdt_maintenance_exit(void) {
	if (!init_done) {
		utils_sys_unlock_cnt();
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
		chMtxUnlock(&wdt_maint_mtx);
		return;
	}

	bool ok = wdt_iwdg_restore_normal();
	utils_sys_unlock_cnt();
	if (ok) {
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
	}
	chMtxUnlock(&wdt_maint_mtx);
}

void timeout_wdt_maintenance_release(void) {
	chMtxUnlock(&wdt_maint_mtx);
}

bool timeout_wdt_diagnostic_enter(void) {
	chMtxLock(&wdt_maint_mtx);

	if (wdt_bootloader_handoff) {
		chMtxUnlock(&wdt_maint_mtx);
		return false;
	}

	if (!init_done) {
		SHUTDOWN_SET_SAMPLING_DISABLED(true);
		return true;
	}

	// Retain wdt_maint_mtx across the entire diagnostic lifetime (without
	// holding utils_sys_lock_cnt()) so neither competing diagnostics nor
	// storage callers can overlap or restore normal IWDG early.
	systime_t wait_start = chVTGetSystemTimeX();
	for (;;) {
		if (!wdt_wait_for_normal_and_fresh(wait_start)) {
			chMtxUnlock(&wdt_maint_mtx);
			return false;
		}

		systime_t sampling_wait_start = chVTGetSystemTimeX();
		SHUTDOWN_SET_SAMPLING_DISABLED(true);
		wait_start += (systime_t)(chVTGetSystemTimeX() - sampling_wait_start);
		utils_sys_lock_cnt();
		if (__atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) == WDT_STATE_NORMAL &&
				wdt_all_channels_fresh()) {
			if (!wdt_iwdg_enter_slowest()) {
				utils_sys_unlock_cnt();
				SHUTDOWN_SET_SAMPLING_DISABLED(false);
				chMtxUnlock(&wdt_maint_mtx);
				return false;
			}
			utils_sys_unlock_cnt();
			return true;
		}

		utils_sys_unlock_cnt();
		sampling_wait_start = chVTGetSystemTimeX();
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
		wait_start += (systime_t)(chVTGetSystemTimeX() - sampling_wait_start);
		if ((systime_t)(chVTGetSystemTimeX() - wait_start) >= WDT_RECOVERY_WAIT_TIMEOUT) {
			chMtxUnlock(&wdt_maint_mtx);
			return false;
		}
		chThdSleepMilliseconds(1);
	}
}

void timeout_wdt_diagnostic_exit(void) {
	if (!init_done) {
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
		chMtxUnlock(&wdt_maint_mtx);
		return;
	}

	utils_sys_lock_cnt();
	bool restored = false;
	if (!wdt_bootloader_handoff &&
			__atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) == WDT_STATE_MAINTENANCE) {
		restored = wdt_iwdg_restore_normal();
	}
	utils_sys_unlock_cnt();
	if (restored) {
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
	}
	chMtxUnlock(&wdt_maint_mtx);
}

void timeout_wdt_enter_bootloader_handoff(void) {
	if (!init_done) {
		return;
	}

	chMtxLock(&wdt_maint_mtx);
	SHUTDOWN_SET_SAMPLING_DISABLED(true);
	utils_sys_lock_cnt();
	wdt_bootloader_handoff = true;
	if (__atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) != WDT_STATE_MAINTENANCE) {
		(void)wdt_iwdg_enter_slowest();
	}
	utils_sys_unlock_cnt();
	chMtxUnlock(&wdt_maint_mtx);
}

// Deprecated compatibility entry point: does not hold wdt_maint_mtx across the
// slow-mode lifetime. Use timeout_wdt_maintenance_* or timeout_wdt_diagnostic_*.
void timeout_configure_IWDT_slowest(void) {
	if (!init_done) {
		return;
	}

	chMtxLock(&wdt_maint_mtx);

	// Repeated entry while already in MAINTENANCE (or after bootloader handoff)
	// is idempotent and does not reload IWDG again without an intervening restore.
	if (wdt_bootloader_handoff ||
			__atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) == WDT_STATE_MAINTENANCE) {
		SHUTDOWN_SET_SAMPLING_DISABLED(true);
		chMtxUnlock(&wdt_maint_mtx);
		return;
	}

	// Enforce the same recovery/freshness admission policy on diagnostic/legacy
	// callers so alternating slowest()/restore() cannot bypass supervision.
	systime_t wait_start = chVTGetSystemTimeX();
	for (;;) {
		if (!wdt_wait_for_normal_and_fresh(wait_start)) {
			chMtxUnlock(&wdt_maint_mtx);
			return;
		}

		systime_t sampling_wait_start = chVTGetSystemTimeX();
		SHUTDOWN_SET_SAMPLING_DISABLED(true);
		wait_start += (systime_t)(chVTGetSystemTimeX() - sampling_wait_start);
		utils_sys_lock_cnt();
		if (__atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) == WDT_STATE_NORMAL &&
				wdt_all_channels_fresh()) {
			bool entered = wdt_iwdg_enter_slowest();
			utils_sys_unlock_cnt();
			if (!entered) {
				SHUTDOWN_SET_SAMPLING_DISABLED(false);
			}
			chMtxUnlock(&wdt_maint_mtx);
			return;
		}

		utils_sys_unlock_cnt();
		sampling_wait_start = chVTGetSystemTimeX();
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
		wait_start += (systime_t)(chVTGetSystemTimeX() - sampling_wait_start);
		if ((systime_t)(chVTGetSystemTimeX() - wait_start) >= WDT_RECOVERY_WAIT_TIMEOUT) {
			chMtxUnlock(&wdt_maint_mtx);
			return;
		}
		chThdSleepMilliseconds(1);
	}
}

// Deprecated compatibility exit point: paired with timeout_configure_IWDT_slowest().
void timeout_configure_IWDT(void) {
	if (!init_done) {
		return;
	}

	chMtxLock(&wdt_maint_mtx);

	// Only restore out of MAINTENANCE (and never undo one-way bootloader handoff)
	// so unmatched restore calls cannot renew RECOVERY windows or reload IWDG.
	if (wdt_bootloader_handoff ||
			__atomic_load_n(&wdt_state, __ATOMIC_ACQUIRE) != WDT_STATE_MAINTENANCE) {
		chMtxUnlock(&wdt_maint_mtx);
		return;
	}

	utils_sys_lock_cnt();
	bool restored = wdt_iwdg_restore_normal();
	utils_sys_unlock_cnt();
	if (restored) {
		SHUTDOWN_SET_SAMPLING_DISABLED(false);
	}
	chMtxUnlock(&wdt_maint_mtx);
}

bool timeout_had_IWDG_reset(void) {
	// The live RCC_CSR flags are captured and cleared at the start of main(),
	// check the stored snapshot.
	return (crash_info.reset_flags & RCC_CSR_WDGRSTF) != 0;
}

static void timeout_thread_step(void) {
	bool kill_sw = false;

	switch (timeout_kill_sw_mode) {
	case KILL_SW_MODE_PPM_LOW:
		kill_sw = !palReadPad(HW_ICU_GPIO, HW_ICU_PIN);
		break;

	case KILL_SW_MODE_PPM_HIGH:
		kill_sw = palReadPad(HW_ICU_GPIO, HW_ICU_PIN);
		break;

	case KILL_SW_MODE_ADC2_LOW:
		kill_sw = ADC_VOLTS(ADC_IND_EXT2) < 1.65;
		break;

	case KILL_SW_MODE_ADC2_HIGH:
		kill_sw = ADC_VOLTS(ADC_IND_EXT2) > 1.65;
		break;

	case KILL_SW_MODE_ADC3_LOW:
		kill_sw = ADC_VOLTS(ADC_IND_EXT3) < 1.65;
		break;

	case KILL_SW_MODE_ADC3_HIGH:
		kill_sw = ADC_VOLTS(ADC_IND_EXT3) > 1.65;
		break;

	case KILL_SW_MODE_SWDIO_LOW:
		kill_sw = !palReadPad(GPIOA, 13);
		break;

	case KILL_SW_MODE_SWDIO_HIGH:
		kill_sw = palReadPad(GPIOA, 13);
		break;

	case KILL_SW_MODE_SWCLK_LOW:
		kill_sw = !palReadPad(GPIOA, 14);
		break;

	case KILL_SW_MODE_SWCLK_HIGH:
		kill_sw = palReadPad(GPIOA, 14);
		break;

	default:
		break;
	}

	if (kill_sw_ext_set) {
		kill_sw = true;
	}

	if (kill_sw || (timeout_msec != 0 && chVTTimeElapsedSinceX(last_update_time) > MS2ST(timeout_msec))) {
		if (!has_timeout && !kill_sw_active) {
			mc_interface_release_motor_override();
		}
		mc_interface_unlock();
		mc_interface_select_motor_thread(1);
		mc_interface_set_brake_current(timeout_brake_current);
		mc_interface_select_motor_thread(2);
		mc_interface_set_brake_current(timeout_brake_current);

		if (kill_sw) {
			mc_interface_ignore_input_both(20);
		} else {
			has_timeout = true;
		}
	} else {
		has_timeout = false;
	}

	kill_sw_active = kill_sw;

	// Re-arm the PVD supply dip latch (its ISR masks the line to rate-limit a
	// bouncing supply to one latched dip per iteration). Locked because IMR is
	// also read-modified-written by EXTI_Init calls from other threads.
	chSysLock();
	EXTI->IMR |= EXTI_Line16;
	chSysUnlock();

	// Publish progress only after kill-switch, motor timeout braking, and PVD
	// re-arming have completed so a deadlocked or starved timeout_thread is
	// caught by wdt_supervisor_thread.
	systime_t now = chVTGetSystemTimeX();
	__atomic_signal_fence(__ATOMIC_RELEASE);
	__atomic_store_n(&timeout_thread_timestamp, now, __ATOMIC_RELAXED);
}

static THD_FUNCTION(timeout_thread, arg) {
	(void)arg;

	chRegSetThreadName("Timeout");

	for(;;) {
		timeout_thread_step();
		chThdSleepMilliseconds(10);
	}
}

static THD_FUNCTION(wdt_supervisor_thread, arg) {
	(void)arg;

	chRegSetThreadName("WDT sup");

	systime_t prev = chVTGetSystemTimeX();

	for (;;) {
		// Monitored subsystems must report progress within their rolling
		// deadlines, otherwise the watchdog won't be reloaded and the MCU
		// will reset (reported as FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET).
		wdt_supervisor_check_and_kick();
		prev = wdt_supervisor_sleep_step(prev);
	}
}
