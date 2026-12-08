/*
 * Host regression tests for timeout.c's decoupled 1 ms rolling-timestamp
 * IWDG supervisor.
 *
 * Includes ../../timeout.c directly against minimal ChibiOS / STM32 IWDG
 * hardware stubs so every test exercises the production supervisor logic,
 * deadlines, thread priorities, and flash-maintenance transitions.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "test_stubs.h"

/* Forward-declare test hooks for preemption, blocking, backpressure, and concurrent IRQ ordering. */
static void (*g_preempt_hook)(void) = NULL;
static void (*g_brake_hook)(void) = NULL;
static void (*g_systime_hook)(void) = NULL;
static bool g_systime_hook_after_sample = false;
static void (*g_sleep_ms_hook)(uint32_t ms) = NULL;
static void (*g_shutdown_hook)(bool disabled) = NULL;

/* Simulated hardware & ChibiOS kernel state */
mock_iwdg_regs_t mock_iwdg_regs;
mock_exti_regs_t mock_exti_regs;
CrashInfo crash_info;

static systime_t g_sys_ticks = 0;

typedef struct {
	bool enabled;
	bool write_unlocked;
	uint8_t prescaler;
	uint16_t reload;
	uint32_t lsi_hz;
	double remaining_us;
	bool reset_fired;
	uint32_t reload_count;
	uint32_t rejected_reg_writes;
	double sr_busy_rem_us;
	bool sr_stuck;
	bool sr_use_lsi_delay;
} mock_iwdg_state_t;

static mock_iwdg_state_t g_iwdg;

typedef struct {
	void (*fn)(void *);
	tprio_t prio;
	size_t wa_size;
} created_thread_t;

static created_thread_t g_threads[8];
static size_t g_thread_count = 0;

static bool g_shutdown_sampling_disabled = false;
static int g_sys_lock_cnt = 0;
static uint32_t g_shutdown_called_under_sys_lock = 0;
static uint32_t g_iwdg_reconfig_without_sys_lock = 0;
static uint32_t g_mtx_lock_count = 0;
static uint32_t g_mtx_unlock_count = 0;
static uint32_t g_sleep_ms_total = 0;
static uint32_t g_sleep_window_calls = 0;
static uint32_t g_sleep_window_actual_sleeps = 0;
static systime_t g_last_sleep_ticks = 0;
static uint32_t g_halt_count = 0;
static const char *g_halt_reason = NULL;
static int g_ignore_input_ms = 0;
static int g_selected_motor = 1;
static mc_state g_motor_state[2] = {MC_STATE_OFF, MC_STATE_OFF};

static uint32_t iwdg_prescaler_div(uint8_t pr) {
	switch (pr) {
	case IWDG_Prescaler_4: return 4u;
	case IWDG_Prescaler_256: return 256u;
	default: return 4u;
	}
}

static double iwdg_window_us(uint8_t pr, uint16_t rlr, uint32_t lsi_hz) {
	return (1e6 * (double)iwdg_prescaler_div(pr) * (double)(rlr + 1u)) / (double)lsi_hz;
}

static void sim_reset(uint32_t lsi_hz, systime_t start_ticks) {
	memset(&mock_iwdg_regs, 0, sizeof(mock_iwdg_regs));
	memset(&mock_exti_regs, 0, sizeof(mock_exti_regs));
	memset(&crash_info, 0, sizeof(crash_info));
	memset(&g_iwdg, 0, sizeof(g_iwdg));
	memset(g_threads, 0, sizeof(g_threads));
	g_thread_count = 0;
	g_sys_ticks = start_ticks;
	g_iwdg.lsi_hz = lsi_hz;
	g_shutdown_sampling_disabled = false;
	g_sys_lock_cnt = 0;
	g_shutdown_called_under_sys_lock = 0;
	g_iwdg_reconfig_without_sys_lock = 0;
	g_mtx_lock_count = 0;
	g_mtx_unlock_count = 0;
	g_sleep_ms_total = 0;
	g_sleep_window_calls = 0;
	g_sleep_window_actual_sleeps = 0;
	g_last_sleep_ticks = 0;
	g_halt_count = 0;
	g_halt_reason = NULL;
	g_ignore_input_ms = 0;
	g_selected_motor = 1;
	g_motor_state[0] = MC_STATE_OFF;
	g_motor_state[1] = MC_STATE_OFF;
	g_preempt_hook = NULL;
	g_brake_hook = NULL;
	g_systime_hook = NULL;
	g_systime_hook_after_sample = false;
	g_sleep_ms_hook = NULL;
	g_shutdown_hook = NULL;
}

static void sim_advance_us(double delta_us) {
	if (g_iwdg.sr_busy_rem_us > 0.0 && !g_iwdg.sr_stuck) {
		g_iwdg.sr_busy_rem_us -= delta_us;
		if (g_iwdg.sr_busy_rem_us <= 0.0) {
			g_iwdg.sr_busy_rem_us = 0.0;
			mock_iwdg_regs.SR &= ~(IWDG_SR_PVU | IWDG_SR_RVU);
		}
	}
	if (g_iwdg.enabled && !g_iwdg.reset_fired) {
		g_iwdg.remaining_us -= delta_us;
		if (g_iwdg.remaining_us <= 0.0) {
			g_iwdg.remaining_us = 0.0;
			g_iwdg.reset_fired = true;
		}
	}
}

static void sim_advance_ticks(systime_t delta_ticks) {
	g_sys_ticks = (systime_t)(g_sys_ticks + delta_ticks);
	double delta_us = (double)delta_ticks * (1e6 / (double)CH_CFG_ST_FREQUENCY);
	sim_advance_us(delta_us);
}

mock_iwdg_regs_t *mock_iwdg_access(void) {
	/* Model realistic CPU poll time (~0.5 us per register read) so IWDG->SR
	 * busy loops consume elapsed time against both 5-LSI-cycle sync and IWDG. */
	if (g_iwdg.sr_stuck || g_iwdg.sr_busy_rem_us > 0.0) {
		sim_advance_us(0.5);
	}
	return &mock_iwdg_regs;
}

/* Stubs required by timeout.c */
systime_t chVTGetSystemTimeX(void) {
	if (g_systime_hook != NULL) {
		void (*hook)(void) = g_systime_hook;
		bool after_sample = g_systime_hook_after_sample;
		g_systime_hook = NULL;
		g_systime_hook_after_sample = false;
		if (after_sample) {
			systime_t sampled = g_sys_ticks;
			hook();
			return sampled;
		}
		hook();
	}
	return g_sys_ticks;
}

void chSysLock(void) {}
void chSysUnlock(void) {}

void chMtxLock(mutex_t *mp) {
	if (mp != NULL) {
		mp->locked++;
	}
	g_mtx_lock_count++;
}

void chMtxUnlock(mutex_t *mp) {
	if (mp != NULL && mp->locked > 0) {
		mp->locked--;
	}
	g_mtx_unlock_count++;
}

void utils_sys_lock_cnt(void) {
	g_sys_lock_cnt++;
}

void utils_sys_unlock_cnt(void) {
	if (g_sys_lock_cnt > 0) {
		g_sys_lock_cnt--;
	}
}

void chSysHalt(const char *reason) {
	g_halt_count++;
	g_halt_reason = reason;
}

void chRegSetThreadName(const char *name) { (void)name; }

void chThdSleepMilliseconds(uint32_t ms) {
	g_sleep_ms_total += ms;
	if (g_sleep_ms_hook != NULL) {
		g_sleep_ms_hook(ms);
	} else {
		sim_advance_ticks(MS2ST(ms));
	}
}

systime_t chThdSleepUntilWindowed(systime_t prev, systime_t next) {
	g_sleep_window_calls++;
	systime_t now = chVTGetSystemTimeX();
	if (chVTIsTimeWithinX(now, prev, next)) {
		systime_t delta = (systime_t)(next - now);
		g_sleep_window_actual_sleeps++;
		g_last_sleep_ticks = delta;
		sim_advance_ticks(delta);
	} else {
		g_last_sleep_ticks = 0;
	}
	return next;
}

void *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)wsp;
	(void)arg;
	if (g_thread_count < (sizeof(g_threads) / sizeof(g_threads[0]))) {
		g_threads[g_thread_count].fn = pf;
		g_threads[g_thread_count].prio = prio;
		g_threads[g_thread_count].wa_size = size;
		g_thread_count++;
	}
	return wsp;
}

void IWDG_WriteAccessCmd(uint16_t access) {
	g_iwdg.write_unlocked = (access == IWDG_WriteAccess_Enable);
	if (g_preempt_hook != NULL) {
		g_preempt_hook();
	}
}

void IWDG_SetPrescaler(uint8_t prescaler) {
	if (!g_iwdg.write_unlocked) {
		g_iwdg.rejected_reg_writes++;
		return;
	}
	g_iwdg.prescaler = prescaler;
	if (g_sys_lock_cnt == 0) {
		g_iwdg_reconfig_without_sys_lock++;
	}
	if (g_iwdg.sr_use_lsi_delay || g_iwdg.sr_stuck) {
		mock_iwdg_regs.SR |= IWDG_SR_PVU;
		g_iwdg.sr_busy_rem_us = 5e6 / (double)g_iwdg.lsi_hz; /* RM0090: <= 5 LSI cycles */
	}
}

void IWDG_SetReload(uint16_t reload) {
	if (!g_iwdg.write_unlocked) {
		g_iwdg.rejected_reg_writes++;
		return;
	}
	g_iwdg.reload = reload;
	if (g_sys_lock_cnt == 0) {
		g_iwdg_reconfig_without_sys_lock++;
	}
	if (g_iwdg.sr_use_lsi_delay || g_iwdg.sr_stuck) {
		mock_iwdg_regs.SR |= IWDG_SR_RVU;
		g_iwdg.sr_busy_rem_us = 5e6 / (double)g_iwdg.lsi_hz; /* RM0090: <= 5 LSI cycles */
	}
}

void IWDG_ReloadCounter(void) {
	/* Per STM32F4 RM0090, writing 0xAAAA to IWDG_KR re-locks PR/RLR write access. */
	g_iwdg.write_unlocked = false;
	g_iwdg.reload_count++;

	if (!g_iwdg.reset_fired) {
		g_iwdg.remaining_us = iwdg_window_us(g_iwdg.prescaler, g_iwdg.reload, g_iwdg.lsi_hz);
	}
}

void IWDG_Enable(void) {
	g_iwdg.enabled = true;
	g_iwdg.remaining_us = iwdg_window_us(g_iwdg.prescaler, g_iwdg.reload, g_iwdg.lsi_hz);
}

void SHUTDOWN_SET_SAMPLING_DISABLED(bool disabled) {
	if (g_sys_lock_cnt > 0) {
		g_shutdown_called_under_sys_lock++;
	}
	if (g_shutdown_hook != NULL) {
		void (*hook)(bool) = g_shutdown_hook;
		g_shutdown_hook = NULL;
		hook(disabled);
	}
	g_shutdown_sampling_disabled = disabled;
}

int palReadPad(int port, int pin) { (void)port; (void)pin; return 0; }
float ADC_VOLTS(int ind) { (void)ind; return 0.0f; }
void mc_interface_release_motor_override(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int motor) { g_selected_motor = motor; }
int mc_interface_get_motor_thread(void) { return g_selected_motor; }
mc_state mc_interface_get_state(void) { return g_motor_state[g_selected_motor - 1]; }
void mc_interface_set_brake_current(float current) {
	(void)current;
	if (g_brake_hook != NULL) {
		g_brake_hook();
	}
}
void mc_interface_ignore_input_both(int time_ms) {
	g_ignore_input_ms = time_ms;
}

/* Include production timeout.c directly */
#include "../../timeout.c"

/* Assertion helpers */
static int g_failures = 0;

#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		g_failures++; \
		return; \
	} \
} while (0)

static void test_init_and_thread_priorities(void) {
	sim_reset(47000u, 1000u);
	timeout_init();

	CHECK(g_iwdg.enabled, "IWDG must be enabled by timeout_init");
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_4, "IWDG prescaler must remain /4");
	CHECK(g_iwdg.reload == 140u, "IWDG reload must remain 140");
	CHECK(g_iwdg.rejected_reg_writes == 0u, "IWDG init writes must succeed");
	CHECK(g_halt_count == 0u, "unexpected chSysHalt during init");
	CHECK(g_thread_count == 2u, "expected 2 threads created, got %zu", g_thread_count);

	bool found_sup = false;
	bool found_timeout = false;
	for (size_t i = 0; i < g_thread_count; i++) {
		if (g_threads[i].fn == wdt_supervisor_thread) {
			found_sup = true;
			/* Strictly above HW IMU (+2/+3), CAN (+1), encoder (+5), and max LispBM native prio (+5),
			 * and strictly below fault_stop_thread (HIGHPRIO - 3) and USB OTG (HIGHPRIO - 1). */
			CHECK(g_threads[i].prio > (NORMALPRIO + 5),
					"supervisor prio %u must be > NORMALPRIO + 5", (unsigned)g_threads[i].prio);
			CHECK(g_threads[i].prio < (HIGHPRIO - 3),
					"supervisor prio %u must be < HIGHPRIO - 3", (unsigned)g_threads[i].prio);
		} else if (g_threads[i].fn == timeout_thread) {
			found_timeout = true;
			CHECK(g_threads[i].prio == NORMALPRIO,
					"timeout_thread prio %u must stay NORMALPRIO", (unsigned)g_threads[i].prio);
		}
	}
	CHECK(found_sup, "wdt_supervisor_thread was not created");
	CHECK(found_timeout, "timeout_thread was not created");

	/* At boot, timestamps must be initialized to now so the supervisor
	 * reloads cleanly without requiring feeds before timeout_init returns. */
	CHECK(wdt_supervisor_check_and_kick(), "supervisor must reload immediately after timeout_init");
	CHECK(!g_iwdg.reset_fired, "unexpected reset right after boot");

	/* timeout_had_IWDG_reset reflects RCC_CSR_WDGRSTF in crash_info */
	CHECK(!timeout_had_IWDG_reset(), "WDGRSTF should initially be false");
	crash_info.reset_flags = RCC_CSR_WDGRSTF;
	CHECK(timeout_had_IWDG_reset(), "WDGRSTF should report true when set");

	/* timeout_reset / timeout_secs_since_update still operate cleanly */
	timeout_reset();
	sim_advance_ticks(MS2ST(5));
	CHECK(fabsf(timeout_secs_since_update() - 0.005f) < 1e-4f,
			"timeout_secs_since_update mismatch: %f", (double)timeout_secs_since_update());
}

static void test_normal_and_can_phase_slip(void) {
	/* Worst-case 47 kHz LSI (12.00 ms hardware IWDG timeout). */
	sim_reset(47000u, 50000u);
	timeout_init();

	/* Vary CAN feed intervals across 10.0..22.0 ms to exercise phase slip relative
	 * to both the 1 ms supervisor and 10 ms command-timeout loop. */
	const systime_t can_periods_ticks[] = {
		100, 101, 105, 110, 120, 140, 180, 200, 101, 102, 150, 220, 100
	};
	const size_t n_periods = sizeof(can_periods_ticks) / sizeof(can_periods_ticks[0]);

	systime_t prev = chVTGetSystemTimeX();
	systime_t next_can_feed = prev + can_periods_ticks[0];
	size_t period_idx = 0;
	uint32_t reloads_before = g_iwdg.reload_count;

	/* Run for 500 ms (500 supervisor cycles at 1 ms) */
	for (int ms = 0; ms < 500; ms++) {
		/* Advance in 0.1 ms (1-tick) steps; FOC feeds every tick, CAN feeds on drifting schedule */
		for (int t = 0; t < 10; t++) {
			timeout_feed_WDT(THREAD_MCPWM);
			if (chVTGetSystemTimeX() == next_can_feed) {
				timeout_feed_WDT(THREAD_CANBUS);
				period_idx = (period_idx + 1) % n_periods;
				next_can_feed = (systime_t)(chVTGetSystemTimeX() + can_periods_ticks[period_idx]);
			}
			if (t < 9) {
				sim_advance_ticks(1);
			}
		}

		if ((ms % 10) == 0) {
			timeout_thread_step();
		}

		bool kicked = wdt_supervisor_check_and_kick();
		CHECK(kicked, "supervisor failed to kick at ms=%d under healthy CAN phase slip", ms);
		CHECK(!g_iwdg.reset_fired, "false IWDG reset at ms=%d", ms);
		prev = wdt_supervisor_sleep_step(prev);
	}

	CHECK((g_iwdg.reload_count - reloads_before) == 500u,
			"expected 500 supervisor reloads, got %u", g_iwdg.reload_count - reloads_before);
}

static bool g_brake_deadlock_triggered = false;

static void brake_deadlock_hook(void) {
	/* Simulate timeout_thread blocking indefinitely inside mc_interface_set_brake_current()
	 * (e.g. events_add() -> chMtxLock(&m_mtx)) while FOC ISR, CAN RX, and the 1 ms
	 * watchdog supervisor continue running. Because timeout_thread never finishes
	 * timeout_thread_step(), its heartbeat goes stale at 20 ms and IWDG must fire. */
	g_brake_deadlock_triggered = true;
	for (int ms = 0; ms < 80; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		wdt_supervisor_check_and_kick();
		if (g_iwdg.reset_fired) {
			return;
		}
		sim_advance_ticks(MS2ST(1));
		if (g_iwdg.reset_fired) {
			return;
		}
	}
}

static void test_timeout_thread_kill_switch_and_deadlock(void) {
	const uint32_t lsi_cases[] = { 47000u, 32000u, 17000u };

	/* Part 1: Kill-switch active (mc_interface_ignore_input_both(20)) while
	 * timeout_thread stalls. WDT_DEADLINE_TIMEOUT (20 ms) is 2x timeout_thread's
	 * 10 ms period at NORMALPRIO: it absorbs one delayed NORMALPRIO cycle while
	 * bounding timeout-thread stall duration independently of mc_interface.c's
	 * iteration-based m_ignore_iterations counter (which decrements once per
	 * motor timer_thread iteration rather than being synchronized with systime_t).
	 * This test models a 1 ms decrement step to check both mechanisms cleanly. */
	for (size_t c = 0; c < sizeof(lsi_cases) / sizeof(lsi_cases[0]); c++) {
		uint32_t lsi = lsi_cases[c];
		sim_reset(lsi, 12000u);
		timeout_init();
		timeout_set_kill_sw_ext(true);

		/* Run healthy for 20 ms: timeout_thread refreshes ignore=20 every 10 ms */
		for (int ms = 0; ms < 20; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			CHECK(g_ignore_input_ms > 0, "kill-switch ignore must stay > 0 while healthy (ms=%d)", ms);
			CHECK(wdt_supervisor_check_and_kick(), "pre-stall kill-switch kick failed");
			sim_advance_ticks(MS2ST(1));
			if (g_ignore_input_ms > 0) {
				g_ignore_input_ms--;
			}
		}

		/* Final timeout_thread_step() refreshes ignore to 20 ms, then stalls */
		timeout_thread_step();
		CHECK(g_ignore_input_ms == 20, "expected mc_interface_ignore_input_both(20), got %d", g_ignore_input_ms);
		systime_t stall_start = chVTGetSystemTimeX();
		int first_skip_ms = -1;
		int reset_ms = -1;

		for (int ms = 1; ms <= 80; ms++) {
			sim_advance_ticks(MS2ST(1));
			if (g_ignore_input_ms > 0) {
				g_ignore_input_ms--;
			}
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			bool kicked = wdt_supervisor_check_and_kick();

			if (ms < 20) {
				CHECK(g_ignore_input_ms == (20 - ms), "unexpected ignore countdown at ms=%d", ms);
				CHECK(kicked, "LSI=%u: supervisor should still kick at ms=%d (< 20 ms)", lsi, ms);
			} else if (ms == 20) {
				CHECK(g_ignore_input_ms == 0, "kill-switch ignore countdown reached 0 at ms=20");
				CHECK(!kicked, "LSI=%u: supervisor must stop kicking at WDT_DEADLINE_TIMEOUT (20 ms)", lsi);
			}

			if (!kicked && first_skip_ms < 0) {
				first_skip_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
			}
			if (g_iwdg.reset_fired) {
				reset_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
				break;
			}
		}

		double expected_ms = 20.0 + iwdg_window_us(IWDG_Prescaler_4, 140u, lsi) / 1000.0;
		CHECK(first_skip_ms == 20, "LSI=%u: expected timeout_thread stale at 20 ms, got %d ms", lsi, first_skip_ms);
		CHECK(g_iwdg.reset_fired, "LSI=%u: IWDG must expire when kill-switch timeout_thread stalls", lsi);
		CHECK(reset_ms >= (int)floor(expected_ms) - 2 && reset_ms <= (int)ceil(expected_ms) + 2,
				"LSI=%u: kill-switch stall reset at %d ms, expected ~%.1f ms", lsi, reset_ms, expected_ms);
	}

	/* Part 2: Permanently starved timeout_thread (no kill-switch, identical for
	 * CAN_ENABLE=1 and CAN_ENABLE=0): FOC and CAN keep feeding, supervisor stops
	 * kicking at 20 ms, IWDG expires across 47/32/17 kHz LSI. */
	for (size_t c = 0; c < sizeof(lsi_cases) / sizeof(lsi_cases[0]); c++) {
		uint32_t lsi = lsi_cases[c];
		sim_reset(lsi, 15000u);
		timeout_init();
		timeout_set_kill_sw_ext(false);

		for (int ms = 0; ms < 20; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			CHECK(wdt_supervisor_check_and_kick(), "pre-starve kick failed");
			sim_advance_ticks(MS2ST(1));
		}

		timeout_thread_step();
		systime_t stall_start = chVTGetSystemTimeX();
		int first_skip_ms = -1;
		int reset_ms = -1;

		for (int ms = 0; ms < 80; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			bool kicked = wdt_supervisor_check_and_kick();
			if (!kicked && first_skip_ms < 0) {
				first_skip_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
			}
			sim_advance_ticks(MS2ST(1));
			if (g_iwdg.reset_fired) {
				reset_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
				break;
			}
		}

		double expected_ms = 20.0 + iwdg_window_us(IWDG_Prescaler_4, 140u, lsi) / 1000.0;
		CHECK(first_skip_ms == 20, "LSI=%u: expected timeout_thread stale at 20 ms, got %d ms", lsi, first_skip_ms);
		CHECK(g_iwdg.reset_fired, "LSI=%u: IWDG must expire when timeout_thread is permanently starved", lsi);
		CHECK(reset_ms >= (int)floor(expected_ms) - 2 && reset_ms <= (int)ceil(expected_ms) + 2,
				"LSI=%u: timeout_thread starvation reset at %d ms, expected ~%.1f ms", lsi, reset_ms, expected_ms);
	}

	/* Part 3: timeout_thread blocked inside mc_interface_set_brake_current()
	 * (e.g. mutex deadlock during kill-switch / command-timeout braking) while
	 * FOC and CAN remain healthy. Heartbeat is stored after motor calls, so IWDG fires. */
	sim_reset(47000u, 18000u);
	timeout_init();
	timeout_set_kill_sw_ext(true);
	g_brake_deadlock_triggered = false;
	g_brake_hook = brake_deadlock_hook;
	timeout_thread_step();
	g_brake_hook = NULL;
	timeout_set_kill_sw_ext(false);
	CHECK(g_brake_deadlock_triggered, "kill-switch braking path must invoke mc_interface_set_brake_current");
	CHECK(g_iwdg.reset_fired, "IWDG must expire when timeout_thread blocks inside motor-control call");
}

static void test_heavy_imu_preemption_and_saturation(void) {
	/* Part A: Transient heavy IMU bursts (87.5% CPU: 14 ms out of every 16 ms)
	 * delay timeout_thread (NORMALPRIO) from 10 ms to 16 ms while CAN
	 * (NORMALPRIO+1) also runs every 16 ms and FOC ISR runs continuously.
	 * Because timeout_thread completes within WDT_DEADLINE_TIMEOUT (20 ms) and
	 * CAN within WDT_DEADLINE_CANBUS (25 ms), supervisor keeps IWDG alive. */
	sim_reset(47000u, 10000u);
	timeout_init();
	timeout_set_kill_sw_ext(false);

	const tprio_t imu_prio = NORMALPRIO + 3;
	const tprio_t can_prio = NORMALPRIO + 1;
	const tprio_t timeout_prio = NORMALPRIO;

	CHECK(WDT_SUPERVISOR_PRIO > imu_prio, "supervisor must preempt IMU");
	CHECK(imu_prio > can_prio && can_prio > timeout_prio, "expected IMU > CAN > timeout");

	uint32_t timeout_runs = 0;
	uint32_t can_runs = 0;

	for (int tick = 0; tick < 3200; tick++) { /* 320 ms at 0.1 ms tick */
		/* FOC ISR always preempts threads */
		timeout_feed_WDT(THREAD_MCPWM);

		/* Supervisor runs every 1 ms (10 ticks) because WDT_SUPERVISOR_PRIO > imu_prio */
		if ((tick % 10) == 0) {
			bool kicked = wdt_supervisor_check_and_kick();
			CHECK(kicked, "supervisor should keep kicking when delayed timeout_thread meets 20 ms deadline (tick=%d)", tick);
		}

		/* IMU occupies 14 out of every 16 ms (140 of 160 ticks), leaving a 2 ms gap
		 * where CAN and a delayed timeout_thread both complete work. */
		if ((tick % 160) == 140) {
			timeout_feed_WDT(THREAD_CANBUS);
			can_runs++;
		}
		if ((tick % 160) == 145) {
			timeout_thread_step();
			timeout_runs++;
		}

		sim_advance_ticks(1);
		CHECK(!g_iwdg.reset_fired, "false IWDG reset with delayed but healthy timeout_thread at tick=%d", tick);
	}
	CHECK(can_runs >= 19u, "CAN should have run during IMU gaps");
	CHECK(timeout_runs >= 19u, "delayed timeout_thread should have run during IMU gaps");
	CHECK((mock_exti_regs.IMR & EXTI_Line16) != 0u, "timeout_thread must re-arm PVD EXTI line");

	/* Part B: Genuine 100% fixed-priority IMU saturation (NORMALPRIO + 3).
	 * Because imu_prio > can_prio (NORMALPRIO + 1) > timeout_prio (NORMALPRIO),
	 * NEITHER CAN NOR timeout_thread executes at all. Only FOC ISR and
	 * wdt_supervisor_thread (NORMALPRIO + 6) run. Works for both CAN_ENABLE=1
	 * and CAN_ENABLE=0: supervisor stops kicking at the tighter stale deadline
	 * (WDT_DEADLINE_TIMEOUT = 20 ms) and IWDG expires within ~32..53 ms across
	 * 47/32/17 kHz LSI. */
	const uint32_t lsi_cases[] = { 47000u, 32000u, 17000u };
	for (size_t c = 0; c < sizeof(lsi_cases) / sizeof(lsi_cases[0]); c++) {
		uint32_t lsi = lsi_cases[c];
		sim_reset(lsi, 20000u);
		timeout_init();

		/* Run healthy for 20 ms first */
		for (int ms = 0; ms < 20; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			CHECK(wdt_supervisor_check_and_kick(), "healthy pre-saturation kick failed");
			sim_advance_ticks(MS2ST(1));
		}

		/* Final updates right before IMU saturates 100% CPU */
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		timeout_thread_step();
		systime_t stall_start = chVTGetSystemTimeX();
		int first_skip_ms = -1;
		int reset_ms = -1;

		/* Under 100% IMU saturation: FOC ISR still feeds and supervisor wakes
		 * every 1 ms, while BOTH CAN and timeout_thread are completely starved. */
		for (int ms = 0; ms < 80; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			bool kicked = wdt_supervisor_check_and_kick();
			if (!kicked && first_skip_ms < 0) {
				first_skip_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
			}
			sim_advance_ticks(MS2ST(1));
			if (g_iwdg.reset_fired) {
				reset_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
				break;
			}
		}

		double expected_ms = 20.0 + iwdg_window_us(IWDG_Prescaler_4, 140u, lsi) / 1000.0;
		CHECK(first_skip_ms == 20, "LSI=%u: expected 100%% IMU saturation stale at 20 ms, got %d ms", lsi, first_skip_ms);
		CHECK(g_iwdg.reset_fired, "IWDG did not fire under 100%% IMU saturation (LSI=%u)", lsi);
		CHECK(reset_ms >= (int)floor(expected_ms) - 2 && reset_ms <= (int)ceil(expected_ms) + 2,
				"LSI=%u: 100%% IMU saturation reset at %d ms, expected ~%.1f ms", lsi, reset_ms, expected_ms);
	}
}

static void test_mcpwm_stall_detection(void) {
	const uint32_t lsi_cases[] = { 47000u, 32000u, 17000u };

	for (size_t c = 0; c < sizeof(lsi_cases) / sizeof(lsi_cases[0]); c++) {
		uint32_t lsi = lsi_cases[c];
		sim_reset(lsi, 1000u);
		timeout_init();

		for (int ms = 0; ms < 30; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			CHECK(wdt_supervisor_check_and_kick(), "healthy kick failed");
			sim_advance_ticks(MS2ST(1));
		}

		/* Record exact time of the final feed, then stop THREAD_MCPWM while
		 * THREAD_CANBUS and timeout_thread keep running. */
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		timeout_thread_step();
		systime_t stall_start = chVTGetSystemTimeX();
		int first_skip_ms = -1;
		int reset_ms = -1;

		for (int ms = 0; ms < 80; ms++) {
			timeout_feed_WDT(THREAD_CANBUS);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			bool kicked = wdt_supervisor_check_and_kick();
			if (!kicked && first_skip_ms < 0) {
				first_skip_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
			}
			sim_advance_ticks(MS2ST(1));
			if (g_iwdg.reset_fired) {
				reset_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
				break;
			}
		}

		double expected_ms = 10.0 + iwdg_window_us(IWDG_Prescaler_4, 140u, lsi) / 1000.0;
		CHECK(first_skip_ms == 10, "LSI=%u: expected MCPWM stale at 10 ms, got %d ms", lsi, first_skip_ms);
		CHECK(g_iwdg.reset_fired, "LSI=%u: IWDG must expire on MCPWM stall", lsi);
		CHECK(reset_ms >= (int)floor(expected_ms) - 2 && reset_ms <= (int)ceil(expected_ms) + 2,
				"LSI=%u: MCPWM stall reset at %d ms, expected ~%.1f ms", lsi, reset_ms, expected_ms);
	}
}

static void test_canbus_stall_and_timeout_thread_independent(void) {
#if CAN_ENABLE
	/* Isolated CAN stall / starvation: THREAD_CANBUS stops feeding while
	 * THREAD_MCPWM and timeout_thread continue running normally. Supervisor
	 * MUST stop kicking at WDT_DEADLINE_CANBUS (25 ms) and IWDG MUST expire
	 * across 47/32/17 kHz LSI. */
	const uint32_t lsi_cases[] = { 47000u, 32000u, 17000u };

	for (size_t c = 0; c < sizeof(lsi_cases) / sizeof(lsi_cases[0]); c++) {
		uint32_t lsi = lsi_cases[c];
		sim_reset(lsi, 2000u);
		timeout_init();

		for (int ms = 0; ms < 30; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			CHECK(wdt_supervisor_check_and_kick(), "healthy kick failed");
			sim_advance_ticks(MS2ST(1));
		}

		/* Record exact time of the final feed, then stop THREAD_CANBUS while
		 * THREAD_MCPWM and timeout_thread keep running. */
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		timeout_thread_step();
		systime_t stall_start = chVTGetSystemTimeX();
		int first_skip_ms = -1;
		int reset_ms = -1;

		for (int ms = 0; ms < 100; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			if ((ms % 10) == 0) {
				timeout_thread_step();
			}
			bool kicked = wdt_supervisor_check_and_kick();
			if (!kicked && first_skip_ms < 0) {
				first_skip_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
			}
			sim_advance_ticks(MS2ST(1));
			if (g_iwdg.reset_fired) {
				reset_ms = (int)((systime_t)(chVTGetSystemTimeX() - stall_start) / MS2ST(1));
				break;
			}
		}

		double expected_ms = 25.0 + iwdg_window_us(IWDG_Prescaler_4, 140u, lsi) / 1000.0;
		CHECK(first_skip_ms == 25, "LSI=%u: expected CAN stale at 25 ms, got %d ms", lsi, first_skip_ms);
		CHECK(g_iwdg.reset_fired, "LSI=%u: IWDG must expire on isolated CAN stall", lsi);
		CHECK(reset_ms >= (int)floor(expected_ms) - 2 && reset_ms <= (int)ceil(expected_ms) + 2,
				"LSI=%u: CAN stall reset at %d ms, expected ~%.1f ms", lsi, reset_ms, expected_ms);
	}
#else
	/* When CAN_ENABLE == 0, CAN silence must NOT prevent IWDG reload while MCPWM
	 * and timeout_thread are alive. */
	sim_reset(47000u, 2000u);
	timeout_init();

	for (int ms = 0; ms < 100; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		if ((ms % 10) == 0) {
			timeout_thread_step();
		}
		CHECK(wdt_supervisor_check_and_kick(),
				"CAN_ENABLE=0 should reload without THREAD_CANBUS feeds (ms=%d)", ms);
		sim_advance_ticks(MS2ST(1));
		CHECK(!g_iwdg.reset_fired, "unexpected reset with CAN_ENABLE=0 at ms=%d", ms);
	}
#endif
}

static bool g_irq_preempt_ran = false;

static void irq_preempt_feed_mcpwm_hook(void) {
	/* Simulates SysTick advancing the clock and the FOC ISR calling
	 * timeout_feed_WDT(THREAD_MCPWM) between wdt_timestamp_is_fresh()'s load of
	 * `last` and its subsequent read of `now = chVTGetSystemTimeX()`. */
	g_irq_preempt_ran = true;
	sim_advance_ticks(2u);
	timeout_feed_WDT(THREAD_MCPWM);
}

static void test_timestamp_wraparound_and_bounds(void) {
	/* Start 200 ms before 32-bit systime_t wraparound (0xFFFFFFFF -> 0). */
	sim_reset(47000u, (systime_t)(0u - MS2ST(200)));
	timeout_init();

	systime_t prev = chVTGetSystemTimeX();

	/* Exercise out-of-bounds indices safely (ASan/UBSan verify no OOB write). */
	timeout_feed_WDT(MAX_THREADS_MONITOR);
	timeout_feed_WDT(255u);

	/* Run 400 ms across 0xFFFFFFFF -> 0 with healthy feeds */
	for (int ms = 0; ms < 400; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		if ((ms % 11) == 0) {
			timeout_feed_WDT(THREAD_CANBUS);
		}
		if ((ms % 10) == 0) {
			timeout_thread_step();
		}
		CHECK(wdt_supervisor_check_and_kick(), "wraparound healthy kick failed at ms=%d", ms);
		prev = wdt_supervisor_sleep_step(prev);
		CHECK(!g_iwdg.reset_fired, "false reset across 32-bit wraparound at ms=%d", ms);
	}
	/* Confirm clock actually wrapped past zero */
	CHECK(chVTGetSystemTimeX() < MS2ST(300), "clock did not wrap around 0xFFFFFFFF -> 0");

	/* Now test stale detection right across 0xFFFFFFFF -> 0 boundary */
	sim_reset(47000u, (systime_t)(0u - MS2ST(4)));
	timeout_init();
	timeout_feed_WDT(THREAD_MCPWM);
	timeout_feed_WDT(THREAD_CANBUS);

	/* Advance 9 ms (crosses 0 -> 0x00000032): MCPWM age is 9 ms (< 10 ms), still fresh */
	sim_advance_ticks(MS2ST(9));
	CHECK(wdt_supervisor_check_and_kick(), "9 ms age across wraparound must still be fresh");

	/* Advance 1 more ms: MCPWM age is now 10 ms (>= 10 ms), must be stale */
	sim_advance_ticks(MS2ST(1));
	CHECK(!wdt_supervisor_check_and_kick(), "10 ms age across wraparound must be detected stale");

	/* Concurrent-IRQ ordering test (mid-range):
	 * (a) ISR preempts between reading `last` and sampling `now`: advances ticks
	 *     and stores a newer timestamp; `now >= last` holds and unsigned diff is fresh.
	 * (b) ISR preempts immediately after `now` is sampled: stores a timestamp
	 *     strictly ahead of the returned `now`. Because `wdt_timestamp_is_fresh`
	 *     loaded `last` before sampling `now`, it still sees the older `last` and
	 *     does not underflow (whereas reading `now` before `last` would underflow). */
	sim_reset(47000u, 5000u);
	timeout_init();
	sim_advance_ticks(MS2ST(5));
	g_irq_preempt_ran = false;
	g_systime_hook = irq_preempt_feed_mcpwm_hook;
	g_systime_hook_after_sample = false;
	CHECK(wdt_supervisor_check_and_kick(), "concurrent IRQ preemption before sampling now must remain fresh");
	CHECK(g_irq_preempt_ran, "concurrent IRQ hook (before sample) did not execute");
	CHECK(feed_timestamp[THREAD_MCPWM] == chVTGetSystemTimeX(),
			"ISR feed must have stored the newer timestamp");

	sim_reset(47000u, 5000u);
	timeout_init();
	sim_advance_ticks(MS2ST(5));
	g_irq_preempt_ran = false;
	g_systime_hook = irq_preempt_feed_mcpwm_hook;
	g_systime_hook_after_sample = true;
	CHECK(wdt_supervisor_check_and_kick(), "concurrent IRQ preemption after sampling now must not underflow");
	CHECK(g_irq_preempt_ran, "concurrent IRQ hook (after sample) did not execute");
	CHECK(feed_timestamp[THREAD_MCPWM] == chVTGetSystemTimeX(),
			"ISR feed (after sample) must have stored the newer timestamp");

	/* Same concurrent-IRQ ordering right across 0xFFFFFFFF -> 0 wraparound */
	sim_reset(47000u, 0xFFFFFFFDu);
	timeout_init();
	sim_advance_ticks(2u); /* g_sys_ticks = 0xFFFFFFFF */
	g_irq_preempt_ran = false;
	g_systime_hook = irq_preempt_feed_mcpwm_hook; /* advances to 0x00000001 and feeds */
	g_systime_hook_after_sample = true;
	CHECK(wdt_supervisor_check_and_kick(), "concurrent IRQ preemption across 0xFFFFFFFF->0 must remain fresh");
	CHECK(g_irq_preempt_ran, "wraparound concurrent IRQ hook did not execute");
	CHECK(chVTGetSystemTimeX() == 1u, "expected wrapped tick 1, got %u", (unsigned)chVTGetSystemTimeX());
	CHECK(feed_timestamp[THREAD_MCPWM] == 1u, "ISR feed must store wrapped tick 1");
}

static void preempt_hook_run_supervisor(void) {
	/* Simulate supervisor preempting right after IWDG_WriteAccessCmd(Enable) */
	bool kicked = wdt_supervisor_check_and_kick();
	if (kicked) {
		fprintf(stderr, "FAIL [preempt_hook]: supervisor kicked IWDG during slow-mode reconfiguration\n");
		g_failures++;
	}
}

static void test_flash_slow_mode_and_sleep_resync(void) {
	sim_reset(47000u, 10000u);
	timeout_init();

	systime_t prev = chVTGetSystemTimeX();

	/* Run normally for 20 ms */
	for (int ms = 0; ms < 20; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		if ((ms % 10) == 0) {
			timeout_thread_step();
		}
		CHECK(wdt_supervisor_check_and_kick(), "pre-flash kick failed");
		prev = wdt_supervisor_sleep_step(prev);
	}

	/* Enter flash maintenance slow mode with elapsed-time 5-LSI-cycle PVU/RVU
	 * sync delay AND supervisor preemption right after IWDG_WriteAccessCmd(Enable). */
	const systime_t saved_mcpwm_ts = feed_timestamp[THREAD_MCPWM];
	const systime_t saved_can_ts = feed_timestamp[THREAD_CANBUS];
	const systime_t saved_timeout_ts = timeout_thread_timestamp;

	g_iwdg.sr_use_lsi_delay = true;
	g_preempt_hook = preempt_hook_run_supervisor;
	timeout_configure_IWDT_slowest();
	g_preempt_hook = NULL;

	CHECK(g_halt_count == 0u, "unexpected chSysHalt during normal slow-mode entry");
	CHECK(!g_iwdg.reset_fired, "IWDG must not expire during normal 5-LSI-cycle slow-mode sync");
	CHECK(g_shutdown_sampling_disabled, "shutdown sampling must be disabled in slow mode");
	CHECK(g_iwdg.rejected_reg_writes == 0u,
			"supervisor preemption clobbered IWDG write-unlock (%u rejected writes)",
			g_iwdg.rejected_reg_writes);
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_256, "slowest mode must latch PR=/256");
	CHECK(g_iwdg.reload == 4000u, "slowest mode must latch RLR=4000");

	/* Simulate a 500 ms flash erase with zero subsystem feeds: supervisor skips
	 * kicking while in slow mode, and hardware IWDG (22+ s) does not expire. */
	uint32_t reloads_in_slow = g_iwdg.reload_count;
	for (int ms = 0; ms < 500; ms++) {
		CHECK(!wdt_supervisor_check_and_kick(), "supervisor must not reload IWDG during slow mode");
		sim_advance_ticks(MS2ST(1));
		CHECK(!g_iwdg.reset_fired, "IWDG should not expire during 500 ms flash erase in slow mode");
	}
	CHECK(g_iwdg.reload_count == reloads_in_slow, "no IWDG reloads expected during slow mode");

	/* Exit flash maintenance back to fast 12 ms IWDG (with elapsed-time LSI sync and preemption). */
	g_preempt_hook = preempt_hook_run_supervisor;
	timeout_configure_IWDT();
	g_preempt_hook = NULL;

	CHECK(g_halt_count == 0u, "unexpected chSysHalt during normal slow-mode exit");
	CHECK(!g_iwdg.reset_fired, "IWDG must not expire during normal 5-LSI-cycle restore sync");
	CHECK(!g_shutdown_sampling_disabled, "shutdown sampling must be re-enabled after flash");
	CHECK(g_iwdg.rejected_reg_writes == 0u, "restore register writes must not be clobbered");
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_4, "fast mode must restore PR=/4");
	CHECK(g_iwdg.reload == 140u, "fast mode must restore RLR=140");
	CHECK(feed_timestamp[THREAD_MCPWM] == saved_mcpwm_ts,
			"flash maintenance must not fabricate THREAD_MCPWM timestamp");
	CHECK(feed_timestamp[THREAD_CANBUS] == saved_can_ts,
			"flash maintenance must not fabricate THREAD_CANBUS timestamp");
	CHECK(timeout_thread_timestamp == saved_timeout_ts,
			"flash maintenance must not fabricate timeout_thread_timestamp");

	/* Immediately after returning from 500 ms flash erase:
	 * 1. Bounded one-shot post-flash grace allows supervisor to kick cleanly
	 *    without modifying genuine subsystem timestamps.
	 * 2. wdt_supervisor_sleep_step resyncs prev in a single call instead of spinning
	 *    through 500 catch-up iterations. */
	CHECK(wdt_supervisor_check_and_kick(), "post-flash kick must succeed under bounded grace");
	uint32_t sleeps_before = g_sleep_window_actual_sleeps;
	prev = wdt_supervisor_sleep_step(prev);
	CHECK(g_sleep_window_actual_sleeps == sleeps_before + 1u,
			"sleep step must resync and sleep once after long stall, not spin");
	CHECK(g_last_sleep_ticks == WDT_SUPERVISOR_PERIOD,
			"resynced sleep should wait 1 full supervisor period (%u ticks), got %u",
			(unsigned)WDT_SUPERVISOR_PERIOD, (unsigned)g_last_sleep_ticks);

	/* Verify genuine stall detection is fully active again after exiting slow mode */
	for (int ms = 0; ms < 30; ms++) {
		wdt_supervisor_check_and_kick();
		sim_advance_ticks(MS2ST(1));
		if (g_iwdg.reset_fired) {
			break;
		}
	}
	CHECK(g_iwdg.reset_fired, "IWDG must still expire on genuine post-flash stall");

	/* --- Cover all 4 IWDG->SR stuck failure points -> chSysHalt("IWDG config timeout") --- */

	/* 1. Enter slow mode, pre-write iwdg_wait_sr_clear() stuck */
	sim_reset(47000u, 30000u);
	timeout_init();
	g_iwdg.sr_stuck = true;
	mock_iwdg_regs.SR = IWDG_SR_RVU | IWDG_SR_PVU;
	uint32_t reloads_before_stuck = g_iwdg.reload_count;
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 1u, "slowest pre-write stuck SR must invoke chSysHalt once (got %u)", g_halt_count);
	CHECK(g_halt_reason != NULL && strcmp(g_halt_reason, "IWDG config timeout") == 0,
			"unexpected halt reason: %s", g_halt_reason ? g_halt_reason : "(null)");
	CHECK((g_iwdg.reload_count - reloads_before_stuck) <= 1u,
			"stuck IWDG->SR must not keep reloading IWDG in a loop (reloads=%u)",
			g_iwdg.reload_count - reloads_before_stuck);
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_4 && g_iwdg.reload == 140u,
			"pre-write abort must not write PR/RLR");
	CHECK(!wdt_supervisor_check_and_kick(), "supervisor must stay paused after slowest pre-write halt");
	/* Target chSysHalt requests a software reset. The host halt stub returns, so
	 * advance time separately if also checking the still-fast hardware IWDG. */
	sim_advance_ticks(MS2ST(13));
	CHECK(g_iwdg.reset_fired, "hardware IWDG must expire after the host halt stub returns");

	/* 2. Enter slow mode, post-write iwdg_wait_sr_clear() stuck */
	sim_reset(47000u, 31000u);
	timeout_init();
	mock_iwdg_regs.SR = 0u; /* pre-write check passes */
	g_iwdg.sr_stuck = true; /* PR/RLR writes set PVU|RVU and never clear */
	reloads_before_stuck = g_iwdg.reload_count;
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 1u, "slowest post-write stuck SR must invoke chSysHalt once (got %u)", g_halt_count);
	CHECK(g_halt_reason != NULL && strcmp(g_halt_reason, "IWDG config timeout") == 0,
			"unexpected halt reason: %s", g_halt_reason ? g_halt_reason : "(null)");
	CHECK((g_iwdg.reload_count - reloads_before_stuck) == 1u,
			"post-write stuck SR must not perform final reload (reloads=%u)",
			g_iwdg.reload_count - reloads_before_stuck);
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_256 && g_iwdg.reload == 4000u,
			"post-write path must have attempted PR=/256 RLR=4000");
	CHECK(!wdt_supervisor_check_and_kick(), "supervisor must stay paused after slowest post-write halt");

	/* 3. Exit slow mode (restore normal), pre-write iwdg_wait_sr_clear() stuck */
	sim_reset(47000u, 32000u);
	timeout_init();
	g_iwdg.sr_use_lsi_delay = true;
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 0u, "setup slow mode failed");
	g_iwdg.sr_stuck = true;
	mock_iwdg_regs.SR = IWDG_SR_RVU | IWDG_SR_PVU;
	reloads_before_stuck = g_iwdg.reload_count;
	timeout_configure_IWDT();
	CHECK(g_halt_count == 1u, "restore pre-write stuck SR must invoke chSysHalt once (got %u)", g_halt_count);
	CHECK(g_halt_reason != NULL && strcmp(g_halt_reason, "IWDG config timeout") == 0,
			"unexpected halt reason: %s", g_halt_reason ? g_halt_reason : "(null)");
	CHECK((g_iwdg.reload_count - reloads_before_stuck) <= 1u,
			"restore pre-write stuck SR must not reload in a loop (reloads=%u)",
			g_iwdg.reload_count - reloads_before_stuck);
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_256 && g_iwdg.reload == 4000u,
			"restore pre-write abort must not write PR/RLR");
	CHECK(g_shutdown_sampling_disabled, "restore pre-write abort must not re-enable shutdown sampling");
	CHECK(!wdt_supervisor_check_and_kick(), "supervisor must stay paused after restore pre-write halt");

	/* 4. Exit slow mode (restore normal), post-write iwdg_wait_sr_clear() stuck */
	sim_reset(47000u, 33000u);
	timeout_init();
	g_iwdg.sr_use_lsi_delay = true;
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 0u, "setup slow mode failed");
	mock_iwdg_regs.SR = 0u; /* pre-write check passes */
	g_iwdg.sr_stuck = true; /* PR/RLR writes set PVU|RVU and never clear */
	reloads_before_stuck = g_iwdg.reload_count;
	timeout_configure_IWDT();
	CHECK(g_halt_count == 1u, "restore post-write stuck SR must invoke chSysHalt once (got %u)", g_halt_count);
	CHECK(g_halt_reason != NULL && strcmp(g_halt_reason, "IWDG config timeout") == 0,
			"unexpected halt reason: %s", g_halt_reason ? g_halt_reason : "(null)");
	CHECK((g_iwdg.reload_count - reloads_before_stuck) == 1u,
			"restore post-write stuck SR must not perform final reload (reloads=%u)",
			g_iwdg.reload_count - reloads_before_stuck);
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_4 && g_iwdg.reload == 140u,
			"restore post-write path must have attempted PR=/4 RLR=140");
	CHECK(g_shutdown_sampling_disabled, "restore post-write abort must not re-enable shutdown sampling");
	CHECK(!wdt_supervisor_check_and_kick(), "supervisor must stay paused after restore post-write halt");
}

static void run_healthy_ms(int duration_ms) {
	for (int ms = 0; ms < duration_ms; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		if ((ms % 10) == 0) {
			timeout_thread_step();
		}
		if (!wdt_supervisor_check_and_kick()) {
			fprintf(stderr, "FAIL [run_healthy_ms]: supervisor failed to kick at ms=%d\n", ms);
			g_failures++;
			return;
		}
		sim_advance_ticks(MS2ST(1));
		if (g_iwdg.reset_fired) {
			fprintf(stderr, "FAIL [run_healthy_ms]: false IWDG reset at ms=%d\n", ms);
			g_failures++;
			return;
		}
	}
}

typedef struct {
	bool mcpwm_alive;
	bool can_alive;
	bool timeout_alive;
	uint32_t mcpwm_period_ms;
	uint32_t can_period_ms;
	uint32_t timeout_period_ms;
	uint32_t ms_elapsed;
} backpressure_sim_t;

static backpressure_sim_t g_bp_sim;

static void bp_sleep_hook(uint32_t ms) {
	for (uint32_t i = 0; i < ms; i++) {
		sim_advance_ticks(MS2ST(1));
		g_bp_sim.ms_elapsed++;
		if (g_bp_sim.mcpwm_alive && (g_bp_sim.ms_elapsed % g_bp_sim.mcpwm_period_ms) == 0u) {
			timeout_feed_WDT(THREAD_MCPWM);
		}
		if (g_bp_sim.can_alive && (g_bp_sim.ms_elapsed % g_bp_sim.can_period_ms) == 0u) {
			timeout_feed_WDT(THREAD_CANBUS);
		}
		if (g_bp_sim.timeout_alive && (g_bp_sim.ms_elapsed % g_bp_sim.timeout_period_ms) == 0u) {
			timeout_thread_step();
		}
		wdt_supervisor_check_and_kick();
	}
}

static void bp_sim_configure(bool mcpwm_alive, bool can_alive, bool timeout_alive,
		uint32_t mcpwm_ms, uint32_t can_ms, uint32_t timeout_ms) {
	g_bp_sim.mcpwm_alive = mcpwm_alive;
	g_bp_sim.can_alive = can_alive;
	g_bp_sim.timeout_alive = timeout_alive;
	g_bp_sim.mcpwm_period_ms = mcpwm_ms;
	g_bp_sim.can_period_ms = can_ms;
	g_bp_sim.timeout_period_ms = timeout_ms;
	g_bp_sim.ms_elapsed = 0u;
	g_sleep_ms_hook = bp_sleep_hook;
}

static bool run_maintenance_chunk(double slow_us, bool suspend_systick) {
	if (!timeout_wdt_maintenance_acquire()) {
		return false;
	}
	if (!timeout_wdt_maintenance_enter()) {
		timeout_wdt_maintenance_release();
		return false;
	}
	if (suspend_systick) {
		/* Under utils_sys_lock_cnt() / chSysLock(), SysTick is frozen while
		 * hardware LSI continues clocking the slow-mode IWDG. */
		sim_advance_us(slow_us);
	} else {
		sim_advance_ticks((systime_t)((slow_us / 1000.0) * (double)MS2ST(1)));
	}
	timeout_wdt_maintenance_exit();
	return true;
}

static void test_flash_maintenance_state_machine_and_lock_ordering(void) {
	/* 0. Pre-init maintenance calls (e.g. conf_general_init before timeout_init)
	 * must succeed safely and balance locks/mutexes. */
	sim_reset(47000u, 38000u);
	init_done = false;
	CHECK(timeout_wdt_maintenance_acquire(), "pre-init maintenance acquire must succeed");
	CHECK(timeout_wdt_maintenance_enter(), "pre-init maintenance enter must succeed");
	CHECK(g_sys_lock_cnt == 1, "pre-init maintenance enter must acquire utils_sys_lock_cnt");
	CHECK(g_shutdown_sampling_disabled, "pre-init maintenance enter must disable shutdown sampling");
	CHECK(g_shutdown_called_under_sys_lock == 0u,
			"SHUTDOWN_SET_SAMPLING_DISABLED(true) called inside utils_sys_lock_cnt");
	timeout_wdt_maintenance_exit();
	CHECK(g_sys_lock_cnt == 0, "pre-init maintenance exit must release utils_sys_lock_cnt");
	CHECK(!g_shutdown_sampling_disabled, "pre-init maintenance exit must re-enable shutdown sampling");
	CHECK(g_shutdown_called_under_sys_lock == 0u,
			"SHUTDOWN_SET_SAMPLING_DISABLED(false) called inside utils_sys_lock_cnt");
	CHECK(g_mtx_lock_count == g_mtx_unlock_count && wdt_maint_mtx.locked == 0,
			"pre-init maintenance mutex imbalanced");

	/* 1. Explicit NORMAL -> MAINTENANCE -> RECOVERY -> NORMAL transitions,
	 * acquire/release abort path, lock ordering, and genuine timestamp preservation. */
	sim_reset(47000u, 40000u);
	timeout_init();
	run_healthy_ms(10);

	CHECK(wdt_state == WDT_STATE_NORMAL, "expected NORMAL state before maintenance");
	/* Abort path (e.g. motor release wait timed out): release unlocks mutex cleanly */
	CHECK(timeout_wdt_maintenance_acquire(), "healthy acquire for abort path failed");
	CHECK(wdt_state == WDT_STATE_NORMAL, "acquire alone must not enter MAINTENANCE");
	CHECK(g_sys_lock_cnt == 0, "acquire alone must not acquire sys lock");
	timeout_wdt_maintenance_release();
	CHECK(g_mtx_lock_count == g_mtx_unlock_count && wdt_maint_mtx.locked == 0,
			"acquire+release mutex imbalanced");

	const systime_t ts_mcpwm = feed_timestamp[THREAD_MCPWM];
	const systime_t ts_can = feed_timestamp[THREAD_CANBUS];
	const systime_t ts_timeout = timeout_thread_timestamp;

	CHECK(timeout_wdt_maintenance_acquire(), "healthy maintenance acquire failed");
	CHECK(timeout_wdt_maintenance_enter(), "healthy maintenance enter failed");
	CHECK(wdt_state == WDT_STATE_MAINTENANCE, "expected MAINTENANCE state inside flash window");
	CHECK(g_sys_lock_cnt == 1, "expected sys_lock_cnt == 1 inside maintenance");
	CHECK(g_shutdown_sampling_disabled, "expected shutdown sampling disabled inside maintenance");
	CHECK(!wdt_supervisor_check_and_kick(), "supervisor must not kick during MAINTENANCE");
	sim_advance_us(500000.0); /* 500 ms flash erase, SysTick frozen */
	timeout_wdt_maintenance_exit();

	CHECK(wdt_state == WDT_STATE_RECOVERY, "expected RECOVERY state right after maintenance end");
	CHECK(g_sys_lock_cnt == 0, "expected sys_lock_cnt == 0 after maintenance end");
	CHECK(!g_shutdown_sampling_disabled, "expected shutdown sampling re-enabled after maintenance end");
	CHECK(g_shutdown_called_under_sys_lock == 0u,
			"SHUTDOWN_SET_SAMPLING_DISABLED must never run inside utils_sys_lock_cnt");
	CHECK(g_mtx_lock_count == g_mtx_unlock_count && wdt_maint_mtx.locked == 0,
			"maintenance mutex imbalanced after end");
	CHECK(feed_timestamp[THREAD_MCPWM] == ts_mcpwm, "maintenance fabricated MCPWM timestamp");
	CHECK(feed_timestamp[THREAD_CANBUS] == ts_can, "maintenance fabricated CANBUS timestamp");
	CHECK(timeout_thread_timestamp == ts_timeout, "maintenance fabricated timeout_thread timestamp");
	CHECK(wdt_supervisor_check_and_kick(), "supervisor must kick during valid RECOVERY window");
	CHECK(wdt_state == WDT_STATE_RECOVERY, "state must stay RECOVERY until all channels progress");

	/* Feed MCPWM + CANBUS first; state stays RECOVERY until timeout_thread progresses too. */
	sim_advance_ticks(MS2ST(1));
	timeout_feed_WDT(THREAD_MCPWM);
	timeout_feed_WDT(THREAD_CANBUS);
	CHECK(wdt_supervisor_check_and_kick(), "supervisor kick failed during partial recovery");
	CHECK(wdt_state == WDT_STATE_RECOVERY, "partial recovery must not transition to NORMAL");

	/* Once timeout_thread reports real progress, RECOVERY completes -> NORMAL. */
	sim_advance_ticks(MS2ST(9));
	timeout_feed_WDT(THREAD_MCPWM);
	timeout_thread_step();
	CHECK(wdt_supervisor_check_and_kick(), "supervisor kick failed on final channel recovery");
	CHECK(wdt_state == WDT_STATE_NORMAL, "state must return to NORMAL once all channels progress");
	run_healthy_ms(30);
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "healthy post-recovery run failed");
}

static void test_flash_refloat_80_and_256_word_eeprom_bursts(void) {
	/* 1. Refloat 1.3.1 exact write_cfg_to_eeprom() workload: 80 consecutive
	 * store_eeprom_var() calls with 0 ms caller yield, immediately followed by
	 * store_backup_data() (81 tight-loop maintenance cycles). Option A
	 * backpressure yields before utils_sys_lock_cnt() so mandatory subsystems
	 * complete RECOVERY between writes with zero halts and zero resets. */
	sim_reset(47000u, 50000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(true, true, true, 1u, 10u, 10u);

	for (int word = 0; word < 80; word++) {
		CHECK(run_maintenance_chunk(1500.0, true),
				"Refloat 80-word EEPROM burst failed at word %d", word);
		CHECK(g_halt_count == 0u, "unexpected chSysHalt during Refloat burst at word %d", word);
		CHECK(!g_iwdg.reset_fired, "false IWDG reset during Refloat burst at word %d", word);
	}
	/* Immediately follow with store_backup_data() (18 ms flash write) */
	CHECK(run_maintenance_chunk(18000.0, true), "store_backup_data after Refloat burst failed");
	CHECK(g_sleep_ms_total >= 80u, "Option A backpressure did not yield between consecutive writes");
	CHECK(g_shutdown_called_under_sys_lock == 0u,
			"SHUTDOWN_SET_SAMPLING_DISABLED called under sys lock during Refloat burst");
	CHECK(g_mtx_lock_count == g_mtx_unlock_count && wdt_maint_mtx.locked == 0,
			"maintenance mutex imbalanced after Refloat burst");
	g_sleep_ms_hook = NULL;
	g_shutdown_hook = NULL;
	run_healthy_ms(30);
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "post-Refloat healthy run failed");

	/* 2. Full 256-word EEPROM_VARS_CUSTOM burst (0 ms caller yield): proves
	 * no fixed-budget ceiling exists for healthy tight-loop EEPROM writers. */
	sim_reset(47000u, 55000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(true, true, true, 1u, 10u, 10u);

	for (int word = 0; word < 256; word++) {
		CHECK(run_maintenance_chunk(1200.0, true),
				"256-word custom EEPROM burst failed at word %d", word);
	}
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "256-word EEPROM burst caused false halt/reset");
	CHECK(g_shutdown_called_under_sys_lock == 0u, "shutdown sampling called under sys lock");
	g_sleep_ms_hook = NULL;
	g_shutdown_hook = NULL;
	run_healthy_ms(20);
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "post-256-word healthy run failed");
}

static void test_flash_realistic_firmware_update_and_config_store(void) {
	/* Workload A: 800 ms sector erase + 512 write chunks (1.5..12 ms slow mode)
	 * with variable active gaps (0.2..5 ms) under Option A backpressure. */
	sim_reset(47000u, 60000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(true, true, true, 1u, 4u, 10u);

	CHECK(run_maintenance_chunk(800000.0, true), "firmware sector erase failed");
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "firmware erase caused false halt/reset");

	const uint32_t gap_ticks_pattern[] = { 2u, 5u, 10u, 20u, 50u, 3u, 8u, 15u };
	const double slow_us_pattern[] = { 1500.0, 3000.0, 6000.0, 12000.0, 2500.0 };
	for (int chunk = 0; chunk < 512; chunk++) {
		uint32_t gap_ticks = gap_ticks_pattern[chunk % 8];
		for (uint32_t t = 0; t < gap_ticks; t++) {
			sim_advance_ticks(1u);
			timeout_feed_WDT(THREAD_MCPWM);
		}
		CHECK(run_maintenance_chunk(slow_us_pattern[chunk % 5], true),
				"firmware write chunk %d failed", chunk);
		CHECK(g_halt_count == 0u && !g_iwdg.reset_fired,
				"false halt/reset during firmware update at chunk %d", chunk);
	}
	g_sleep_ms_hook = NULL;
	g_shutdown_hook = NULL;
	run_healthy_ms(30);
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "post-update healthy run failed");

	/* Workload B: consecutive store_app_configuration + store_backup_data +
	 * 450 ms EEPROM sector erase with 0 ms caller gap between operations. */
	sim_reset(47000u, 65000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(true, true, true, 1u, 10u, 10u);

	CHECK(run_maintenance_chunk(25000.0, true), "store_app_configuration failed");
	CHECK(run_maintenance_chunk(18000.0, true), "chained store_backup_data failed");
	CHECK(run_maintenance_chunk(450000.0, true), "EEPROM page rollover sector erase failed");
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "consecutive config+backup+EEPROM erase failed");
	g_sleep_ms_hook = NULL;
	g_shutdown_hook = NULL;
	run_healthy_ms(30);
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "post-config-store healthy run failed");
}

static void test_flash_deadlock_backpressure_refuses_and_expires(void) {
	/* Repeated flash chunk submissions while any mandatory subsystem is deadlocked
	 * MUST NOT renew slow mode indefinitely: chunk 0 completes -> RECOVERY;
	 * chunk 1 blocks in Option A backpressure, never sees progress from the
	 * deadlocked channel, returns false with ZERO IWDG reloads (even if retried),
	 * and hardware IWDG expires cleanly without spurious chSysHalt. */

	/* 1. Deadlocked timeout_thread (across 47 kHz and 17 kHz LSI) */
	const uint32_t lsi_freqs[] = { 47000u, 17000u };
	for (size_t f = 0; f < sizeof(lsi_freqs) / sizeof(lsi_freqs[0]); f++) {
		sim_reset(lsi_freqs[f], 70000u + (systime_t)(f * 1000u));
		timeout_init();
		run_healthy_ms(20);
		bp_sim_configure(true, true, false, 1u, 10u, 10u); /* timeout_thread deadlocked */

		const systime_t stalled_timeout_ts = timeout_thread_timestamp;
		CHECK(run_maintenance_chunk(50000.0, true), "first chunk while fresh should succeed (lsi=%u)", lsi_freqs[f]);
		CHECK(wdt_state == WDT_STATE_RECOVERY, "must be in RECOVERY after chunk 0");

		uint32_t reloads_before_reject = g_iwdg.reload_count;
		bool chunk1_ok = run_maintenance_chunk(50000.0, true);
		CHECK(!chunk1_ok, "chunk 1 must be refused when timeout_thread never recovers (lsi=%u)", lsi_freqs[f]);
		/* Retrying while still deadlocked must keep refusing with zero IWDG reloads */
		bool chunk2_ok = run_maintenance_chunk(50000.0, true);
		CHECK(!chunk2_ok, "chunk 2 retry must also be refused (lsi=%u)", lsi_freqs[f]);
		CHECK(timeout_thread_timestamp == stalled_timeout_ts, "timeout_thread timestamp fabricated");
		CHECK(g_halt_count == 0u, "deadlock backpressure must let IWDG expire without premature chSysHalt");
		CHECK(g_mtx_lock_count == g_mtx_unlock_count && wdt_maint_mtx.locked == 0,
				"mutex leaked on refused maintenance");
		/* At most ~19 supervisor kicks during [0..19] ms before WDT_DEADLINE_TIMEOUT,
		 * and ZERO reloads from the refused maintenance calls themselves. */
		CHECK((g_iwdg.reload_count - reloads_before_reject) <= 20u,
				"refused maintenance still reloaded IWDG (delta=%u, lsi=%u)",
				g_iwdg.reload_count - reloads_before_reject, lsi_freqs[f]);
		CHECK(g_iwdg.reset_fired,
				"hardware IWDG must expire while chunks keep arriving with deadlocked timeout_thread (lsi=%u)",
				lsi_freqs[f]);
	}

	/* 2. Deadlocked THREAD_MCPWM */
	sim_reset(47000u, 73000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(false, true, true, 1u, 10u, 10u); /* MCPWM deadlocked */
	CHECK(run_maintenance_chunk(50000.0, true), "chunk 0 while MCPWM fresh should succeed");
	CHECK(!run_maintenance_chunk(50000.0, true), "chunk 1 must fail when MCPWM is deadlocked");
	CHECK(!run_maintenance_chunk(50000.0, true), "chunk 2 retry must also fail when MCPWM is deadlocked");
	CHECK(g_iwdg.reset_fired, "IWDG must expire when MCPWM deadlocks across flash chunks");
	CHECK(g_halt_count == 0u, "no premature chSysHalt on MCPWM deadlock");

#if CAN_ENABLE
	/* 3. Deadlocked THREAD_CANBUS (25 ms deadline + 12.0 ms IWDG = 37 ms > 30 ms wait) */
	sim_reset(47000u, 75000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(true, false, true, 1u, 10u, 10u); /* CANBUS deadlocked */
	CHECK(run_maintenance_chunk(50000.0, true), "chunk 0 while CANBUS fresh should succeed");
	CHECK(!run_maintenance_chunk(50000.0, true), "chunk 1 must fail when CANBUS is deadlocked");
	CHECK(!run_maintenance_chunk(50000.0, true), "chunk 2 retry must also fail when CANBUS is deadlocked");
	CHECK(g_iwdg.reset_fired, "IWDG must expire when CANBUS deadlocks across flash chunks");
	CHECK(g_halt_count == 0u, "no premature chSysHalt on CANBUS deadlock");
#endif
}

static void test_flash_already_stale_backpressure_and_expiry(void) {
	/* A. Already stale before flash, but thread is healthy (just transiently delayed):
	 * Option A backpressure yields unlocked, lets the healthy thread run, and
	 * proceeds cleanly with zero false reset! */
	sim_reset(47000u, 80000u);
	timeout_init();
	run_healthy_ms(10);
	timeout_thread_step();
	for (int ms = 0; ms < 20; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		if (ms < 19) {
			wdt_supervisor_check_and_kick();
		}
		sim_advance_ticks(MS2ST(1));
	}
	/* timeout_thread is now 20 ms stale, but alive (runs every 3 ms once yielded) */
	bp_sim_configure(true, true, true, 1u, 5u, 3u);
	CHECK(run_maintenance_chunk(50000.0, true),
			"transiently delayed healthy thread must recover during unlocked backpressure");
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired,
			"transiently delayed healthy thread caused false halt/reset");

	/* B. Already stale before flash and genuinely deadlocked:
	 * Option A backpressure yields, sees zero progress, refuses maintenance with
	 * ZERO IWDG reloads, and hardware IWDG expires cleanly. */
	sim_reset(47000u, 82000u);
	timeout_init();
	run_healthy_ms(10);
	timeout_thread_step();
	for (int ms = 0; ms < 20; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		if (ms < 19) {
			wdt_supervisor_check_and_kick();
		}
		sim_advance_ticks(MS2ST(1));
	}
	CHECK(!g_iwdg.reset_fired, "watchdog must be alive immediately before refused maintenance");
	bp_sim_configure(true, true, false, 1u, 5u, 10u);
	uint32_t reloads_before = g_iwdg.reload_count;
	CHECK(!run_maintenance_chunk(50000.0, true),
			"already-stale deadlocked timeout_thread must be refused maintenance");
	CHECK(g_iwdg.reload_count == reloads_before,
			"refused already-stale maintenance must not reload IWDG (reloads=%u)",
			g_iwdg.reload_count - reloads_before);
	CHECK(g_iwdg.reset_fired, "already-stale deadlocked timeout_thread must trigger IWDG reset");
	CHECK(g_halt_count == 0u, "already-stale deadlock should expire via IWDG, not premature halt");
}

static void test_flash_repeated_slowest_entry_and_dpt_restore(void) {
	/* 1. Repeated timeout_configure_IWDT_slowest() calls without an intervening
	 * timeout_configure_IWDT() restore must be idempotent and MUST NOT reload
	 * hardware IWDG again, so slow mode cannot be extended indefinitely. */
	const uint32_t lsi_freqs[] = { 47000u, 32000u, 17000u };
	for (size_t f = 0; f < sizeof(lsi_freqs) / sizeof(lsi_freqs[0]); f++) {
		sim_reset(lsi_freqs[f], 90000u + (systime_t)(f * 1000u));
		timeout_init();
		run_healthy_ms(20);

		timeout_configure_IWDT_slowest();
		CHECK(g_halt_count == 0u, "initial slow-mode entry halted unexpectedly (lsi=%u)", lsi_freqs[f]);
		CHECK(wdt_state == WDT_STATE_MAINTENANCE, "expected MAINTENANCE state");
		uint32_t reloads_after_first = g_iwdg.reload_count;

		for (int sec = 0; sec < 70; sec++) {
			sim_advance_us(1000000.0);
			timeout_configure_IWDT_slowest();
			CHECK(g_iwdg.reload_count == reloads_after_first,
					"repeated slow-mode entry reloaded IWDG at sec=%d (lsi=%u)", sec, lsi_freqs[f]);
			if (g_iwdg.reset_fired) {
				break;
			}
		}
		CHECK(g_halt_count == 0u, "idempotent slow-mode entry must not halt (lsi=%u)", lsi_freqs[f]);
		CHECK(g_iwdg.reset_fired, "hardware IWDG must expire despite repeated slow-mode entry (lsi=%u)", lsi_freqs[f]);
	}

	/* 2. terminal_dpt ("double_pulse") sequence via timeout_wdt_diagnostic_enter/exit:
	 * retains wdt_maint_mtx across the diagnostic without holding utils_sys_lock_cnt(),
	 * pauses supervisor while MCPWM is de-inited, restores normal IWDG via
	 * timeout_wdt_diagnostic_exit(), recovers to NORMAL, and runs > 25 s with zero reset. */
	sim_reset(47000u, 95000u);
	timeout_init();
	run_healthy_ms(20);

	CHECK(timeout_wdt_diagnostic_enter(), "healthy diagnostic enter must succeed");
	CHECK(wdt_state == WDT_STATE_MAINTENANCE, "DPT must enter MAINTENANCE");
	CHECK(wdt_maint_mtx.locked == 1, "diagnostic enter must retain wdt_maint_mtx across diagnostic");
	CHECK(g_sys_lock_cnt == 0, "diagnostic enter must not hold utils_sys_lock_cnt");
	/* MCPWM stopped for 50 ms during double-pulse test */
	for (int ms = 0; ms < 50; ms++) {
		sim_advance_ticks(MS2ST(1));
		CHECK(!wdt_supervisor_check_and_kick(), "supervisor must stay paused during DPT");
	}
	/* FOC re-initialized, then terminal_dpt calls timeout_wdt_diagnostic_exit() */
	timeout_wdt_diagnostic_exit();
	CHECK(wdt_state == WDT_STATE_RECOVERY, "DPT restore must enter RECOVERY");
	CHECK(wdt_maint_mtx.locked == 0 && g_mtx_lock_count == g_mtx_unlock_count,
			"diagnostic exit must release wdt_maint_mtx");
	CHECK(!g_shutdown_sampling_disabled, "DPT restore must re-enable shutdown sampling");
	/* Run healthy for 25 seconds (> 21.8 s slow-mode window at 47 kHz LSI) */
	run_healthy_ms(25000);
	CHECK(wdt_state == WDT_STATE_NORMAL, "DPT must complete recovery back to NORMAL");
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "DPT restore must not reset after slow window");

	/* 3. Diagnostic admission failure when a mandatory channel is deadlocked:
	 * timeout_wdt_diagnostic_enter() returns false (so caller aborts before
	 * mcpwm_deinit()), releases wdt_maint_mtx, and does not reload IWDG. */
	sim_reset(47000u, 96000u);
	timeout_init();
	run_healthy_ms(10);
	timeout_thread_step();
	for (int ms = 0; ms < 20; ms++) {
		timeout_feed_WDT(THREAD_MCPWM);
		timeout_feed_WDT(THREAD_CANBUS);
		if (ms < 19) {
			wdt_supervisor_check_and_kick();
		}
		sim_advance_ticks(MS2ST(1));
	}
	CHECK(!g_iwdg.reset_fired, "watchdog must be alive immediately before refused diagnostic");
	bp_sim_configure(true, true, false, 1u, 10u, 10u);
	uint32_t reloads_before_diag = g_iwdg.reload_count;
	CHECK(!timeout_wdt_diagnostic_enter(), "diagnostic enter must return false when timeout_thread is deadlocked");
	CHECK(wdt_maint_mtx.locked == 0 && g_mtx_lock_count == g_mtx_unlock_count,
			"failed diagnostic enter must release wdt_maint_mtx");
	CHECK(g_iwdg.reload_count == reloads_before_diag, "failed diagnostic enter must not reload IWDG");
	CHECK(g_iwdg.reset_fired, "failed diagnostic enter must let hardware IWDG expire");
}

static void toctou_stale_shutdown_hook(bool disabled) {
	if (disabled) {
		/* Simulate SHUTDOWN_SET_SAMPLING_DISABLED(true) blocking long enough
		 * for timeout_thread to age past WDT_DEADLINE_TIMEOUT (20 ms), while
		 * keeping MCPWM/CANBUS fresh so IWDG has not expired yet. */
		for (int ms = 0; ms < 20; ms++) {
			timeout_feed_WDT(THREAD_MCPWM);
			timeout_feed_WDT(THREAD_CANBUS);
			if (ms < 19) {
				wdt_supervisor_check_and_kick();
			}
			sim_advance_ticks(MS2ST(1));
		}
	}
}

static void toctou_motor_running_hook(bool disabled) {
	if (disabled) {
		/* A motor command is accepted after the earlier release wait and just
		 * before maintenance masks scheduling for its final admission check. */
		g_motor_state[0] = MC_STATE_RUNNING;
	}
}

static void test_flash_toctou_recheck_under_lock(void) {
	/* A. Channel becomes stale while SHUTDOWN_SET_SAMPLING_DISABLED(true) runs,
	 * then recovers on retry: timeout_wdt_maintenance_enter() must catch the
	 * staleness under utils_sys_lock_cnt(), unwind, retry, and succeed cleanly. */
	sim_reset(47000u, 97000u);
	timeout_init();
	run_healthy_ms(10);
	timeout_thread_step();
	bp_sim_configure(true, true, true, 1u, 5u, 2u);
	g_shutdown_hook = toctou_stale_shutdown_hook;

	CHECK(timeout_wdt_maintenance_acquire(), "TOCTOU A acquire failed");
	CHECK(timeout_wdt_maintenance_enter(), "TOCTOU A enter must recover and succeed");
	CHECK(wdt_state == WDT_STATE_MAINTENANCE, "TOCTOU A must reach MAINTENANCE");
	CHECK(g_sleep_ms_total >= 1u, "TOCTOU A should have unwound and retried after staleness");
	CHECK(g_shutdown_called_under_sys_lock == 0u, "TOCTOU A called shutdown under sys lock");
	timeout_wdt_maintenance_exit();
	CHECK(g_halt_count == 0u && !g_iwdg.reset_fired, "TOCTOU A caused false halt/reset");

	/* B. Channel becomes stale during SHUTDOWN_SET_SAMPLING_DISABLED(true) and
	 * is genuinely deadlocked: enter() must catch it under lock, never enter
	 * MAINTENANCE or reload IWDG, unwind locks, and let IWDG expire. */
	sim_reset(47000u, 98000u);
	timeout_init();
	run_healthy_ms(10);
	timeout_thread_step();
	bp_sim_configure(true, true, false, 1u, 5u, 10u);
	g_shutdown_hook = toctou_stale_shutdown_hook;

	CHECK(timeout_wdt_maintenance_acquire(), "TOCTOU B acquire while fresh should succeed");
	uint32_t reloads_before = g_iwdg.reload_count;
	bool entered = timeout_wdt_maintenance_enter();
	CHECK(!entered, "TOCTOU B enter must fail when channel went stale and stayed deadlocked");
	CHECK(wdt_state == WDT_STATE_NORMAL, "TOCTOU B must not enter MAINTENANCE");
	CHECK(g_sys_lock_cnt == 0, "TOCTOU B must unwind utils_sys_lock_cnt on failure");
	CHECK(!g_shutdown_sampling_disabled, "TOCTOU B must re-enable shutdown sampling on failure");
	/* Reloads during hook's 19 healthy kicks only; zero reloads from enter() itself */
	CHECK((g_iwdg.reload_count - reloads_before) <= 19u,
			"TOCTOU B enter reloaded IWDG despite stale channel");
	timeout_wdt_maintenance_release();
	CHECK(g_mtx_lock_count == g_mtx_unlock_count && wdt_maint_mtx.locked == 0,
			"TOCTOU B mutex imbalanced");
	CHECK(g_iwdg.reset_fired, "TOCTOU B deadlocked channel must trigger IWDG reset");

	/* C. The motor becomes active while shutdown sampling is disabled, after
	 * the caller's release wait. Maintenance must refuse admission under lock. */
	sim_reset(47000u, 99000u);
	timeout_init();
	run_healthy_ms(10);
	timeout_thread_step();
	CHECK(timeout_wdt_maintenance_acquire(), "TOCTOU C acquire failed");
	g_shutdown_hook = toctou_motor_running_hook;
	uint32_t reloads_before_motor_check = g_iwdg.reload_count;
	CHECK(!timeout_wdt_maintenance_enter(), "TOCTOU C must refuse a running motor");
	CHECK(wdt_state == WDT_STATE_NORMAL, "TOCTOU C must not enter MAINTENANCE");
	CHECK(g_iwdg.prescaler == IWDG_Prescaler_4 && g_iwdg.reload == 140,
			"TOCTOU C must leave the fast IWDG configuration unchanged");
	CHECK(g_iwdg.reload_count == reloads_before_motor_check,
			"TOCTOU C must not reload IWDG after motor-safe check fails");
	CHECK(g_sys_lock_cnt == 0 && !g_shutdown_sampling_disabled,
			"TOCTOU C must release scheduler and shutdown sampling locks");
	timeout_wdt_maintenance_release();
}

static void test_legacy_api_admission_and_bootloader_handoff(void) {
	/* 1. Alternating legacy timeout_configure_IWDT_slowest() / timeout_configure_IWDT()
	 * while timeout_thread is deadlocked MUST NOT bypass RECOVERY or renew IWDG. */
	sim_reset(47000u, 100000u);
	timeout_init();
	run_healthy_ms(20);
	bp_sim_configure(true, true, false, 1u, 10u, 10u);

	timeout_configure_IWDT_slowest();
	CHECK(wdt_state == WDT_STATE_MAINTENANCE, "first legacy slowest() while fresh should enter MAINTENANCE");
	sim_advance_us(10000.0);
	timeout_configure_IWDT();
	CHECK(wdt_state == WDT_STATE_RECOVERY, "first legacy restore() should enter RECOVERY");

	/* Now alternate legacy slowest()/restore() repeatedly while deadlocked */
	uint32_t reloads_before = g_iwdg.reload_count;
	timeout_configure_IWDT_slowest();
	CHECK(wdt_state == WDT_STATE_RECOVERY, "second legacy slowest() without recovery must be refused");
	timeout_configure_IWDT();
	CHECK(wdt_state == WDT_STATE_RECOVERY, "unmatched legacy restore() must be a no-op");
	timeout_configure_IWDT_slowest();
	timeout_configure_IWDT();
	CHECK((g_iwdg.reload_count - reloads_before) <= 20u,
			"alternating legacy calls bypassed recovery and reloaded IWDG");
	CHECK(g_iwdg.reset_fired, "IWDG must expire despite alternating legacy slow/restore calls");

	/* 2. Bootloader handoff is strictly one-way: restore() and maintenance_acquire()
	 * cannot undo it or reload IWDG after handoff. */
	sim_reset(47000u, 105000u);
	timeout_init();
	run_healthy_ms(20);
	g_iwdg_reconfig_without_sys_lock = 0;
	timeout_wdt_enter_bootloader_handoff();
	CHECK(wdt_state == WDT_STATE_MAINTENANCE, "bootloader handoff must enter MAINTENANCE");
	CHECK(g_iwdg_reconfig_without_sys_lock == 0,
			"bootloader handoff must reconfigure IWDG under scheduler lock");
	CHECK(g_shutdown_sampling_disabled, "bootloader handoff must disable shutdown sampling");
	uint32_t reloads_after_handoff = g_iwdg.reload_count;
	timeout_configure_IWDT();
	CHECK(wdt_state == WDT_STATE_MAINTENANCE, "restore() must not undo bootloader handoff");
	CHECK(g_iwdg.reload_count == reloads_after_handoff, "restore() after handoff must not reload IWDG");
	CHECK(!timeout_wdt_maintenance_acquire(), "maintenance acquire must fail after bootloader handoff");
}

static void test_recovery_deadline_miss_recorded_and_recoverable(void) {
	/* 32 kHz LSI (~17.6 ms hardware IWDG window): timeout_thread misses its 20 ms
	 * recovery deadline, supervisor withholds kicks and records the violation once,
	 * then timeout_thread reports progress at 25 ms before hardware IWDG expires
	 * and supervision resumes cleanly while keeping the violation counter. */
	sim_reset(32000u, 110000u);
	timeout_init();
	run_healthy_ms(20);
	CHECK(timeout_wdt_get_recovery_deadline_misses() == 0u,
			"miss counter must start at 0");

	CHECK(timeout_wdt_maintenance_acquire(), "acquire must succeed");
	CHECK(timeout_wdt_maintenance_enter(), "enter must succeed");
	sim_advance_ticks(MS2ST(2));
	timeout_wdt_maintenance_exit();
	CHECK(wdt_state == WDT_STATE_RECOVERY, "must be in RECOVERY after exit");

	/* Feed MCPWM and CANBUS normally for 24 ms while stalling timeout_thread */
	for (int ms = 1; ms <= 24; ms++) {
		sim_advance_ticks(MS2ST(1));
		timeout_feed_WDT(THREAD_MCPWM);
		if ((ms % 5) == 0) {
			timeout_feed_WDT(THREAD_CANBUS);
		}
		bool kicked = wdt_supervisor_check_and_kick();
		if (ms < 20) {
			CHECK(kicked, "supervisor should kick before 20 ms recovery deadline (ms=%d)", ms);
		} else {
			CHECK(!kicked, "supervisor must stop kicking once 20 ms recovery deadline is missed (ms=%d)", ms);
		}
	}
	CHECK(!g_iwdg.reset_fired, "hardware IWDG should not yet expire 5 ms after deadline miss at 32 kHz LSI");
	CHECK(timeout_wdt_get_recovery_deadline_misses() == 1u,
			"recovery deadline miss must be recorded exactly once per recovery window (got %u)",
			timeout_wdt_get_recovery_deadline_misses());

	/* timeout_thread recovers at 25 ms before hardware IWDG expires */
	sim_advance_ticks(MS2ST(1));
	timeout_feed_WDT(THREAD_MCPWM);
	timeout_feed_WDT(THREAD_CANBUS);
	timeout_thread_step();
	CHECK(wdt_supervisor_check_and_kick(),
			"supervisor should resume kicking once stalled channel recovers before IWDG expiry");
	CHECK(wdt_state == WDT_STATE_NORMAL, "state must return to NORMAL after recovery");
	CHECK(timeout_wdt_get_recovery_deadline_misses() == 1u,
			"recorded miss counter must persist after transient recovery");
}

int main(void) {
	test_init_and_thread_priorities();
	test_normal_and_can_phase_slip();
	test_timeout_thread_kill_switch_and_deadlock();
	test_heavy_imu_preemption_and_saturation();
	test_mcpwm_stall_detection();
	test_canbus_stall_and_timeout_thread_independent();
	test_timestamp_wraparound_and_bounds();
	test_flash_slow_mode_and_sleep_resync();
	test_flash_maintenance_state_machine_and_lock_ordering();
	test_flash_refloat_80_and_256_word_eeprom_bursts();
	test_flash_realistic_firmware_update_and_config_store();
	test_flash_deadlock_backpressure_refuses_and_expires();
	test_flash_already_stale_backpressure_and_expiry();
	test_flash_repeated_slowest_entry_and_dpt_restore();
	test_flash_toctou_recheck_under_lock();
	test_legacy_api_admission_and_bootloader_handoff();
	test_recovery_deadline_miss_recorded_and_recoverable();

	if (g_failures > 0) {
		fprintf(stderr, "FAILED: %d failure(s) (CAN_ENABLE=%d)\n", g_failures, CAN_ENABLE);
		return 1;
	}

	printf("PASS: all watchdog supervisor tests passed (CAN_ENABLE=%d)\n", CAN_ENABLE);
	return 0;
}
