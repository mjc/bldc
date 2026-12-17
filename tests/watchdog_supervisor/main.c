#include "test_stubs.h"

#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		exit(1); \
	} \
} while (0)

typedef struct {
	void (*fn)(void *);
	tprio_t prio;
	size_t stack_size;
} created_thd_t;

CrashInfo crash_info;
mock_iwdg_regs_t mock_iwdg_regs;
mock_exti_regs_t mock_exti_regs;

static systime_t g_now;
static int g_sys_locked;
static bool g_sampling_disabled;
static bool g_sampling_changed_while_locked;
static uint32_t g_sleep_ms_calls;
static uint32_t g_last_sleep_ms;
static systime_t g_last_win_prev;
static systime_t g_last_win_next;
static uint32_t g_win_sleep_calls;

static uint8_t g_iwdg_prescaler;
static uint16_t g_iwdg_reload;
static uint32_t g_iwdg_kicks;
static uint32_t g_iwdg_enables;
static uint32_t g_iwdg_sr_reads;
static uint32_t g_iwdg_sr_clear_after;
static uint32_t g_iwdg_sr_post_write_mask;
static uint32_t g_iwdg_sr_post_write_clear_after;
static bool g_iwdg_reconfiguring;
static bool g_iwdg_kick_during_reconfig;

static uint32_t g_halt_count;
static const char *g_last_halt_reason;
static created_thd_t g_threads[4];
static size_t g_num_threads;

static uint32_t g_brake_calls;
static uint32_t g_ignore_calls;
static bool g_check_publish_ordering;
static systime_t g_expected_unpublished_ts;
static uint32_t g_ordering_checks;
static bool g_step_timeout_via_jmp;
static jmp_buf g_timeout_jmp;

static bool g_inject_isr_on_time_read;
static systime_t g_inject_isr_advance;
static uint8_t g_inject_isr_channel;

#include "../../timeout.c"

static void reset_env(systime_t start_tick) {
	memset((void *)&crash_info, 0, sizeof(crash_info));
	mock_iwdg_regs.SR = 0;
	mock_exti_regs.IMR = 0;

	g_now = start_tick;
	g_sys_locked = 0;
	g_sampling_disabled = false;
	g_sampling_changed_while_locked = false;
	g_sleep_ms_calls = 0;
	g_last_sleep_ms = 0;
	g_last_win_prev = 0;
	g_last_win_next = 0;
	g_win_sleep_calls = 0;

	g_iwdg_prescaler = 0xff;
	g_iwdg_reload = 0xffff;
	g_iwdg_kicks = 0;
	g_iwdg_enables = 0;
	g_iwdg_sr_reads = 0;
	g_iwdg_sr_clear_after = 0;
	g_iwdg_sr_post_write_mask = 0;
	g_iwdg_sr_post_write_clear_after = 0;
	g_iwdg_reconfiguring = false;
	g_iwdg_kick_during_reconfig = false;

	g_halt_count = 0;
	g_last_halt_reason = NULL;
	memset(g_threads, 0, sizeof(g_threads));
	g_num_threads = 0;

	g_brake_calls = 0;
	g_ignore_calls = 0;
	g_check_publish_ordering = false;
	g_expected_unpublished_ts = 0;
	g_ordering_checks = 0;
	g_step_timeout_via_jmp = false;
	g_inject_isr_on_time_read = false;
	g_inject_isr_advance = 0;
	g_inject_isr_channel = THREAD_MCPWM;

	init_done = false;
	wdt_iwdg_slow = false;
	wdt_recovering = false;
	wdt_recovery_start = 0;
	memset(wdt_recovery_baseline, 0, sizeof(wdt_recovery_baseline));
	kill_sw_ext_set = false;
}

mock_iwdg_regs_t *mock_iwdg_access(void) {
	g_iwdg_sr_reads++;
	if (g_iwdg_sr_clear_after > 0) {
		g_iwdg_sr_clear_after--;
		if (g_iwdg_sr_clear_after == 0) {
			mock_iwdg_regs.SR = 0;
			g_iwdg_reconfiguring = false;
		}
	}
	return &mock_iwdg_regs;
}

int palReadPad(int port, int pin) { (void)port; (void)pin; return 1; }
float ADC_VOLTS(int ind) { (void)ind; return 0.0f; }

systime_t chVTGetSystemTimeX(void) {
	systime_t ret = g_now;
	if (g_inject_isr_on_time_read) {
		g_inject_isr_on_time_read = false;
		g_now += g_inject_isr_advance;
		timeout_feed_WDT(g_inject_isr_channel);
	}
	return ret;
}

void chSysLock(void) { CHECK(g_sys_locked == 0); g_sys_locked = 1; }
void chSysUnlock(void) {
	CHECK(g_sys_locked == 1);
	g_sys_locked = 0;
	if (g_check_publish_ordering && (mock_exti_regs.IMR & EXTI_Line16) != 0) {
		CHECK(timeout_thread_timestamp == g_expected_unpublished_ts);
		g_ordering_checks++;
	}
}
syssts_t chSysGetStatusAndLockX(void) {
	syssts_t prev = (syssts_t)g_sys_locked;
	g_sys_locked = 1;
	return prev;
}
void chSysRestoreStatusX(syssts_t sts) {
	CHECK(g_sys_locked == 1);
	g_sys_locked = (int)sts;
}
void chSysHalt(const char *reason) { g_halt_count++; g_last_halt_reason = reason; }
void chRegSetThreadName(const char *name) { (void)name; }

void chThdSleepMilliseconds(uint32_t ms) {
	g_sleep_ms_calls++;
	g_last_sleep_ms = ms;
	if (g_step_timeout_via_jmp) {
		g_step_timeout_via_jmp = false;
		longjmp(g_timeout_jmp, 1);
	}
}

systime_t chThdSleepUntilWindowed(systime_t prev, systime_t next) {
	g_win_sleep_calls++;
	g_last_win_prev = prev;
	g_last_win_next = next;
	if ((systime_t)(g_now - prev) < (systime_t)(next - prev)) {
		g_now = next;
	}
	return next;
}

void *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)wsp; (void)arg;
	CHECK(g_num_threads < 4);
	g_threads[g_num_threads++] = (created_thd_t){ .fn = pf, .prio = prio, .stack_size = size };
	return &g_threads[g_num_threads - 1];
}

void IWDG_WriteAccessCmd(uint16_t access) {
	CHECK(access == IWDG_WriteAccess_Enable);
	g_iwdg_reconfiguring = true;
}

void IWDG_SetPrescaler(uint8_t prescaler) {
	g_iwdg_prescaler = prescaler;
	if (g_iwdg_sr_post_write_mask != 0) {
		mock_iwdg_regs.SR = g_iwdg_sr_post_write_mask;
		g_iwdg_sr_clear_after = g_iwdg_sr_post_write_clear_after;
	}
	if (mock_iwdg_regs.SR == 0) {
		g_iwdg_reconfiguring = false;
	}
}

void IWDG_SetReload(uint16_t reload) { g_iwdg_reload = reload; }

void IWDG_ReloadCounter(void) {
	if (g_iwdg_reconfiguring) {
		g_iwdg_kick_during_reconfig = true;
	}
	g_iwdg_kicks++;
}

void IWDG_Enable(void) { g_iwdg_enables++; }

void SHUTDOWN_SET_SAMPLING_DISABLED(bool disabled) {
	if (g_sys_locked != 0) {
		g_sampling_changed_while_locked = true;
	}
	g_sampling_disabled = disabled;
}

void mc_interface_release_motor_override(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int motor) { (void)motor; }
void mc_interface_set_brake_current(float current) {
	(void)current;
	if (g_check_publish_ordering) {
		CHECK(timeout_thread_timestamp == g_expected_unpublished_ts);
		g_ordering_checks++;
	}
	g_brake_calls++;
}
void mc_interface_ignore_input_both(int time_ms) {
	(void)time_ms;
	if (g_check_publish_ordering) {
		CHECK(timeout_thread_timestamp == g_expected_unpublished_ts);
		g_ordering_checks++;
	}
	g_ignore_calls++;
}

static void run_one_timeout_iteration(void) {
	g_step_timeout_via_jmp = true;
	if (setjmp(g_timeout_jmp) == 0) {
		timeout_thread(NULL);
		CHECK(false);
	}
	CHECK(g_last_sleep_ms == 10);
}

static void feed_all_channels(void) {
	timeout_feed_WDT(THREAD_MCPWM);
#if CAN_ENABLE
	timeout_feed_WDT(THREAD_CANBUS);
#endif
	wdt_publish(&timeout_thread_timestamp);
}

static void test_init_and_priorities(void) {
	reset_env(MS2ST(100));

	// Pre-init configuration calls must be no-ops.
	timeout_configure_IWDT_slowest();
	timeout_configure_IWDT();
	CHECK(g_iwdg_kicks == 0);
	CHECK(!g_sampling_disabled);

	timeout_init();
	CHECK(g_iwdg_prescaler == IWDG_Prescaler_4);
	CHECK(g_iwdg_reload == 140);
	CHECK(g_iwdg_kicks == 1);
	CHECK(g_iwdg_enables == 1);
	CHECK(g_sleep_ms_calls == 0);
	CHECK(g_num_threads == 2);
	CHECK(g_threads[0].fn == wdt_supervisor_thread);
	CHECK(g_threads[0].prio == WDT_SUPERVISOR_PRIO);
	CHECK(g_threads[0].stack_size == sizeof(wdt_supervisor_thread_wa));
	CHECK(g_threads[1].fn == timeout_thread);
	CHECK(g_threads[1].prio == NORMALPRIO);
	CHECK(wdt_supervisor_check_and_kick());
}

static void test_can_phase_slip_and_gating(void) {
	reset_env(0);
	timeout_init();

	// Run 500 ms with 1 ms supervisor, 1 ms MCPWM, 10 ms timeout_thread, and
	// 11 ms CAN arrivals (which phase-slipped across master's 10 ms clear window).
	for (uint32_t ms = 1; ms <= 500; ms++) {
		g_now = MS2ST(ms);
		timeout_feed_WDT(THREAD_MCPWM);
		if (ms % 10 == 0) {
			run_one_timeout_iteration();
		}
#if CAN_ENABLE
		if (ms % 11 == 0) {
			timeout_feed_WDT(THREAD_CANBUS);
		}
#endif
		CHECK(wdt_supervisor_check_and_kick());
	}
}

static void test_independent_channel_stalls_and_recovery(void) {
	// MCPWM deadline boundary (10 ms)
	reset_env(MS2ST(10));
	timeout_init();
	g_now += WDT_DEADLINE_MCPWM - 1;
	CHECK(wdt_supervisor_check_and_kick());
	g_now += 1;
	CHECK(!wdt_supervisor_check_and_kick());
	timeout_feed_WDT(THREAD_MCPWM);
	CHECK(wdt_supervisor_check_and_kick());

	// timeout_thread deadline boundary (20 ms)
	reset_env(MS2ST(10));
	timeout_init();
	for (uint32_t ms = 1; ms < 20; ms++) {
		g_now += MS2ST(1);
		timeout_feed_WDT(THREAD_MCPWM);
#if CAN_ENABLE
		timeout_feed_WDT(THREAD_CANBUS);
#endif
		CHECK(wdt_supervisor_check_and_kick());
	}
	g_now += MS2ST(1);
	timeout_feed_WDT(THREAD_MCPWM);
#if CAN_ENABLE
	timeout_feed_WDT(THREAD_CANBUS);
#endif
	CHECK(!wdt_supervisor_check_and_kick());
	run_one_timeout_iteration();
	CHECK(wdt_supervisor_check_and_kick());

#if CAN_ENABLE
	// CANBUS deadline boundary (25 ms)
	reset_env(MS2ST(10));
	timeout_init();
	for (uint32_t ms = 1; ms < 25; ms++) {
		g_now += MS2ST(1);
		timeout_feed_WDT(THREAD_MCPWM);
		wdt_publish(&timeout_thread_timestamp);
		CHECK(wdt_supervisor_check_and_kick());
	}
	g_now += MS2ST(1);
	timeout_feed_WDT(THREAD_MCPWM);
	wdt_publish(&timeout_thread_timestamp);
	CHECK(!wdt_supervisor_check_and_kick());
	timeout_feed_WDT(THREAD_CANBUS);
	CHECK(wdt_supervisor_check_and_kick());
#endif
}

static void test_timeout_thread_completion_ordering(void) {
	reset_env(MS2ST(50));
	timeout_init();
	timeout_configure(10, 5.0f, KILL_SW_MODE_DISABLED);
	timeout_reset();

	g_now += MS2ST(15);
	mock_exti_regs.IMR = 0;
	systime_t before = timeout_thread_timestamp;
	g_check_publish_ordering = true;
	g_expected_unpublished_ts = before;
	g_ordering_checks = 0;
	run_one_timeout_iteration();
	g_check_publish_ordering = false;
	CHECK(timeout_has_timeout());
	CHECK(g_brake_calls == 2);
	CHECK((mock_exti_regs.IMR & EXTI_Line16) != 0);
	// 2 brake calls + 1 PVD unlock must all observe the pre-iteration timestamp.
	CHECK(g_ordering_checks == 3);
	CHECK(timeout_thread_timestamp == g_now && timeout_thread_timestamp != before);

	// Clear timeout state first so the kill-switch check proves has_timeout stays false.
	timeout_reset();
	g_now += MS2ST(5);
	run_one_timeout_iteration();
	CHECK(!timeout_has_timeout());

	// Kill switch triggers ignore_input_both without setting has_timeout, and
	// publishes timeout_thread_timestamp only after braking, ignore_input_both, and PVD re-arm.
	timeout_set_kill_sw_ext(true);
	g_now += MS2ST(5);
	mock_exti_regs.IMR = 0;
	before = timeout_thread_timestamp;
	g_check_publish_ordering = true;
	g_expected_unpublished_ts = before;
	g_ordering_checks = 0;
	run_one_timeout_iteration();
	g_check_publish_ordering = false;
	CHECK(!timeout_has_timeout());
	CHECK(timeout_kill_sw_active());
	CHECK(g_ignore_calls == 1);
	// 2 brake calls + 1 ignore_input_both + 1 PVD unlock before publication.
	CHECK(g_ordering_checks == 4);
	CHECK(timeout_thread_timestamp == g_now && timeout_thread_timestamp != before);
}

static void test_wraparound_bounds_and_isr_preemption(void) {
	reset_env(0xFFFFFFF0u);
	timeout_init();

	// Out-of-bounds index must be ignored safely.
	timeout_feed_WDT(MAX_THREADS_MONITOR);
	timeout_feed_WDT(255);

	// Wrap across 0xFFFFFFFF -> 0x00000000 without false expiry.
	for (uint32_t i = 0; i < 40; i++) {
		g_now += MS2ST(1);
		feed_all_channels();
		CHECK(wdt_supervisor_check_and_kick());
	}

	// ISR preempting between timestamp load and chVTGetSystemTimeX must not underflow.
	// Returning the pre-ISR tick while the injected ISR advances g_now and feeds
	// also catches any regression that reads now before loading last.
	reset_env(MS2ST(5));
	timeout_init();
	g_now += MS2ST(5);
	g_inject_isr_on_time_read = true;
	g_inject_isr_advance = MS2ST(2);
	g_inject_isr_channel = THREAD_MCPWM;
	CHECK(wdt_supervisor_check_and_kick());
	CHECK(!g_inject_isr_on_time_read);
}

static void test_sleep_overrun_resync(void) {
	reset_env(MS2ST(100));
	systime_t prev = g_now;

	// Normal step sleeps to prev + 1 ms.
	prev = wdt_supervisor_sleep_step(prev);
	CHECK(g_last_win_prev == MS2ST(100));
	CHECK(g_last_win_next == MS2ST(101));
	CHECK(prev == MS2ST(101));

	// 50 ms overrun resyncs prev to now instead of spinning 50 catch-up steps.
	g_now = MS2ST(151);
	prev = wdt_supervisor_sleep_step(prev);
	CHECK(g_last_win_prev == MS2ST(151));
	CHECK(g_last_win_next == MS2ST(152));
	CHECK(prev == MS2ST(152));
}

static void test_slow_mode_idempotence_and_locking(void) {
	reset_env(MS2ST(10));
	timeout_init();
	uint32_t kicks_before = g_iwdg_kicks;

	// Unmatched restore is a no-op.
	timeout_configure_IWDT();
	CHECK(g_iwdg_kicks == kicks_before);
	CHECK(!wdt_recovering);

	// Unlocked caller entering and leaving slow mode, exercising multi-poll
	// post-write PVU/RVU clearing with zero kicks during register reconfig.
	g_iwdg_sr_post_write_mask = IWDG_SR_PVU | IWDG_SR_RVU;
	g_iwdg_sr_post_write_clear_after = 3;
	kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	CHECK(wdt_iwdg_slow);
	CHECK(g_iwdg_prescaler == IWDG_Prescaler_256);
	CHECK(g_iwdg_reload == 4000);
	CHECK(g_iwdg_kicks == kicks_before + 2);
	CHECK(g_sampling_disabled);
	CHECK(!g_sampling_changed_while_locked);
	CHECK(!g_iwdg_kick_during_reconfig);
	CHECK(g_sys_locked == 0);

	// Repeated slowest() is idempotent and does not reload again.
	uint32_t kicks_after_slow = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	CHECK(g_iwdg_kicks == kicks_after_slow);

	// Unlocked restore clears sampling outside the inner critical section.
	kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT();
	CHECK(!wdt_iwdg_slow);
	CHECK(g_iwdg_prescaler == IWDG_Prescaler_4);
	CHECK(g_iwdg_reload == 140);
	CHECK(g_iwdg_kicks == kicks_before + 2);
	CHECK(!g_sampling_disabled);
	CHECK(!g_sampling_changed_while_locked);
	CHECK(!g_iwdg_kick_during_reconfig);
	CHECK(g_sys_locked == 0);
	CHECK(wdt_recovering);

	// Already-locked caller (conf_general/flash_helper pattern) preserves lock state.
	g_sys_locked = 1;
	timeout_configure_IWDT_slowest();
	CHECK(g_sys_locked == 1);
	CHECK(wdt_iwdg_slow);
	timeout_configure_IWDT();
	CHECK(g_sys_locked == 1);
	g_sys_locked = 0;
	CHECK(!wdt_iwdg_slow);
	CHECK(g_iwdg_prescaler == IWDG_Prescaler_4);
	CHECK(g_iwdg_reload == 140);
	CHECK(!g_sampling_disabled);
	CHECK(!g_iwdg_kick_during_reconfig);
	CHECK(wdt_recovering);
}

static void test_burst_recovery_and_unpaired_diagnostic(void) {
	// 1. Long flash blackout (450 ms) followed by restore: channels get one normal window.
	reset_env(MS2ST(100));
	timeout_init();
	timeout_configure_IWDT_slowest();
	g_now += MS2ST(450);
	timeout_configure_IWDT();
	CHECK(wdt_recovering);

	// Partial recovery: MCPWM and CAN check in while timeout_thread stays stalled.
	// Consecutive writes while within timeout_thread's 20 ms recovery grace must
	// share the original recovery start without renewing it.
	systime_t orig_recovery_start = wdt_recovery_start;
	for (uint32_t ms = 1; ms < 20; ms++) {
		g_now = orig_recovery_start + MS2ST(ms);
		timeout_feed_WDT(THREAD_MCPWM);
#if CAN_ENABLE
		timeout_feed_WDT(THREAD_CANBUS);
#endif
		timeout_configure_IWDT_slowest();
		timeout_configure_IWDT();
		CHECK(wdt_recovery_start == orig_recovery_start);
		CHECK(g_halt_count == 0);
		CHECK(wdt_supervisor_check_and_kick());
	}

	// Once timeout_thread passes its 20 ms grace without checking in, both
	// supervisor kicks and any further slow-mode attempts must fail closed with
	// zero additional hardware reloads.
	g_now = orig_recovery_start + WDT_DEADLINE_TIMEOUT;
	timeout_feed_WDT(THREAD_MCPWM);
#if CAN_ENABLE
	timeout_feed_WDT(THREAD_CANBUS);
#endif
	uint32_t kicks_at_expiry = g_iwdg_kicks;
	CHECK(!wdt_supervisor_check_and_kick());
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 1);
	CHECK(g_last_halt_reason != NULL);
	CHECK(!wdt_iwdg_slow);
	CHECK(g_iwdg_kicks == kicks_at_expiry);
	CHECK(wdt_recovering);

	// Genuine progress completes recovery and allows subsequent writes with a fresh window.
	g_halt_count = 0;
	run_one_timeout_iteration();
	CHECK(wdt_supervisor_check_and_kick());
	CHECK(!wdt_recovering);

	// All channels progressing between two writes (before a supervisor tick runs)
	// also clears recovery so the second write gets its own fresh window.
	timeout_configure_IWDT_slowest();
	g_now += MS2ST(50);
	timeout_configure_IWDT();
	CHECK(wdt_recovering);
	systime_t first_recovery = wdt_recovery_start;
	g_now += MS2ST(5);
	feed_all_channels();
	timeout_configure_IWDT_slowest();
	CHECK(!wdt_recovering);
	g_now += MS2ST(50);
	timeout_configure_IWDT();
	CHECK(wdt_recovering);
	CHECK(wdt_recovery_start != first_recovery);

	// 2. Unpaired slow-mode diagnostic (master doublepulse pattern): healthy channels
	// continue getting freshness-gated reloads, while a stalled channel stops reloads.
	g_now += MS2ST(2);
	feed_all_channels();
	timeout_configure_IWDT_slowest();
	CHECK(wdt_iwdg_slow);
	for (uint32_t ms = 1; ms <= 30; ms++) {
		g_now += MS2ST(1);
		feed_all_channels();
		CHECK(wdt_supervisor_check_and_kick());
	}
	g_now += WDT_DEADLINE_MCPWM;
	CHECK(!wdt_supervisor_check_and_kick());
}

static void test_iwdg_sr_stuck_halt(void) {
	// Stuck PVU/RVU before register write halts cleanly without kicking in the loop.
	reset_env(MS2ST(10));
	timeout_init();
	mock_iwdg_regs.SR = IWDG_SR_PVU;
	uint32_t kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 1);
	CHECK(g_last_halt_reason != NULL);
	CHECK(g_iwdg_kicks == kicks_before + 1);
	CHECK(g_iwdg_sr_reads == IWDG_SR_POLL_LIMIT);
	CHECK(!wdt_iwdg_slow);

	// Stuck RVU after register write also halts cleanly.
	reset_env(MS2ST(10));
	timeout_init();
	g_iwdg_sr_post_write_mask = IWDG_SR_RVU;
	g_iwdg_sr_post_write_clear_after = 0;
	kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	CHECK(g_halt_count == 1);
	CHECK(g_iwdg_kicks == kicks_before + 1);
	CHECK(!wdt_iwdg_slow);
}

int main(void) {
	test_init_and_priorities();
	test_can_phase_slip_and_gating();
	test_independent_channel_stalls_and_recovery();
	test_timeout_thread_completion_ordering();
	test_wraparound_bounds_and_isr_preemption();
	test_sleep_overrun_resync();
	test_slow_mode_idempotence_and_locking();
	test_burst_recovery_and_unpaired_diagnostic();
	test_iwdg_sr_stuck_halt();

	printf("watchdog_supervisor (CAN_ENABLE=%d): all tests passed\n", CAN_ENABLE);
	return 0;
}
