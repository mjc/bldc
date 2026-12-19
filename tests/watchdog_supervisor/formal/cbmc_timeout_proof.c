/*
 * CBMC formal verification harnesses for timeout.c (PR #21).
 *
 * Includes ../../timeout.c directly with minimal deterministic/nondet stubs
 * modeled after tests/watchdog_supervisor/test_stubs.h so CBMC checks the
 * unmodified production C implementation across all 32-bit systime_t values,
 * tick wraparound boundaries, channel bounds, ISR preemption ordering, and
 * slow/fast maintenance transitions.
 */

#include "test_stubs.h"
#include <assert.h>
#include <string.h>

#ifdef __CPROVER__
void __CPROVER_assume(bool);
uint8_t nondet_u8(void);
uint16_t nondet_u16(void);
uint32_t nondet_u32(void);
bool nondet_bool(void);
#else
#include <stdlib.h>
static uint8_t nondet_u8(void) { return 0; }
static uint16_t nondet_u16(void) { return 0; }
static uint32_t nondet_u32(void) { return 0; }
static bool nondet_bool(void) { return false; }
#define __CPROVER_assume(x) do { if (!(x)) abort(); } while (0)
#endif

CrashInfo crash_info;
mock_iwdg_regs_t mock_iwdg_regs;
mock_exti_regs_t mock_exti_regs;

static systime_t g_now;
static int g_sys_locked;
static bool g_sampling_disabled;
static bool g_sampling_changed_while_locked;

static uint8_t g_iwdg_prescaler;
static uint16_t g_iwdg_reload;
static uint32_t g_iwdg_kicks;
static uint32_t g_iwdg_kicks_in_sr_poll;
static bool g_in_sr_poll;
static bool g_iwdg_reconfiguring;
static bool g_iwdg_kick_during_reconfig;
static uint32_t g_iwdg_sr_reads;
static uint32_t g_iwdg_sr_clear_after;
static uint32_t g_iwdg_sr_post_write_mask;
static uint32_t g_iwdg_sr_post_write_clear_after;
static uint32_t g_halt_count;

static bool g_inject_isr_on_time_read;
static bool g_inject_isr_before_ret;
static systime_t g_inject_isr_advance;
static uint8_t g_inject_isr_channel;

#include "../../timeout.c"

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
	if (g_inject_isr_on_time_read && g_inject_isr_before_ret) {
		g_inject_isr_on_time_read = false;
		g_now = (systime_t)(g_now + g_inject_isr_advance);
		timeout_feed_WDT(g_inject_isr_channel);
		return g_now;
	}
	systime_t ret = g_now;
	if (g_inject_isr_on_time_read) {
		g_inject_isr_on_time_read = false;
		g_now = (systime_t)(g_now + g_inject_isr_advance);
		timeout_feed_WDT(g_inject_isr_channel);
	}
	return ret;
}

void chSysLock(void) { assert(g_sys_locked == 0); g_sys_locked = 1; }
void chSysUnlock(void) { assert(g_sys_locked == 1); g_sys_locked = 0; }
syssts_t chSysGetStatusAndLockX(void) {
	syssts_t prev = (syssts_t)g_sys_locked;
	g_sys_locked = 1;
	return prev;
}
void chSysRestoreStatusX(syssts_t sts) {
	assert(g_sys_locked == 1);
	g_sys_locked = (int)sts;
}
void chSysHalt(const char *reason) { (void)reason; g_halt_count++; }
void chRegSetThreadName(const char *name) { (void)name; }
void chThdSleepMilliseconds(uint32_t ms) { (void)ms; }
systime_t chThdSleepUntilWindowed(systime_t prev, systime_t next) {
	(void)prev;
	return next;
}
void *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)wsp; (void)size; (void)prio; (void)pf; (void)arg;
	return NULL;
}

void IWDG_WriteAccessCmd(uint16_t access) {
	assert(access == IWDG_WriteAccess_Enable);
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
	if (g_in_sr_poll) {
		g_iwdg_kicks_in_sr_poll++;
	}
	g_iwdg_kicks++;
}

void IWDG_Enable(void) {}

void SHUTDOWN_SET_SAMPLING_DISABLED(bool disabled) {
	if (g_sys_locked != 0) {
		g_sampling_changed_while_locked = true;
	}
	g_sampling_disabled = disabled;
}

void mc_interface_release_motor_override(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int motor) { (void)motor; }
void mc_interface_set_brake_current(float current) { (void)current; }
void mc_interface_ignore_input_both(int time_ms) { (void)time_ms; }

static void init_at(systime_t start_tick) {
	g_now = start_tick;
	g_sys_locked = 0;
	g_sampling_disabled = false;
	g_sampling_changed_while_locked = false;
	mock_iwdg_regs.SR = 0;
	mock_exti_regs.IMR = 0;
	g_iwdg_kicks = 0;
	g_iwdg_kicks_in_sr_poll = 0;
	g_in_sr_poll = false;
	g_iwdg_reconfiguring = false;
	g_iwdg_kick_during_reconfig = false;
	g_iwdg_sr_reads = 0;
	g_iwdg_sr_clear_after = 0;
	g_iwdg_sr_post_write_mask = 0;
	g_iwdg_sr_post_write_clear_after = 0;
	g_halt_count = 0;
	g_inject_isr_on_time_read = false;
	g_inject_isr_before_ret = false;
	g_inject_isr_advance = 0;
	g_inject_isr_channel = THREAD_MCPWM;
	timeout_init();
}

/*
 * Proof 1: Channel bounds & arbitrary 8-bit index safety in timeout_feed_WDT(),
 * plus 32-bit systime_t wraparound across ALL 2^32 starting ticks.
 */
void proof_wraparound_and_bounds(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	/* Arbitrary uint8_t index (0..255): must never access out of bounds. */
	uint8_t idx = nondet_u8();
	timeout_feed_WDT(idx);

	/* Advance across arbitrary step within half-epoch (< 2^31 ticks). */
	uint32_t dt = nondet_u32();
	__CPROVER_assume(dt <= MS2ST(60));
	g_now = (systime_t)(t0 + dt);

	bool all_rec = true;
	bool healthy = wdt_channels_healthy(&all_rec);
	/* Minimum deadline across all channels is WDT_DEADLINE_MCPWM (10 ms). */
	if (dt < WDT_DEADLINE_MCPWM) {
		assert(healthy);
	} else {
		assert(!healthy);
	}
}

/*
 * Proof 2: Lockless read ordering vs ISR preemption across 32-bit wraparound.
 * If an ISR preempts between __atomic_load_n(ts) and chVTGetSystemTimeX(),
 * advancing g_now by isr_dt and writing a newer timestamp, (now - last) must
 * remain monotonic and never wrap backward / underflow into a false healthy.
 */
void proof_isr_preemption_wraparound(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	uint32_t dt = nondet_u32();
	__CPROVER_assume(dt <= MS2ST(50));
	g_now = (systime_t)(t0 + dt);

	uint32_t isr_dt = nondet_u32();
	__CPROVER_assume(isr_dt <= MS2ST(5));
	bool before_ret = nondet_bool();
	g_inject_isr_on_time_read = true;
	g_inject_isr_before_ret = before_ret;
	g_inject_isr_advance = isr_dt;
	g_inject_isr_channel = THREAD_MCPWM;

	bool ok = wdt_supervisor_check_and_kick();
	assert(!g_inject_isr_on_time_read);

	/* When ISR advances g_now before chVTGetSystemTimeX() reads the timer,
	 * channel 0 sees age dt + isr_dt; when ISR fires after the timer read,
	 * channel 0 sees dt and remaining channels see dt + isr_dt. In both cases
	 * unsigned (now - last) is exact and never underflows. */
	uint64_t ch0_age = before_ret ? ((uint64_t)dt + (uint64_t)isr_dt) : (uint64_t)dt;
	uint64_t other_age = (uint64_t)dt + (uint64_t)isr_dt;
	if (ch0_age >= WDT_DEADLINE_MCPWM || other_age >= WDT_DEADLINE_TIMEOUT) {
		assert(!ok);
	} else {
		assert(ok);
	}
}

/*
 * Proof 3: Recovery window wraparound, last == baseline coincidence, and
 * non-renewable burst behavior across all 2^32 start ticks.
 */
void proof_recovery_wraparound_and_baseline(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	/* Enter and exit slow mode after an arbitrary flash pause (up to 60 s). */
	timeout_configure_IWDT_slowest();
	assert(wdt_iwdg_slow);
	assert(g_sampling_disabled);
	assert(!g_sampling_changed_while_locked);
	assert(!g_iwdg_kick_during_reconfig);

	uint32_t flash_dt = nondet_u32();
	__CPROVER_assume(flash_dt <= MS2ST(60000));
	g_now = (systime_t)(t0 + flash_dt);

	timeout_configure_IWDT();
	assert(!wdt_iwdg_slow);
	assert(wdt_recovering);
	assert(!g_sampling_disabled);
	assert(!g_sampling_changed_while_locked);
	assert(!g_iwdg_kick_during_reconfig);

	/* Check post-recovery behavior across arbitrary elapsed time rec_dt. */
	uint32_t rec_dt = nondet_u32();
	__CPROVER_assume(rec_dt <= MS2ST(40));
	g_now = (systime_t)(wdt_recovery_start + rec_dt);

	/* Nondeterministically feed a subset of channels at recovery_start + feed_dt. */
	bool feed_mcpwm = nondet_bool();
	bool feed_timeout = nondet_bool();
	if (feed_mcpwm) {
		/* Note: if feed happens at rec_dt == 0 (same tick as baseline when
		 * flash_dt == 0), last == baseline remains true! */
		timeout_feed_WDT(THREAD_MCPWM);
	}
	if (feed_timeout) {
		wdt_publish(&timeout_thread_timestamp);
	}
#if CAN_ENABLE
	bool feed_can = nondet_bool();
	if (feed_can) {
		timeout_feed_WDT(THREAD_CANBUS);
	}
#endif

	bool all_rec = true;
	bool healthy = wdt_channels_healthy(&all_rec);

	/* Regardless of whether last == baseline coincided on the same tick,
	 * if rec_dt >= WDT_DEADLINE_MCPWM and MCPWM didn't advance past baseline,
	 * healthy MUST be false. More generally, no channel can stay healthy past
	 * its deadline without advancing ts != baseline. */
	if (rec_dt >= WDT_DEADLINE_MCPWM && (!feed_mcpwm || (flash_dt == 0 && rec_dt == 0))) {
		assert(!healthy);
	}
	if (rec_dt >= WDT_DEADLINE_TIMEOUT && (!feed_timeout || (flash_dt == 0 && rec_dt == 0))) {
		assert(!healthy);
	}

	/* Verify supervisor never kicks when !healthy, and clears wdt_recovering iff
	 * healthy && all_rec. */
	uint32_t kicks_before = g_iwdg_kicks;
	bool sup_ok = wdt_supervisor_check_and_kick();
	assert(sup_ok == healthy);
	if (!healthy) {
		assert(g_iwdg_kicks == kicks_before);
	} else {
		assert(g_iwdg_kicks == kicks_before + 1);
		if (all_rec) {
			assert(!wdt_recovering);
		}
	}
}

/*
 * Proof 4: wdt_supervisor_sleep_step() overrun resync across 32-bit wraparound.
 */
void proof_sleep_step_wraparound(void) {
	systime_t prev = nondet_u32();
	uint32_t overrun = nondet_u32();
	/* Bounded physical overrun (< half of 32-bit tick epoch). */
	__CPROVER_assume(overrun <= MS2ST(60000));
	g_now = (systime_t)(prev + overrun);

	systime_t next = wdt_supervisor_sleep_step(prev);
	if (overrun >= WDT_SUPERVISOR_PERIOD) {
		assert(next == (systime_t)(g_now + WDT_SUPERVISOR_PERIOD));
	} else {
		assert(next == (systime_t)(prev + WDT_SUPERVISOR_PERIOD));
	}
	assert((systime_t)(next - g_now) <= WDT_SUPERVISOR_PERIOD);
}

/*
 * Proof 5: timeout_configure_IWDT_slowest() fails closed when stale and
 * preserves caller lock state (both locked and unlocked).
 */
void proof_slow_mode_stale_admission_and_lock_preservation(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	int initial_lock = nondet_bool() ? 1 : 0;
	g_sys_locked = initial_lock;

	uint32_t dt = nondet_u32();
	__CPROVER_assume(dt <= MS2ST(40));
	g_now = (systime_t)(t0 + dt);

	uint32_t kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	assert(g_sys_locked == initial_lock);

	if (dt >= WDT_DEADLINE_MCPWM) {
		assert(g_halt_count == 1);
		assert(!wdt_iwdg_slow);
		assert(g_iwdg_kicks == kicks_before);
	} else {
		assert(g_halt_count == 0);
		assert(wdt_iwdg_slow);
		assert(g_iwdg_kicks == kicks_before + 2);
	}
}

/*
 * Proof 6: IWDG->SR polling termination & no kick inside wait loop.
 * Uses small bounded SR delays (and stuck SR when CBMC_SR_STUCK_LIMIT is set
 * via -DIWDG_SR_POLL_LIMIT=... if desired, or verifies multi-poll clear).
 */
void proof_iwdg_sr_polling(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	uint32_t pre_clear = nondet_u32();
	uint32_t post_clear = nondet_u32();
	__CPROVER_assume(pre_clear <= 3 && post_clear <= 3);

	if (pre_clear > 0) {
		mock_iwdg_regs.SR = IWDG_SR_PVU;
		g_iwdg_sr_clear_after = pre_clear;
	}
	if (post_clear > 0) {
		g_iwdg_sr_post_write_mask = IWDG_SR_RVU;
		g_iwdg_sr_post_write_clear_after = post_clear;
	}

	uint32_t kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	assert(g_halt_count == 0);
	assert(wdt_iwdg_slow);
	assert(!g_iwdg_kick_during_reconfig);
	assert(g_iwdg_kicks == kicks_before + 2);
}

/*
 * Proof 7: Exact 2^32-tick wraparound coincidence where last == baseline
 * (4.97 days at 10 kHz, or 49.7 days at 1 kHz) and chVTTimeElapsedSinceX.
 * Proves:
 *   1. If a channel advances by exactly 2^32 ticks while wdt_recovering is
 *      still true, last == baseline triggers the recovery-start fallback
 *      (now - wdt_recovery_start) cleanly with all_recovered = false (fail-safe,
 *      never falsely treating a stalled channel as recovered).
 *   2. chVTTimeElapsedSinceX(last_update_time) wraps cleanly across 0xFFFFFFFF.
 */
void proof_full_epoch_wraparound_coincidence(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	timeout_configure_IWDT_slowest();
	timeout_configure_IWDT();
	assert(wdt_recovering);

	/* Advance by a small recovery delta, and test a coincident timestamp equal
	 * to baseline (either same tick or exact 2^32 wraparound). */
	uint32_t rec_dt = nondet_u32();
	__CPROVER_assume(rec_dt <= MS2ST(30));
	g_now = (systime_t)(wdt_recovery_start + rec_dt);

	/* Force exact coincidence feed_timestamp[THREAD_MCPWM] == wdt_recovery_baseline[0]. */
	feed_timestamp[THREAD_MCPWM] = wdt_recovery_baseline[0];
	wdt_publish(&timeout_thread_timestamp);
#if CAN_ENABLE
	timeout_feed_WDT(THREAD_CANBUS);
#endif

	bool all_rec = true;
	bool healthy = wdt_channels_healthy(&all_rec);
	if (rec_dt >= WDT_DEADLINE_MCPWM) {
		assert(!healthy);
	} else {
		assert(healthy);
		assert(!all_rec);
	}

	/* Verify chVTTimeElapsedSinceX wraparound for timeout_reset() / timeout_thread. */
	systime_t upd = nondet_u32();
	uint32_t elapsed = nondet_u32();
	__CPROVER_assume(elapsed <= MS2ST(60000));
	g_now = upd;
	timeout_reset();
	g_now = (systime_t)(upd + elapsed);
	assert(chVTTimeElapsedSinceX(last_update_time) == (systime_t)elapsed);
}

/*
 * Proof 8 (run via --function proof_sr_stuck --unwindset iwdg_wait_sr_clear.0:100001):
 * Verifies exact IWDG_SR_POLL_LIMIT (100000U) termination when SR stays stuck
 * (either pre-write or post-write), with exactly 1 pre-loop reload and 0
 * reloads inside the polling loop.
 */
void proof_sr_stuck(void) {
	systime_t t0 = nondet_u32();
	init_at(t0);

	bool post_write_stuck = nondet_bool();
	if (!post_write_stuck) {
		mock_iwdg_regs.SR = IWDG_SR_PVU;
	} else {
		g_iwdg_sr_post_write_mask = IWDG_SR_RVU;
		g_iwdg_sr_post_write_clear_after = 0;
	}

	uint32_t kicks_before = g_iwdg_kicks;
	timeout_configure_IWDT_slowest();
	assert(g_halt_count == 1);
	assert(!wdt_iwdg_slow);
	assert(g_iwdg_kicks == kicks_before + 1);
	assert(g_iwdg_sr_reads == IWDG_SR_POLL_LIMIT + (post_write_stuck ? 1U : 0U));
}

int main(void) {
	proof_wraparound_and_bounds();
	proof_isr_preemption_wraparound();
	proof_recovery_wraparound_and_baseline();
	proof_sleep_step_wraparound();
	proof_slow_mode_stale_admission_and_lock_preservation();
	proof_iwdg_sr_polling();
	proof_full_epoch_wraparound_coincidence();
	return 0;
}
