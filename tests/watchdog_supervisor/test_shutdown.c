/*
 * Host regression test verifying real hwconf/shutdown.c + timeout.c behavior:
 *  - do_shutdown(true) does NOT power off or disable gates while
 *    timeout_wdt_diagnostic_enter() / maintenance has shutdown sampling disabled.
 *  - Once diagnostic/maintenance exits cleanly, do_shutdown(true) samples
 *    HW_SAMPLE_SHUTDOWN() and proceeds only on a real positive sample.
 *  - SHUTDOWN_SET_SAMPLING_DISABLED() is never invoked under utils_sys_lock_cnt().
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "shutdown_stubs/hw.h"
#include "test_stubs.h"

#undef SHUTDOWN_SET_SAMPLING_DISABLED
#include "../../hwconf/shutdown.h"

mock_iwdg_regs_t mock_iwdg_regs;
mock_exti_regs_t mock_exti_regs;
CrashInfo crash_info;

static systime_t g_sys_ticks = 1000u;
static int g_sys_lock_cnt = 0;
static uint32_t g_mtx_calls_under_sys_lock = 0;
static uint32_t g_sample_hw_calls = 0;
static bool g_sample_hw_result = true;
static uint32_t g_disable_gate_calls = 0;
static uint32_t g_hold_off_calls = 0;
static app_configuration g_app_conf = {
	.shutdown_mode = SHUTDOWN_MODE_ALWAYS_OFF,
};

mock_iwdg_regs_t *mock_iwdg_access(void) { return &mock_iwdg_regs; }
systime_t chVTGetSystemTimeX(void) { return g_sys_ticks; }
void chSysLock(void) {}
void chSysUnlock(void) {}
void chMtxObjectInit(mutex_t *mp) { mp->locked = 0; }
void chMtxLock(mutex_t *mp) {
	if (g_sys_lock_cnt > 0) {
		g_mtx_calls_under_sys_lock++;
	}
	assert(mp->locked == 0);
	mp->locked = 1;
}
void chMtxUnlock(mutex_t *mp) {
	assert(mp->locked == 1);
	mp->locked = 0;
}
void utils_sys_lock_cnt(void) { g_sys_lock_cnt++; }
void utils_sys_unlock_cnt(void) { g_sys_lock_cnt--; }
void chSysHalt(const char *reason) { (void)reason; abort(); }
void chRegSetThreadName(const char *name) { (void)name; }
void chThdSleepMilliseconds(uint32_t ms) { g_sys_ticks += MS2ST(ms); }
systime_t chThdSleepUntilWindowed(systime_t prev, systime_t next) { (void)prev; return next; }
void *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)size; (void)prio; (void)pf; (void)arg; return wsp;
}
void IWDG_WriteAccessCmd(uint16_t access) { (void)access; }
void IWDG_SetPrescaler(uint8_t prescaler) { (void)prescaler; }
void IWDG_SetReload(uint16_t reload) { (void)reload; }
void IWDG_ReloadCounter(void) {}
void IWDG_Enable(void) {}
int palReadPad(int port, int pin) { (void)port; (void)pin; return 0; }
float ADC_VOLTS(int ind) { (void)ind; return 0.0f; }
void mc_interface_release_motor_override(void) {}
void mc_interface_release_motor_override_both(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int motor) { (void)motor; }
int mc_interface_get_motor_thread(void) { return 1; }
mc_state mc_interface_get_state(void) { return MC_STATE_OFF; }
void mc_interface_set_brake_current(float current) { (void)current; }
void mc_interface_ignore_input_both(int time_ms) { (void)time_ms; }
bool mc_interface_wait_for_motor_release_both(float timeout) { (void)timeout; return true; }
uint64_t mc_interface_get_odometer(void) { return 0; }
bool conf_general_store_backup_data(void) { return true; }
const app_configuration *app_get_configuration(void) { return &g_app_conf; }

bool test_hw_sample_shutdown(void) {
	g_sample_hw_calls++;
	return g_sample_hw_result;
}

void test_hw_disable_gate(void) {
	g_disable_gate_calls++;
}

void test_hw_shutdown_hold_off(void) {
	g_hold_off_calls++;
}

#include "../../timeout.c"
#include "../../hwconf/shutdown.c"

int main(void) {
	shutdown_init();
	timeout_init();

	/* 1. Diagnostic window disables shutdown sampling: do_shutdown(true) must
	 * abort rather than treating the unavailable sample as confirmation. */
	assert(timeout_wdt_diagnostic_enter());
	assert(!do_shutdown(true));
	assert(g_sample_hw_calls == 0u);
	assert(g_disable_gate_calls == 0u);
	assert(g_hold_off_calls == 0u);

	timeout_wdt_diagnostic_exit();
	assert(g_mtx_calls_under_sys_lock == 0u);

	/* 2. Once sampling resumes, do_shutdown(true) takes a sample first: if
	 * HW_SAMPLE_SHUTDOWN() is false (button still active), gates remain on. */
	g_sample_hw_result = false;
	assert(!do_shutdown(true));
	assert(g_sample_hw_calls == 1u);
	assert(g_disable_gate_calls == 0u);
	assert(g_hold_off_calls == 0u);

	/* 3. A positive sample confirms shutdown. */
	g_sample_hw_result = true;
	assert(do_shutdown(true));
	assert(g_sample_hw_calls == 2u);
	assert(g_disable_gate_calls == 1u);
	assert(g_hold_off_calls == 1u);

	printf("PASS: shutdown/watchdog resample guard test passed\n");
	return 0;
}
