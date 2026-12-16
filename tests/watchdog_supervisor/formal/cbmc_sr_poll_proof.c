/*
 * Focused CBMC proof for unmodified timeout.c's 100,000-iteration
 * IWDG_SR_POLL_LIMIT loop (iwdg_wait_sr_clear / iwdg_configure).
 * Uses a branchless mock_iwdg_access() so CBMC can symbolically check
 * all IWDG_SR_POLL_LIMIT = 100000U iterations cleanly.
 */

#include "test_stubs.h"
#include <assert.h>

#ifdef __CPROVER__
bool nondet_bool(void);
#else
static bool nondet_bool(void) { return false; }
#endif

mock_iwdg_regs_t mock_iwdg_regs;
mock_exti_regs_t mock_exti_regs;
CrashInfo crash_info;

static uint32_t g_halt_count;
static uint32_t g_kicks;
static bool g_post_write_stuck;

mock_iwdg_regs_t *mock_iwdg_access(void) { return &mock_iwdg_regs; }
int palReadPad(int p, int pin) { (void)p; (void)pin; return 1; }
float ADC_VOLTS(int i) { (void)i; return 0.0f; }
systime_t chVTGetSystemTimeX(void) { return 0; }
void chSysLock(void) {}
void chSysUnlock(void) {}
syssts_t chSysGetStatusAndLockX(void) { return 0; }
void chSysRestoreStatusX(syssts_t s) { (void)s; }
void chSysHalt(const char *r) { (void)r; g_halt_count++; }
void chRegSetThreadName(const char *n) { (void)n; }
void chThdSleepMilliseconds(uint32_t ms) { (void)ms; }
systime_t chThdSleepUntilWindowed(systime_t p, systime_t n) { (void)p; return n; }
void *chThdCreateStatic(void *w, size_t sz, tprio_t pr, void (*pf)(void *), void *a) {
	(void)w; (void)sz; (void)pr; (void)pf; (void)a; return NULL;
}

void IWDG_WriteAccessCmd(uint16_t a) { (void)a; }
void IWDG_SetPrescaler(uint8_t p) {
	(void)p;
	if (g_post_write_stuck) {
		mock_iwdg_regs.SR = IWDG_SR_RVU;
	}
}
void IWDG_SetReload(uint16_t r) { (void)r; }
void IWDG_ReloadCounter(void) { g_kicks++; }
void IWDG_Enable(void) {}
void SHUTDOWN_SET_SAMPLING_DISABLED(bool d) { (void)d; }
void mc_interface_release_motor_override(void) {}
void mc_interface_unlock(void) {}
void mc_interface_select_motor_thread(int m) { (void)m; }
void mc_interface_set_brake_current(float c) { (void)c; }
void mc_interface_ignore_input_both(int t) { (void)t; }

#include "../../timeout.c"

int main(void) {
	init_done = true;
	wdt_iwdg_slow = false;
	g_halt_count = 0;
	g_kicks = 0;

	bool pre_stuck = nondet_bool();
	if (pre_stuck) {
		mock_iwdg_regs.SR = IWDG_SR_PVU;
		g_post_write_stuck = false;
	} else {
		mock_iwdg_regs.SR = 0;
		g_post_write_stuck = true;
	}

	bool ok = iwdg_configure(IWDG_Prescaler_256, 4000);
	assert(!ok);
	assert(g_halt_count == 1);
	assert(g_kicks == 1);
	return 0;
}
