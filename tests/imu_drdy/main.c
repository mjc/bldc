#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "drdy.h"
#include "irq_handlers.h"
#include "isr_vector_table.h"
#include "hw.h"
#include "main.h"
#include "test_hw.h"

void EXTI9_5_IRQHandler(void);
void EXTI15_10_IRQHandler(void);
void PVD_IRQHandler(void);

static void pvd_preempt_clear_line16(void) {
	test_exti.IMR &= ~EXTI_Line16;
}

static void syscfg_port_a_glitch_latch_pin9(void) {
	if (test_exti.RTSR & EXTI_Line9) {
		test_exti.PR |= EXTI_Line9;
	}
}

static void fire_drdy_on_pin6_at_1234(binary_semaphore_t *bsp, systime_t timeout) {
	(void)bsp;
	(void)timeout;
	test_tim5.CNT = 1234U;
	test_exti_raise_edge(EXTI_Line6);
	EXTI9_5_IRQHandler();
}

static void fire_drdy_on_pin6_at_5678(void) {
	test_tim5.CNT = 5678U;
	test_exti_raise_edge(EXTI_Line6);
	EXTI9_5_IRQHandler();
}

static void fire_drdy_on_pin6_at_9500(void) {
	test_tim5.CNT = 9500U;
	test_exti_raise_edge(EXTI_Line6);
	EXTI9_5_IRQHandler();
}

static void timeout_noop_wait(binary_semaphore_t *bsp, systime_t timeout) {
	(void)bsp;
	(void)timeout;
}

static void test_exti_imr_lock_safety(void) {
	test_hw_reset();
	irq_handlers_init();
	assert((test_exti.IMR & EXTI_Line16) == EXTI_Line16);
	test_exti_init_calls = 0;
	test_exti_init_unlocked = 0;

	/* Keep unrelated IMR bits and verify unlocked EXTI_Init is never used by drdy. */
	test_exti.IMR |= HW_ENC_EXTI_LINE | EXTI_Line16;
	test_on_exti_init_mid_rmw = pvd_preempt_clear_line16;

	drdy_t d;
	drdy_bind(&d, GPIOC, 9);
	drdy_init(&d);

	/* Slow pad/RCC setup must remain outside chSysLock() for FOC ISR latency. */
	assert(test_pal_calls == 1);
	assert(test_pal_while_locked == 0);
	assert(test_rcc_calls == 1);
	assert(test_rcc_while_locked == 0);
	assert(test_exti_init_unlocked == 0);
	assert(!test_exti_clear_while_unlocked);
	assert((test_exti.IMR & (EXTI_Line9 | HW_ENC_EXTI_LINE | EXTI_Line16)) ==
	       (EXTI_Line9 | HW_ENC_EXTI_LINE | EXTI_Line16));

	drdy_deinit(&d);
	assert(test_exti_init_unlocked == 0);
	assert(!test_exti_clear_while_unlocked);
	assert((test_exti.IMR & (EXTI_Line9 | HW_ENC_EXTI_LINE | EXTI_Line16)) ==
	       (HW_ENC_EXTI_LINE | EXTI_Line16));
}

static void test_init_clears_spurious_pr_and_avoids_port_a_glitch(void) {
	test_hw_reset();

	/* Simulate prior Port B config, active RTSR, and a latched pending bit before drdy_init. */
	test_syscfg.EXTICR[9 >> 2] = 1U << (4U * (9U & 3U));
	test_exti.RTSR = EXTI_Line9;
	test_exti.PR = EXTI_Line9;
	test_on_syscfg_port_a_glitch = syscfg_port_a_glitch_latch_pin9;

	drdy_t d;
	drdy_bind(&d, GPIOC, 9);
	drdy_init(&d);

	/* Verify PR was cleared and DSB executed while IMR was still masked and RTSR/EXTICR were set. */
	assert(test_dsb_count >= 1);
	assert(!test_pr_needs_dsb);
	assert(test_lock_at_dsb > 0);
	assert((test_imr_at_dsb & EXTI_Line9) == 0);
	assert((test_rtsr_at_dsb & EXTI_Line9) == EXTI_Line9);
	assert((test_pr_at_dsb & EXTI_Line9) == 0);
	assert(((test_exticr_at_dsb[9 >> 2] >> (4U * (9U & 3U))) & 0xFU) == 2U);
	assert((test_exti.PR & EXTI_Line9) == 0);
	assert((test_exti.IMR & EXTI_Line9) == EXTI_Line9);

	/* Dispatching right after init must not fire a spurious edge. */
	EXTI9_5_IRQHandler();
	assert(drdy_interrupt_count(&d) == 0);
	uint32_t ts = 0;
	assert(!drdy_wait(&d, TIME_IMMEDIATE, &ts));

	drdy_deinit(&d);
}

static void test_slot_dedup_and_reinit_cycles(void) {
	test_hw_reset();

	drdy_t d1, d2, d3;
	drdy_bind(&d1, GPIOB, 6);
	drdy_bind(&d2, GPIOC, 7);
	drdy_bind(&d3, GPIOD, 10);

	/* Repeated drdy_init on the same instance must not consume the second slot. */
	for (int i = 0; i < 5; i++) {
		drdy_init(&d1);
	}
	drdy_init(&d2);

	test_tim5.CNT = 100U;
	test_exti_raise_edge(EXTI_Line7);
	EXTI9_5_IRQHandler();
	assert(drdy_interrupt_count(&d2) == 1);
	uint32_t ts = 0;
	assert(drdy_wait(&d2, TIME_IMMEDIATE, &ts));
	assert(ts == 100U);

	/* Deinit slot 0 (d1), re-init slot 1 (d2) -> d2 must stay deduplicated so d3 still fits. */
	drdy_deinit(&d1);
	drdy_init(&d2);
	drdy_init(&d3);
	assert((test_exti.IMR & EXTI_Line10) == EXTI_Line10);

	test_tim5.CNT = 200U;
	test_exti_raise_edge(EXTI_Line10);
	EXTI15_10_IRQHandler();
	assert(drdy_interrupt_count(&d3) == 1);
	assert(drdy_wait(&d3, TIME_IMMEDIATE, &ts));
	assert(ts == 200U);

	drdy_deinit(&d2);
	drdy_deinit(&d3);

	/* Repeated init/deinit cycles must never exhaust DRDY_SLOTS. */
	for (int i = 0; i < 100; i++) {
		drdy_init(&d1);
		drdy_init(&d2);
		drdy_deinit(&d1);
		drdy_deinit(&d2);
	}
	drdy_init(&d1);
	drdy_init(&d2);
	test_tim5.CNT = 333U;
	test_exti_raise_edge(EXTI_Line6 | EXTI_Line7);
	EXTI9_5_IRQHandler();
	assert(drdy_interrupt_count(&d1) == 1);
	assert(drdy_interrupt_count(&d2) == 2);
	assert(drdy_wait(&d1, TIME_IMMEDIATE, &ts) && ts == 333U);
	assert(drdy_wait(&d2, TIME_IMMEDIATE, &ts) && ts == 333U);

	drdy_deinit(&d1);
	drdy_deinit(&d2);
}

static void test_slot_overflow_and_deinit_mask_cleanup(void) {
	test_hw_reset();

	drdy_t d1, d2, d3;
	drdy_bind(&d1, GPIOB, 6);
	drdy_bind(&d2, GPIOC, 7);
	drdy_bind(&d3, GPIOD, 11);

	drdy_init(&d1);
	drdy_init(&d2);

	/* 3rd instance cannot acquire a slot: its EXTI line must stay masked. */
	drdy_init(&d3);
	assert((test_exti.IMR & EXTI_Line11) == 0);
	test_exti.RTSR |= EXTI_Line11;
	test_exti_raise_edge(EXTI_Line11);
	EXTI15_10_IRQHandler();
	assert(drdy_interrupt_count(&d3) == 0);

	/* Deiniting an unarmed instance must not disturb armed lines. */
	drdy_deinit(&d3);
	assert((test_exti.IMR & (EXTI_Line6 | EXTI_Line7)) == (EXTI_Line6 | EXTI_Line7));

	/* Latch an edge on d1 right before deinit: deinit must mask IMR and clear PR with DSB. */
	test_exti_raise_edge(EXTI_Line6);
	drdy_deinit(&d1);
	assert((test_exti.IMR & EXTI_Line6) == 0);
	assert((test_exti.PR & EXTI_Line6) == 0);
	assert((test_exti.IMR & EXTI_Line7) == EXTI_Line7);
	assert(!test_pr_needs_dsb);

	/* d2 continues working, and freeing d1 allows d3 to arm. */
	test_tim5.CNT = 444U;
	test_exti_raise_edge(EXTI_Line7);
	EXTI9_5_IRQHandler();
	assert(drdy_interrupt_count(&d2) == 1);
	uint32_t ts = 0;
	assert(drdy_wait(&d2, TIME_IMMEDIATE, &ts) && ts == 444U);

	drdy_init(&d3);
	assert((test_exti.IMR & EXTI_Line11) == EXTI_Line11);
	test_tim5.CNT = 555U;
	test_exti_raise_edge(EXTI_Line11);
	EXTI15_10_IRQHandler();
	assert(drdy_interrupt_count(&d3) == 1);
	assert(drdy_wait(&d3, TIME_IMMEDIATE, &ts) && ts == 555U);

	drdy_deinit(&d2);
	drdy_deinit(&d3);
}

static void test_masked_pr_ignored_and_dsb_after_clear(void) {
	test_hw_reset();

	drdy_t d;
	drdy_bind(&d, GPIOB, 6);
	drdy_init(&d);

	/* Masked encoder and PVD PR bits must be ignored even when PR is set. */
	test_exti.PR = HW_ENC_EXTI_LINE | EXTI_Line16;
	EXTI9_5_IRQHandler();
	PVD_IRQHandler();
	assert(test_encoder_isr_calls == 0);
	assert(test_fault_stop_calls == 0);
	assert(crash_info.pvd_dips == 0);

	/* Even if PR bit is set for an armed DRDY line while IMR is masked, dispatch ignores it. */
	test_exti.IMR &= ~EXTI_Line6;
	test_exti.PR |= EXTI_Line6;
	EXTI9_5_IRQHandler();
	assert(drdy_interrupt_count(&d) == 0);

	/* Unmasked encoder, DRDY, and PVD interrupts clear PR and issue DSB. */
	test_exti.PR = 0;
	test_exti.IMR |= HW_ENC_EXTI_LINE | EXTI_Line6 | EXTI_Line16;
	test_exti.PR = HW_ENC_EXTI_LINE | EXTI_Line6 | EXTI_Line16;

	int dsb_before = test_dsb_count;
	EXTI9_5_IRQHandler();
	assert(test_encoder_isr_calls == 1);
	assert(drdy_interrupt_count(&d) == 1);
	assert((test_exti.PR & (HW_ENC_EXTI_LINE | EXTI_Line6)) == 0);
	assert(!test_pr_needs_dsb);
	assert(test_dsb_count >= dsb_before + 2);

	dsb_before = test_dsb_count;
	PVD_IRQHandler();
	assert(test_fault_stop_calls == 1);
	assert(crash_info.pvd_dips == 1);
	assert((test_exti.IMR & EXTI_Line16) == 0);
	assert((test_exti.PR & EXTI_Line16) == 0);
	assert(!test_pr_needs_dsb);
	assert(test_dsb_count == dsb_before + 1);

	drdy_deinit(&d);
}

static void test_timestamp_atomicity_under_edge_preemption(void) {
	test_hw_reset();

	drdy_t d;
	drdy_bind(&d, GPIOB, 6);
	drdy_init(&d);

	/* Case 1: ISR wakes waiter with ts=1234; next edge fires immediately on chSysUnlock with ts=5678. */
	uint32_t ts = 0;
	test_on_bsem_wait = fire_drdy_on_pin6_at_1234;
	test_on_sys_unlock = fire_drdy_on_pin6_at_5678;
	assert(drdy_wait(&d, 100U, &ts));
	assert(ts == 1234U);
	test_on_bsem_wait = NULL;

	/* Second edge's timestamp is preserved for the next drdy_wait(). */
	assert(drdy_wait(&d, 100U, &ts));
	assert(ts == 5678U);

	/* Case 2: Edge already arrived (ts=9000) before drdy_wait(); next edge fires on unlock (ts=9500). */
	test_tim5.CNT = 9000U;
	test_exti_raise_edge(EXTI_Line6);
	EXTI9_5_IRQHandler();
	test_on_sys_unlock = fire_drdy_on_pin6_at_9500;
	assert(drdy_wait(&d, 100U, &ts));
	assert(ts == 9000U);
	assert(drdy_wait(&d, 100U, &ts));
	assert(ts == 9500U);

	/* Case 3: Timeout leaves ts_out untouched and increments timeout_count. */
	ts = 0xDEADBEEFU;
	test_on_bsem_wait = timeout_noop_wait;
	assert(!drdy_wait(&d, 100U, &ts));
	assert(ts == 0xDEADBEEFU);
	assert(drdy_timeout_count(&d) == 1);
	test_on_bsem_wait = NULL;

	/* Case 4: Stale drdy_signal() before deinit/init must not cause an immediate wakeup after re-init. */
	drdy_signal(&d);
	drdy_deinit(&d);
	drdy_init(&d);
	assert(!drdy_wait(&d, TIME_IMMEDIATE, &ts));

	drdy_deinit(&d);
}

int main(void) {
	test_exti_imr_lock_safety();
	test_init_clears_spurious_pr_and_avoids_port_a_glitch();
	test_slot_dedup_and_reinit_cycles();
	test_slot_overflow_and_deinit_mask_cleanup();
	test_masked_pr_ignored_and_dsb_after_clear();
	test_timestamp_atomicity_under_edge_preemption();

	printf("All imu_drdy regression tests passed!\n");
	return 0;
}
