#include "test_hw.h"
#include "main.h"
#include "mc_interface.h"
#include "mcpwm_foc.h"
#include "encoder/encoder.h"

#include <assert.h>
#include <stddef.h>
#include <string.h>

test_gpio_bank_t test_gpio_banks[8];
EXTI_TypeDef test_exti;
SYSCFG_TypeDef test_syscfg;
TIM_TypeDef test_tim5;
TIM_TypeDef test_tim2;
PWR_TypeDef test_pwr;
CrashInfo crash_info;

int test_lock_depth;
int test_max_lock_depth;
bool test_in_isr;

int test_pal_calls;
int test_pal_while_locked;
int test_rcc_calls;
int test_rcc_while_locked;
int test_exti_init_calls;
int test_exti_init_unlocked;
int test_dsb_count;
int test_pr_clear_count;
bool test_pr_needs_dsb;
bool test_exti_clear_while_unlocked;

uint32_t test_imr_at_dsb;
uint32_t test_rtsr_at_dsb;
uint32_t test_pr_at_dsb;
uint32_t test_exticr_at_dsb[4];
int test_lock_at_dsb;

int test_encoder_isr_calls;
int test_fault_stop_calls;
systime_t test_time_st;

test_bsem_wait_hook_t test_on_bsem_wait;
test_void_hook_t test_on_sys_unlock;
test_void_hook_t test_on_exti_init_mid_rmw;
test_void_hook_t test_on_syscfg_port_a_glitch;

stm32_gpio_t *test_gpio_bank_ptr(int idx) {
	assert(idx >= 0 && idx < 8);
	return (stm32_gpio_t *)(void *)&test_gpio_banks[idx];
}

void test_hw_reset(void) {
	memset(&test_exti, 0, sizeof(test_exti));
	memset(&test_syscfg, 0, sizeof(test_syscfg));
	memset(&test_tim5, 0, sizeof(test_tim5));
	memset(&test_tim2, 0, sizeof(test_tim2));
	memset(&test_pwr, 0, sizeof(test_pwr));
	memset(&crash_info, 0, sizeof(crash_info));

	test_lock_depth = 0;
	test_max_lock_depth = 0;
	test_in_isr = false;

	test_pal_calls = 0;
	test_pal_while_locked = 0;
	test_rcc_calls = 0;
	test_rcc_while_locked = 0;
	test_exti_init_calls = 0;
	test_exti_init_unlocked = 0;
	test_dsb_count = 0;
	test_pr_clear_count = 0;
	test_pr_needs_dsb = false;
	test_exti_clear_while_unlocked = false;

	test_imr_at_dsb = 0;
	test_rtsr_at_dsb = 0;
	test_pr_at_dsb = 0;
	memset(test_exticr_at_dsb, 0, sizeof(test_exticr_at_dsb));
	test_lock_at_dsb = 0;

	test_encoder_isr_calls = 0;
	test_fault_stop_calls = 0;
	test_time_st = 0;

	test_on_bsem_wait = NULL;
	test_on_sys_unlock = NULL;
	test_on_exti_init_mid_rmw = NULL;
	test_on_syscfg_port_a_glitch = NULL;
}

void test_exti_raise_edge(uint32_t line) {
	if (test_exti.RTSR & line) {
		test_exti.PR |= line;
	}
}

void test_irq_prologue(void) {
	assert(!test_in_isr);
	test_in_isr = true;
}

void test_irq_epilogue(void) {
	assert(test_in_isr);
	assert(test_lock_depth == 0);
	test_in_isr = false;
}

void chBSemObjectInit(binary_semaphore_t *bsp, bool taken) {
	bsp->cnt = taken ? 0 : 1;
	bsp->has_waiter = false;
}

void chBSemResetI(binary_semaphore_t *bsp, bool taken) {
	assert(test_lock_depth > 0);
	bsp->cnt = taken ? 0 : 1;
	bsp->has_waiter = false;
}

msg_t chBSemWaitTimeoutS(binary_semaphore_t *bsp, systime_t timeout) {
	assert(test_lock_depth > 0);
	if (bsp->cnt > 0) {
		bsp->cnt--;
		return MSG_OK;
	}
	if (timeout == TIME_IMMEDIATE) {
		return MSG_TIMEOUT;
	}

	if (test_on_bsem_wait) {
		int saved_lock = test_lock_depth;
		test_lock_depth = 0;
		bsp->has_waiter = true;
		test_on_bsem_wait(bsp, timeout);
		bsp->has_waiter = false;
		test_lock_depth = saved_lock;
	}

	if (bsp->cnt > 0) {
		bsp->cnt--;
		return MSG_OK;
	}
	return MSG_TIMEOUT;
}

void chBSemSignalI(binary_semaphore_t *bsp) {
	assert(test_lock_depth > 0);
	if (bsp->cnt < 1) {
		bsp->cnt = 1;
	}
}

void chBSemSignal(binary_semaphore_t *bsp) {
	chSysLock();
	chBSemSignalI(bsp);
	chSysUnlock();
}

void chSysLock(void) {
	assert(!test_in_isr);
	test_lock_depth++;
	if (test_lock_depth > test_max_lock_depth) {
		test_max_lock_depth = test_lock_depth;
	}
}

void chSysUnlock(void) {
	assert(!test_in_isr);
	assert(test_lock_depth > 0);
	test_lock_depth--;
	if (test_lock_depth == 0 && test_on_sys_unlock) {
		test_void_hook_t hook = test_on_sys_unlock;
		test_on_sys_unlock = NULL;
		hook();
	}
}

void chSysLockFromISR(void) {
	assert(test_in_isr);
	assert(test_lock_depth == 0);
	test_lock_depth++;
}

void chSysUnlockFromISR(void) {
	assert(test_in_isr);
	assert(test_lock_depth == 1);
	test_lock_depth--;
}

void chSchRescheduleS(void) {
	assert(test_lock_depth > 0);
}

systime_t chVTGetSystemTimeX(void) {
	return test_time_st;
}

void palSetPadMode(stm32_gpio_t *gpio, uint32_t pin, uint32_t mode) {
	(void)gpio;
	(void)pin;
	(void)mode;
	test_pal_calls++;
	if (test_lock_depth > 0) {
		test_pal_while_locked++;
	}
}

void nvicEnableVector(int irq, int prio) {
	(void)irq;
	(void)prio;
}

void RCC_APB2PeriphClockCmd(uint32_t periph, FunctionalState state) {
	(void)periph;
	(void)state;
	test_rcc_calls++;
	if (test_lock_depth > 0) {
		test_rcc_while_locked++;
	}
}

void SYSCFG_EXTILineConfig(uint8_t port_src, uint8_t pin_src) {
	uint32_t tmp = 0x0FU << (4U * (pin_src & 3U));
	test_syscfg.EXTICR[pin_src >> 2] &= ~tmp;
	if (test_on_syscfg_port_a_glitch) {
		test_on_syscfg_port_a_glitch();
	}
	test_syscfg.EXTICR[pin_src >> 2] |= ((uint32_t)port_src) << (4U * (pin_src & 3U));
}

void EXTI_Init(EXTI_InitTypeDef *init) {
	test_exti_init_calls++;
	if (test_lock_depth == 0) {
		test_exti_init_unlocked++;
	}

	uint32_t imr_before = test_exti.IMR;
	if (test_lock_depth == 0 && test_on_exti_init_mid_rmw) {
		test_on_exti_init_mid_rmw();
	}

	if (init->EXTI_LineCmd != DISABLE) {
		test_exti.IMR = (imr_before & ~init->EXTI_Line) | init->EXTI_Line;
		test_exti.EMR &= ~init->EXTI_Line;
		test_exti.FTSR &= ~init->EXTI_Line;
		test_exti.RTSR &= ~init->EXTI_Line;
		if (init->EXTI_Trigger == EXTI_Trigger_Rising) {
			test_exti.RTSR |= init->EXTI_Line;
		} else if (init->EXTI_Trigger == EXTI_Trigger_Falling) {
			test_exti.FTSR |= init->EXTI_Line;
		} else if (init->EXTI_Trigger == EXTI_Trigger_Rising_Falling) {
			test_exti.RTSR |= init->EXTI_Line;
			test_exti.FTSR |= init->EXTI_Line;
		}
	} else {
		test_exti.IMR = imr_before & ~init->EXTI_Line;
	}
}

ITStatus EXTI_GetITStatus(uint32_t line) {
	return (test_exti.PR & line) ? SET : RESET;
}

void EXTI_ClearITPendingBit(uint32_t line) {
	if (!test_in_isr && test_lock_depth == 0) {
		test_exti_clear_while_unlocked = true;
	}
	test_exti.PR &= ~line;
	test_pr_clear_count++;
	test_pr_needs_dsb = true;
}

void EXTI_ClearFlag(uint32_t line) {
	EXTI_ClearITPendingBit(line);
}

void ADC_ClearITPendingBit(void *adc, uint32_t it) {
	(void)adc;
	(void)it;
}

ITStatus TIM_GetITStatus(TIM_TypeDef *tim, uint32_t it) {
	(void)tim;
	(void)it;
	return RESET;
}

void TIM_ClearITPendingBit(TIM_TypeDef *tim, uint32_t it) {
	(void)tim;
	(void)it;
}

void __DSB(void) {
	test_dsb_count++;
	test_pr_needs_dsb = false;
	test_imr_at_dsb = test_exti.IMR;
	test_rtsr_at_dsb = test_exti.RTSR;
	test_pr_at_dsb = test_exti.PR;
	for (int i = 0; i < 4; i++) {
		test_exticr_at_dsb[i] = test_syscfg.EXTICR[i];
	}
	test_lock_at_dsb = test_lock_depth;
}

void mc_interface_adc_inj_int_handler(void) {
}

void mc_interface_fault_stop(int fault, bool is_second_motor, bool is_isr) {
	(void)fault;
	(void)is_second_motor;
	(void)is_isr;
	test_fault_stop_calls++;
}

void mcpwm_foc_tim_sample_int_handler(void) {
}

void encoder_pin_isr(void) {
	test_encoder_isr_calls++;
}

void encoder_tim_isr(void) {
}

void main_fault_handler(void) {
}
