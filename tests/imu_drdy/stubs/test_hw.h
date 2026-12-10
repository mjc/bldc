#ifndef TEST_HW_H_
#define TEST_HW_H_

#include <stdbool.h>
#include <stdint.h>

#include "ch.h"
#include "hal.h"
#include "stm32f4xx_conf.h"

typedef struct {
	uint8_t bytes[0x400];
} test_gpio_bank_t;

extern test_gpio_bank_t test_gpio_banks[8];
extern EXTI_TypeDef test_exti;
extern SYSCFG_TypeDef test_syscfg;
extern TIM_TypeDef test_tim5;
extern TIM_TypeDef test_tim2;
extern PWR_TypeDef test_pwr;

extern int test_lock_depth;
extern int test_max_lock_depth;
extern bool test_in_isr;

extern int test_pal_calls;
extern int test_pal_while_locked;
extern int test_rcc_calls;
extern int test_rcc_while_locked;
extern int test_exti_init_calls;
extern int test_exti_init_unlocked;
extern int test_dsb_count;
extern int test_pr_clear_count;
extern bool test_pr_needs_dsb;
extern bool test_exti_clear_while_unlocked;

extern uint32_t test_imr_at_dsb;
extern uint32_t test_rtsr_at_dsb;
extern uint32_t test_pr_at_dsb;
extern uint32_t test_exticr_at_dsb[4];
extern int test_lock_at_dsb;

extern int test_encoder_isr_calls;
extern int test_fault_stop_calls;
extern systime_t test_time_st;

typedef void (*test_bsem_wait_hook_t)(binary_semaphore_t *bsp, systime_t timeout);
typedef void (*test_void_hook_t)(void);

extern test_bsem_wait_hook_t test_on_bsem_wait;
extern test_void_hook_t test_on_sys_unlock;
extern test_void_hook_t test_on_exti_init_mid_rmw;
extern test_void_hook_t test_on_syscfg_port_a_glitch;

void test_hw_reset(void);
void test_exti_raise_edge(uint32_t line);

#endif /* TEST_HW_H_ */
