#ifndef WATCHDOG_SUPERVISOR_TEST_STUBS_H_
#define WATCHDOG_SUPERVISOR_TEST_STUBS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// ChibiOS types and macros matching chconf.h / chschd.h / chvt.h
typedef uint32_t systime_t;
typedef uint32_t tprio_t;
typedef uint64_t stkalign_t;
#ifdef WDT_TEST_USE_PTHREAD_MUTEX
#include <pthread.h>
typedef struct {
	pthread_mutex_t mtx;
} mutex_t;
#define MUTEX_DECL(name)		mutex_t name = { PTHREAD_MUTEX_INITIALIZER }
#else
typedef struct {
	int locked;
} mutex_t;
#define MUTEX_DECL(name)		mutex_t name = {0}
#endif

#define CH_CFG_ST_FREQUENCY		10000u
#define MS2ST(msec)				((systime_t)((uint32_t)(msec) * (CH_CFG_ST_FREQUENCY / 1000u)))

#define LOWPRIO					((tprio_t)2)
#define NORMALPRIO				((tprio_t)64)
#define HIGHPRIO				((tprio_t)127)

#define THD_WORKING_AREA(s, n)	stkalign_t s[((n) + sizeof(stkalign_t) - 1) / sizeof(stkalign_t)]
#define THD_FUNCTION(tname, arg) void tname(void *arg)

#include "datatypes.h"
#include "main.h"

// STM32 IWDG / EXTI / RCC register stubs
#define IWDG_WriteAccess_Enable	((uint16_t)0x5555)
#define IWDG_Prescaler_4		((uint8_t)0x00)
#define IWDG_Prescaler_256		((uint8_t)0x06)
#define IWDG_SR_PVU				((uint32_t)0x00000001)
#define IWDG_SR_RVU				((uint32_t)0x00000002)

#define EXTI_Line16				((uint32_t)0x00010000)
#define RCC_CSR_WDGRSTF			((uint32_t)0x20000000)

typedef struct {
	volatile uint32_t SR;
} mock_iwdg_regs_t;

typedef struct {
	volatile uint32_t IMR;
} mock_exti_regs_t;

extern mock_iwdg_regs_t mock_iwdg_regs;
extern mock_exti_regs_t mock_exti_regs;
mock_iwdg_regs_t *mock_iwdg_access(void);

#define IWDG	(mock_iwdg_access())
#define EXTI	(&mock_exti_regs)

// Hardware GPIO / ADC stubs for timeout_thread
#define HW_ICU_GPIO		0
#define HW_ICU_PIN		0
#define GPIOA			1
#define ADC_IND_EXT2	0
#define ADC_IND_EXT3	1

int palReadPad(int port, int pin);
float ADC_VOLTS(int ind);

// ChibiOS APIs exercised by timeout.c
systime_t chVTGetSystemTimeX(void);
static inline systime_t chVTTimeElapsedSinceX(systime_t start) {
	return (systime_t)(chVTGetSystemTimeX() - start);
}
static inline bool chVTIsTimeWithinX(systime_t time, systime_t start, systime_t end) {
	return (systime_t)(time - start) < (systime_t)(end - start);
}
void chSysLock(void);
void chSysUnlock(void);
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);
void chSysHalt(const char *reason);
void chRegSetThreadName(const char *name);
void chThdSleepMilliseconds(uint32_t ms);
systime_t chThdSleepUntilWindowed(systime_t prev, systime_t next);
void *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg);

// STM32 IWDG SPL APIs exercised by timeout.c
void IWDG_WriteAccessCmd(uint16_t access);
void IWDG_SetPrescaler(uint8_t prescaler);
void IWDG_SetReload(uint16_t reload);
void IWDG_ReloadCounter(void);
void IWDG_Enable(void);

// VESC helper stubs exercised by timeout.c
#define UTILS_AGE_S(x) ((float)chVTTimeElapsedSinceX(x) / (float)CH_CFG_ST_FREQUENCY)
void SHUTDOWN_SET_SAMPLING_DISABLED(bool disabled);
void utils_sys_lock_cnt(void);
void utils_sys_unlock_cnt(void);

void mc_interface_release_motor_override(void);
void mc_interface_unlock(void);
void mc_interface_select_motor_thread(int motor);
int mc_interface_get_motor_thread(void);
mc_state mc_interface_get_state(void);
void mc_interface_set_brake_current(float current);
void mc_interface_ignore_input_both(int time_ms);

#endif /* WATCHDOG_SUPERVISOR_TEST_STUBS_H_ */
