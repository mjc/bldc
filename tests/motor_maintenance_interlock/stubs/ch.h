#ifndef TEST_STUB_CH_H_
#define TEST_STUB_CH_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

typedef uint32_t systime_t;
typedef uint32_t sysinterval_t;
typedef uint32_t syssts_t;
typedef uint32_t eventmask_t;
typedef int32_t msg_t;
typedef uint32_t tprio_t;

typedef struct {
	int motor_selected;
} thread_t;

typedef struct {
	pthread_mutex_t mtx;
} mutex_t;

#define MUTEX_DECL(name) mutex_t name = { PTHREAD_MUTEX_INITIALIZER }
#define THD_WORKING_AREA(s, n) uint8_t s[(n)] __attribute__((unused))
#define THD_FUNCTION(tname, arg) __attribute__((unused)) void tname(void *arg)
#define NORMALPRIO 64
#define HIGHPRIO 127
#define CH_CFG_ST_FREQUENCY 10000U
#define MS2ST(ms) ((systime_t)((ms) * 10U))
#define ST2MS(st) ((st) / 10U)
#define UTILS_AGE_S(x) ((float)(chVTGetSystemTimeX() - (x)) / (float)CH_CFG_ST_FREQUENCY)

thread_t *chThdGetSelfX(void);
systime_t chVTGetSystemTimeX(void);
void chThdSleepMilliseconds(uint32_t ms);
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);
void chSysLock(void);
void chSysUnlock(void);
syssts_t chSysGetStatusAndLockX(void);
void chSysRestoreStatusX(syssts_t sts);
systime_t chVTTimeElapsedSinceX(systime_t start);
void chSysLockFromISR(void);
void chSysUnlockFromISR(void);
void chSysDisable(void);
void chEvtSignal(thread_t *tp, eventmask_t mask);
void chEvtSignalI(thread_t *tp, eventmask_t mask);
eventmask_t chEvtWaitAny(eventmask_t mask);
thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg);
void chThdSetPriority(tprio_t newprio);
void chRegSetThreadName(const char *name);

#endif
