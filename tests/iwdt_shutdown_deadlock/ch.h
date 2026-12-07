#ifndef TEST_CH_H_
#define TEST_CH_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef uint32_t systime_t;
typedef uint32_t syssts_t;
typedef int tprio_t;
typedef uint32_t stkalign_t;

#define NORMALPRIO 64
#define LOWPRIO 32
#define CH_CFG_ST_FREQUENCY 10000U
#define MS2ST(ms) ((systime_t)((ms) * (CH_CFG_ST_FREQUENCY / 1000U)))

#define THD_WORKING_AREA(name, size) uint8_t name[size]
#define THD_FUNCTION(name, arg) void name(void *arg)

struct port_intctx {
	uint32_t dummy;
};

typedef struct {
	stkalign_t *p_stklimit;
} thread_t;

typedef struct {
	volatile bool locked;
	volatile int lock_count;
} mutex_t;

void chSysLock(void);
void chSysUnlock(void);
void chSysDisable(void);
syssts_t chSysGetStatusAndLockX(void);
void chSysRestoreStatusX(syssts_t sts);
syssts_t port_get_irq_status(void);
bool port_irq_enabled(syssts_t sts);

void chMtxObjectInit(mutex_t *mp);
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);

void chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg);
void chThdSleepMilliseconds(uint32_t msec);
void chRegSetThreadName(const char *name);
thread_t *chThdGetSelfX(void);
systime_t chVTGetSystemTimeX(void);
systime_t chVTTimeElapsedSinceX(systime_t start);

uint32_t __get_PSP(void);

#endif
