#ifndef CH_H_
#define CH_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <pthread.h>

typedef uint32_t systime_t;
typedef int tprio_t;
typedef uint64_t stkalign_t;

#define CH_CFG_ST_FREQUENCY		1000
#define NORMALPRIO				64
#define THD_WORKING_AREA_SIZE(n)	(n)
#define THD_FUNCTION(tname, arg)	void tname(void *arg)

#define ST2MS(x)				((uint32_t)(x))
#define US2ST(x)				((systime_t)(((uint64_t)(x) * CH_CFG_ST_FREQUENCY) / 1000000ULL))

typedef struct {
	pthread_t pt;
	volatile bool terminate;
	void (*fn)(void *);
	void *arg;
} thread_t;

typedef struct {
	pthread_mutex_t mtx;
	bool initialized;
} mutex_t;

typedef struct {
	int dummy;
} binary_semaphore_t;

systime_t chVTGetSystemTimeX(void);
void chSysLock(void);
void chSysUnlock(void);
void chMtxObjectInit(mutex_t *mp);
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);
thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio,
		void (*pf)(void *), void *arg);
void chThdTerminate(thread_t *tp);
void chThdWait(thread_t *tp);
bool chThdShouldTerminateX(void);
void chThdSleep(systime_t time);
void chThdSleepMilliseconds(uint32_t ms);
void chRegSetThreadName(const char *name);

#endif /* CH_H_ */
