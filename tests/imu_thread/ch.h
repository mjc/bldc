#ifndef CH_H
#define CH_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CH_CFG_ST_FREQUENCY 10000
#define NORMALPRIO 64
#define THD_WORKING_AREA_SIZE(n) (n)
#define US2ST(us) ((systime_t)(((uint64_t)(us) * CH_CFG_ST_FREQUENCY + 999999ULL) / 1000000ULL))

typedef uint32_t systime_t;
typedef int tprio_t;
typedef uint64_t stkalign_t;
typedef pthread_mutex_t mutex_t;
typedef int binary_semaphore_t;

#define MUTEX_DECL(name) mutex_t name = PTHREAD_MUTEX_INITIALIZER

typedef struct thread_sim {
	pthread_t tid;
	void (*fn)(void *);
	void *arg;
	volatile bool terminate;
} thread_t;

#define THD_FUNCTION(tname, arg) void tname(void *arg)

void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg);
void chThdTerminate(thread_t *tp);
void chThdWait(thread_t *tp);
bool chThdShouldTerminateX(void);
void chRegSetThreadName(const char *name);
systime_t chVTGetSystemTimeX(void);
void chThdSleep(systime_t time);

#endif // CH_H
