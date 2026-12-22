#ifndef CH_H_
#define CH_H_

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint32_t systime_t;
typedef int32_t msg_t;
typedef uint32_t stkalign_t;
typedef struct {
	int unused;
} thread_t;
typedef struct {
	pthread_mutex_t mtx;
	int locked;
} mutex_t;
typedef struct {
	int unused;
} binary_semaphore_t;

#define THD_WORKING_AREA(s, n)      uint8_t s[n]
#define THD_FUNCTION(tname, arg)    void tname(void *arg)
#define MS2ST(ms)                   ((systime_t)(ms))
#define chThdSleep(t)               ((void)(t))
#define chThdSleepMilliseconds(ms)  ((void)(ms))

#define MUTEX_DECL(name)            mutex_t name = { PTHREAD_MUTEX_INITIALIZER, 0 }
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);
static inline systime_t chVTGetSystemTimeX(void) { return 0; }

#endif /* CH_H_ */
