#ifndef CH_H_
#define CH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint32_t systime_t;

typedef struct {
	int locked;
} mutex_t;

static inline void chMtxLock(mutex_t *mp) {
	mp->locked++;
}

static inline void chMtxUnlock(mutex_t *mp) {
	mp->locked--;
}

static inline void chThdSleep(systime_t time) {
	(void)time;
}

static inline void chThdSleepMilliseconds(uint32_t msec) {
	(void)msec;
}

static inline void chThdSleepMicroseconds(uint32_t usec) {
	(void)usec;
}

#endif /* CH_H_ */
