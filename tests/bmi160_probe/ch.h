#ifndef CH_H
#define CH_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

typedef uint32_t systime_t;

typedef struct {
	int locked;
} mutex_t;

static inline void chThdSleepMilliseconds(uint32_t ms) {
	(void)ms;
}

#endif /* CH_H */
