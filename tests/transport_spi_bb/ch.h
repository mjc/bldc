#ifndef CH_H
#define CH_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define TEST_MUTEX_MAGIC 0x4D545831u

typedef struct {
	uint32_t magic;
	int locked;
} mutex_t;

void chMtxObjectInit(mutex_t *mp);
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);
void chThdSleep(uint32_t ticks);

#endif /* CH_H */
