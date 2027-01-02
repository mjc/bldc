#ifndef CH_H
#define CH_H

#include <stdint.h>
#include <stdbool.h>

typedef uint32_t systime_t;

typedef struct {
	int locked;
} mutex_t;

void chMtxObjectInit(mutex_t *mp);
void chMtxLock(mutex_t *mp);
void chMtxUnlock(mutex_t *mp);
void chSysLock(void);
void chSysUnlock(void);

#endif // CH_H
