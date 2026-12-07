#ifndef CH_H
#define CH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CH_CFG_ST_FREQUENCY 10000
#define NORMALPRIO 64
#define US2ST(us) ((systime_t)(((uint64_t)(us) * CH_CFG_ST_FREQUENCY + 999999ULL) / 1000000ULL))
#define ST2MS(st) ((uint32_t)(((uint64_t)(st) * 1000ULL) / CH_CFG_ST_FREQUENCY))

typedef uint32_t systime_t;
typedef int tprio_t;
typedef int binary_semaphore_t;

systime_t chVTGetSystemTimeX(void);
void chThdSleepMilliseconds(uint32_t ms);

#endif // CH_H
