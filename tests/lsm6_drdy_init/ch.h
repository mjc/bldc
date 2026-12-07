#ifndef CH_H
#define CH_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef uint32_t systime_t;
typedef uint32_t tprio_t;
typedef uint64_t stkalign_t;

typedef struct {
	volatile bool terminated;
} thread_t;

typedef struct {
	int locked;
} mutex_t;

typedef struct {
	volatile bool taken;
} binary_semaphore_t;

#define CH_CFG_ST_FREQUENCY 10000
#define NORMALPRIO          64

#define MS2ST(msec) \
	((systime_t)(((((uint32_t)(msec)) * ((uint32_t)CH_CFG_ST_FREQUENCY)) + 999UL) / 1000UL))

#define US2ST(usec) \
	((systime_t)(((((uint32_t)(usec)) * ((uint32_t)CH_CFG_ST_FREQUENCY)) + 999999UL) / 1000000UL))

#define THD_WORKING_AREA_SIZE(n) (n)
#define THD_FUNCTION(tname, arg) void tname(void *arg)

extern systime_t test_systime;

static inline systime_t chVTGetSystemTimeX(void) {
	return test_systime;
}

static inline void chThdSleep(systime_t ticks) {
	test_systime += ticks;
}

static inline void chRegSetThreadName(const char *name) {
	(void)name;
}

thread_t *chThdCreateStatic(void *wa, size_t size, tprio_t prio, void (*fn)(void *), void *arg);
void chThdTerminate(thread_t *tp);
void chThdWait(thread_t *tp);
bool chThdShouldTerminateX(void);

#endif // CH_H
