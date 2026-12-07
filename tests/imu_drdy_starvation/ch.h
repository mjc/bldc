#ifndef CH_H_
#define CH_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CH_CFG_ST_FREQUENCY 10000U
#define NORMALPRIO 64
#define MSG_OK 0
#define MSG_TIMEOUT -1
#define US2ST(u) ((systime_t)(((u) * (uint64_t)CH_CFG_ST_FREQUENCY + 999999ULL) / 1000000ULL))
#define MS2ST(m) ((systime_t)(((m) * (uint64_t)CH_CFG_ST_FREQUENCY + 999ULL) / 1000ULL))
#define THD_WORKING_AREA_SIZE(n) ((n) + 128U)
#define THD_FUNCTION(name, arg) void name(void *arg)

typedef uint32_t systime_t;
typedef int32_t msg_t;
typedef uint32_t tprio_t;
typedef uint64_t stkalign_t;
typedef struct thread thread_t;
typedef int mutex_t;
typedef struct { struct { volatile int s_cnt; } sem; } binary_semaphore_t;
typedef void (*tfunc_t)(void *p);

static inline void chSysLock(void) {}
static inline void chSysUnlock(void) {}
static inline void chSysLockFromISR(void) {}
static inline void chSysUnlockFromISR(void) {}
static inline void chRegSetThreadName(const char *name) { (void)name; }
void chBSemObjectInit(binary_semaphore_t *bsp, bool taken);
msg_t chBSemWaitTimeout(binary_semaphore_t *bsp, systime_t time);
void chBSemSignal(binary_semaphore_t *bsp);
void chBSemSignalI(binary_semaphore_t *bsp);
thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, tfunc_t pf, void *arg);
void chThdTerminate(thread_t *tp);
msg_t chThdWait(thread_t *tp);
bool chThdShouldTerminateX(void);
void chThdSleep(systime_t time);
systime_t chVTGetSystemTimeX(void);
systime_t chVTTimeElapsedSinceX(systime_t start);
#endif
