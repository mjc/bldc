#ifndef CH_H
#define CH_H

#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef uint32_t systime_t;
typedef int32_t msg_t;
typedef int32_t tprio_t;
typedef uint64_t stkalign_t;
typedef void (*tfunc_t)(void *arg);

#define NORMALPRIO 64
#define TIME_IMMEDIATE 0
#define MSG_OK 0
#define MSG_RESET -2

#define CH_STATE_CURRENT 0
#define CH_STATE_FINAL   5

#define CH_FLAG_TERMINATE 1U

typedef struct thread_s {
	pthread_t pt;
	pthread_mutex_t mtx;
	pthread_cond_t cond;
	_Atomic int p_state;
	_Atomic unsigned int p_flags;
	const char *p_name;
	tfunc_t fn;
	void *arg;
} thread_t;

#define THD_WORKING_AREA_SIZE(n) \
	(((sizeof(thread_t) + (size_t)(n) + sizeof(stkalign_t) - 1U)) & ~(sizeof(stkalign_t) - 1U))

typedef struct {
	pthread_mutex_t mtx;
} mutex_t;

typedef struct {
	pthread_cond_t cv;
} condition_variable_t;

typedef struct {
	pthread_mutex_t mtx;
	int cnt;
} semaphore_t;

#define MUTEX_DECL(name) mutex_t name = { PTHREAD_MUTEX_INITIALIZER }
#define CONDVAR_DECL(name) condition_variable_t name = { PTHREAD_COND_INITIALIZER }

extern _Thread_local mutex_t *test_locked_mtx;

static inline void chMtxObjectInit(mutex_t *mp) {
	pthread_mutex_init(&mp->mtx, NULL);
}

static inline void chMtxLock(mutex_t *mp) {
	pthread_mutex_lock(&mp->mtx);
	test_locked_mtx = mp;
}

static inline void chMtxUnlock(mutex_t *mp) {
	if (test_locked_mtx == mp) {
		test_locked_mtx = NULL;
	}
	pthread_mutex_unlock(&mp->mtx);
}

static inline void chCondObjectInit(condition_variable_t *cp) {
	pthread_cond_init(&cp->cv, NULL);
}

static inline msg_t chCondWait(condition_variable_t *cp) {
	mutex_t *mp = test_locked_mtx;
	pthread_cond_wait(&cp->cv, &mp->mtx);
	test_locked_mtx = mp;
	return MSG_OK;
}

static inline void chCondBroadcast(condition_variable_t *cp) {
	pthread_cond_broadcast(&cp->cv);
}

static inline void chSemObjectInit(semaphore_t *sp, int n) {
	pthread_mutex_init(&sp->mtx, NULL);
	sp->cnt = n;
}

static inline void chSemWait(semaphore_t *sp) { (void)sp; }
static inline void chSemSignal(semaphore_t *sp) { (void)sp; }
static inline msg_t chSemWaitTimeout(semaphore_t *sp, systime_t to) { (void)sp; (void)to; return MSG_OK; }
static inline void chSemReset(semaphore_t *sp, int n) { (void)sp; (void)n; }

#define THD_FUNCTION(tname, arg) void tname(void *arg)

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, tfunc_t pf, void *arg);
thread_t *chThdGetSelfX(void);
void chRegSetThreadName(const char *name);
void chThdTerminate(thread_t *tp);
bool chThdTerminatedX(thread_t *tp);
bool chThdShouldTerminateX(void);
msg_t chThdWait(thread_t *tp);
void chThdSleepMilliseconds(uint32_t ms);
void chThdSleepMicroseconds(uint32_t us);
void chThdSleep(systime_t ticks);
void chThdSetPriority(tprio_t prio);
systime_t chVTGetSystemTimeX(void);
void chSysLock(void);
void chSysUnlock(void);

#endif
