#ifndef CH_H
#define CH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint32_t systime_t;
typedef int32_t msg_t;
typedef uint32_t eventmask_t;

typedef struct {
	int unused;
} virtual_timer_t;

typedef struct {
	int locked;
} mutex_t;

typedef struct {
	int unused;
} event_listener_t;

typedef struct {
	int unused;
} thread_t;

#define NORMALPRIO 64
#define ALL_EVENTS ((eventmask_t)-1)
#define TIME_IMMEDIATE ((systime_t)0)
#define MSG_TIMEOUT ((msg_t)-1)
#define CHN_INPUT_AVAILABLE ((uint32_t)1)
#define EVENT_MASK(n) ((eventmask_t)1u << (n))

#define MS2ST(ms) ((systime_t)(ms))
#define ST2MS(st) ((systime_t)(st))

#define THD_WORKING_AREA(s, n) uint8_t s[n]
#define THD_FUNCTION(tname, arg) void tname(void *arg)

static inline void chVTObjectInit(virtual_timer_t *vtp) { (void)vtp; }
static inline void chVTReset(virtual_timer_t *vtp) { (void)vtp; }
static inline void chVTSet(virtual_timer_t *vtp, systime_t time, void (*vtfunc)(void *), void *par) {
	(void)vtp;
	(void)time;
	(void)vtfunc;
	(void)par;
}
static inline thread_t *chThdCreateStatic(void *wsp, size_t size, int prio, void (*pf)(void *), void *arg) {
	(void)wsp;
	(void)size;
	(void)prio;
	(void)pf;
	(void)arg;
	return NULL;
}
static inline void chRegSetThreadName(const char *name) { (void)name; }
static inline void chMtxObjectInit(mutex_t *mp) { mp->locked = 0; }
static inline void chMtxLock(mutex_t *mp) { mp->locked++; }
static inline void chMtxUnlock(mutex_t *mp) { mp->locked--; }
static inline void chEvtRegisterMaskWithFlags(int *esp, event_listener_t *elp, eventmask_t events, uint32_t flags) {
	(void)esp;
	(void)elp;
	(void)events;
	(void)flags;
}
static inline eventmask_t chEvtWaitAnyTimeout(eventmask_t mask, systime_t timeout) {
	(void)mask;
	(void)timeout;
	return 0;
}

#endif // CH_H
