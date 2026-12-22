#ifndef TIMEOUT_H_
#define TIMEOUT_H_

#include <stdbool.h>
#include <stdint.h>
#include "ch.h"
#include "datatypes.h"

#define MAX_THREADS_MONITOR 10

typedef enum {
	THREAD_MCPWM = 0,
	THREAD_CANBUS,
	THREAD_USB,
	THREAD_APP
} WWDT_THREAD_TYPES;

extern volatile systime_t timeout_feed_timestamp[MAX_THREADS_MONITOR];

void timeout_init(void);
void timeout_configure_IWDT(void);
void timeout_configure_IWDT_slowest(void);
bool timeout_flash_lock(void);
void timeout_flash_unlock(int ignore_ms);
void timeout_reset(void);
bool timeout_has_timeout(void);
bool timeout_kill_sw_active(void);
float timeout_secs_since_update(void);
systime_t timeout_get_timeout_msec(void);
bool timeout_had_IWDG_reset(void);
float timeout_get_brake_current(void);
KILL_SW_MODE timeout_get_kill_sw_mode(void);
void timeout_set_kill_sw_ext(bool kill_set);

#endif
