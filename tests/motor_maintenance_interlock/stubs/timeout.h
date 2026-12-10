#ifndef TIMEOUT_H_
#define TIMEOUT_H_

#include <stdbool.h>
#include <stdint.h>

void timeout_configure_IWDT(void);
void timeout_configure_IWDT_slowest(void);
void timeout_reset(void);
bool timeout_has_timeout(void);
bool timeout_kill_sw_active(void);

#endif
