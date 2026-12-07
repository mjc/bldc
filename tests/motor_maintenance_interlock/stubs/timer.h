#ifndef TEST_STUB_TIMER_H_
#define TEST_STUB_TIMER_H_

#include <stdint.h>

uint32_t timer_time_now(void);
float timer_seconds_elapsed_since(uint32_t time);

#endif
