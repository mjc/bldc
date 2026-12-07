#ifndef TIMER_H_
#define TIMER_H_

#include <stdint.h>

uint32_t timer_time_now(void);
float timer_calc_diff(uint32_t start, uint32_t end);

#endif /* TIMER_H_ */
