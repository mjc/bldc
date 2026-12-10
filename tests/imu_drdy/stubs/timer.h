#ifndef TIMER_H_
#define TIMER_H_

#include <stdint.h>
#include "stm32f4xx_conf.h"

static inline uint32_t timer_time_now(void) {
	return TIM5->CNT;
}

#endif /* TIMER_H_ */
