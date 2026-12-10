#ifndef STM32F4XX_CONF_H
#define STM32F4XX_CONF_H

#include <stdint.h>

typedef struct {
	volatile uint32_t CNT;
} test_tim_t;

extern test_tim_t test_tim5;
#define TIM5 (&test_tim5)

#endif /* STM32F4XX_CONF_H */
