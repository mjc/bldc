#ifndef HAL_H
#define HAL_H

#include <stdint.h>

typedef struct {
	int dummy;
} stm32_gpio_t;

typedef struct {
	void *app_arg;
} SPIDriver;

typedef struct {
	int dummy;
} SPIConfig;

#endif // HAL_H
