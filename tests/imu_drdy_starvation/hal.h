#ifndef HAL_H_
#define HAL_H_
#include <stdint.h>
typedef struct { volatile uint32_t dummy; } stm32_gpio_t;
typedef struct { int dummy; } SPIDriver;
typedef struct { int dummy; } SPIConfig;
extern stm32_gpio_t sim_gpioa;
#define GPIOA_BASE ((uint32_t)(uintptr_t)&sim_gpioa)
#define PAL_MODE_INPUT_PULLDOWN 0
static inline void palSetPadMode(stm32_gpio_t *p, uint32_t pin, uint32_t m) { (void)p; (void)pin; (void)m; }
#endif
