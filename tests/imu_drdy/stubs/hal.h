#ifndef HAL_H_
#define HAL_H_

#include <stdint.h>

typedef struct {
	volatile uint32_t MODER;
	volatile uint32_t OTYPER;
	volatile uint32_t OSPEEDR;
	volatile uint32_t PUPDR;
	volatile uint32_t IDR;
	volatile uint32_t ODR;
} stm32_gpio_t;

#define PAL_MODE_INPUT_PULLDOWN 0U

void palSetPadMode(stm32_gpio_t *gpio, uint32_t pin, uint32_t mode);
void nvicEnableVector(int irq, int prio);

#endif /* HAL_H_ */
