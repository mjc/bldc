#ifndef HAL_H
#define HAL_H

#include "ch.h"

typedef struct {
	int port_id;
	const char *name;
} stm32_gpio_t;

typedef struct {
	int id;
	const char *name;
	int event;
} SerialDriver;

typedef struct {
	uint32_t speed;
	uint32_t cr1;
	uint32_t cr2;
	uint32_t cr3;
} SerialConfig;

#define USART_CR2_LINEN (1u << 14)

#define PAL_MODE_INPUT 0x0001u
#define PAL_MODE_INPUT_PULLUP 0x0002u
#define PAL_MODE_OUTPUT_PUSHPULL 0x0004u
#define PAL_MODE_ALTERNATE(af) (0x1000u | ((uint32_t)(af) & 0xFFu))
#define PAL_STM32_OSPEED_HIGHEST 0x0100u
#define PAL_STM32_PUDR_PULLUP 0x0200u

// Dedicated tag for external IMU pin ownership in the test harness
#define TEST_PAL_MODE_EXT_IMU 0x4000u

extern stm32_gpio_t test_gpio_a;
extern stm32_gpio_t test_gpio_b;
extern stm32_gpio_t test_gpio_c;

#define GPIOA (&test_gpio_a)
#define GPIOB (&test_gpio_b)
#define GPIOC (&test_gpio_c)

extern SerialDriver SD3;
extern SerialDriver SD4;
extern SerialDriver SD6;

void sdStart(SerialDriver *sdp, const SerialConfig *config);
void sdStop(SerialDriver *sdp);
size_t sdWrite(SerialDriver *sdp, const uint8_t *bp, size_t n);
msg_t sdGetTimeout(SerialDriver *sdp, systime_t timeout);
void palSetPadMode(stm32_gpio_t *port, uint8_t pad, uint32_t mode);

#endif // HAL_H
