#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	int dummy;
} stm32_gpio_t;

typedef struct {
	uint32_t CR1;
} usart_stub_t;

typedef struct {
	int oqueue;
	usart_stub_t *usart;
} SerialDriver;

typedef struct {
	uint32_t speed;
	uint32_t cr1;
	uint32_t cr2;
	uint32_t cr3;
} SerialConfig;

#define GPIOA ((stm32_gpio_t *)0)
#define PAL_MODE_INPUT 0
#define PAL_MODE_INPUT_PULLUP 1
#define PAL_MODE_INPUT_PULLDOWN 2
#define PAL_MODE_OUTPUT_PUSHPULL 3
#define PAL_MODE_OUTPUT_OPENDRAIN 4
#define PAL_STM32_PUDR_PULLUP 8
#define PAL_STM32_PUDR_PULLDOWN 16
#define PAL_STM32_MODE_ANALOG 32
#define PAL_MODE_ALTERNATE(x) (x)
#define USART_CR3_HDSEL 1
#define USART_CR1_RE 1

static inline void palSetPadMode(stm32_gpio_t *g, uint32_t p, uint32_t m) { (void)g; (void)p; (void)m; }
static inline void palSetPad(stm32_gpio_t *g, uint32_t p) { (void)g; (void)p; }
static inline void palClearPad(stm32_gpio_t *g, uint32_t p) { (void)g; (void)p; }
static inline void palWritePad(stm32_gpio_t *g, uint32_t p, int s) { (void)g; (void)p; (void)s; }
static inline bool palReadPad(stm32_gpio_t *g, uint32_t p) { (void)g; (void)p; return false; }

static inline void sdStop(SerialDriver *sd) { (void)sd; }
static inline void sdStart(SerialDriver *sd, const SerialConfig *cfg) { (void)sd; (void)cfg; }
static inline void sdWrite(SerialDriver *sd, const uint8_t *d, uint32_t n) { (void)sd; (void)d; (void)n; }
static inline int32_t sdGetTimeout(SerialDriver *sd, uint32_t t) { (void)sd; (void)t; return -1; }
static inline bool chOQIsEmptyI(int *q) { (void)q; return true; }

#endif
