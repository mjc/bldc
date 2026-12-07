#ifndef HAL_H_
#define HAL_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "datatypes.h"

typedef struct {
	int id;
} stm32_gpio_t;

typedef struct SPIDriver SPIDriver;

typedef struct {
	void *end_cb;
	stm32_gpio_t *ssport;
	uint16_t sspad;
	uint16_t cr1;
} SPIConfig;

struct SPIDriver {
	void *app_arg;
	void (*err_cb)(SPIDriver *spip);
	const SPIConfig *config;
};

#define PAL_MODE_OUTPUT_PUSHPULL	0x01U
#define PAL_MODE_ALTERNATE(n)		(0x10U | (unsigned)(n))
#define PAL_STM32_OSPEED_HIGHEST	0x100U
#define PAL_STM32_PUDR_FLOATING		0x200U

#define SPI_CR1_CPHA				0x0001U
#define SPI_CR1_CPOL				0x0002U

#define STM32_PCLK1					42000000U
#define STM32_PCLK2					84000000U
#define STM32_SPI_USE_SPI1			1
#define GPIO_AF_SPI3				6

extern SPIDriver SPID1;
extern SPIDriver SPID3;

void palSetPadMode(stm32_gpio_t *port, uint32_t pad, uint32_t mode);
void palSetPad(stm32_gpio_t *port, uint32_t pad);
void palClearPad(stm32_gpio_t *port, uint32_t pad);

void spiAcquireBus(SPIDriver *spip);
void spiSelect(SPIDriver *spip);
void spiExchange(SPIDriver *spip, size_t n, const void *txbuf, void *rxbuf);
void spiSend(SPIDriver *spip, size_t n, const void *txbuf);
void spiUnselect(SPIDriver *spip);
void spiReleaseBus(SPIDriver *spip);
void spiStart(SPIDriver *spip, const SPIConfig *config);
void spiStop(SPIDriver *spip);

#endif /* HAL_H_ */
