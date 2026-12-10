#ifndef HAL_H_
#define HAL_H_

#include "ch.h"

#define STM32_PCLK1 42000000U
#define STM32_PCLK2 84000000U

#define STM32_SPI_USE_SPI1 1

#define SPI_CR1_CPHA (1U << 0)
#define SPI_CR1_CPOL (1U << 1)

#define PAL_MODE_OUTPUT_PUSHPULL	0x01U
#define PAL_MODE_ALTERNATE(af)		(0x10U | ((af) & 0x0FU))
#define PAL_STM32_OSPEED_HIGHEST	0x0100U
#define PAL_STM32_PUDR_FLOATING		0x0200U

typedef struct {
	int id;
} stm32_gpio_t;

typedef struct SPIDriver SPIDriver;

typedef void (*spicallback_t)(SPIDriver *spip);

typedef struct {
	spicallback_t end_cb;
	stm32_gpio_t *ssport;
	uint16_t sspad;
	uint16_t cr1;
} SPIConfig;

struct SPIDriver {
	const SPIConfig *config;
	void *app_arg;
	void (*err_cb)(SPIDriver *spip);
	bool bus_acquired;
	bool selected;
	bool started;
	uint32_t start_count;
};

extern SPIDriver SPID1;
extern SPIDriver SPID3;

void palSetPadMode(stm32_gpio_t *port, uint8_t pad, uint32_t mode);
void spiAcquireBus(SPIDriver *spip);
void spiReleaseBus(SPIDriver *spip);
void spiStart(SPIDriver *spip, const SPIConfig *config);
void spiStop(SPIDriver *spip);
void spiSelect(SPIDriver *spip);
void spiUnselect(SPIDriver *spip);
void spiExchange(SPIDriver *spip, size_t n, const void *txbuf, void *rxbuf);
void spiSend(SPIDriver *spip, size_t n, const void *txbuf);

#endif /* HAL_H_ */
