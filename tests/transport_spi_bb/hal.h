#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define PAL_MODE_INPUT_PULLUP     0x01u
#define PAL_MODE_OUTPUT_PUSHPULL  0x02u
#define PAL_MODE_OUTPUT_OPENDRAIN 0x04u
#define PAL_MODE_ALTERNATE(af)    (0x10u | ((uint32_t)(af) & 0x0Fu))
#define PAL_STM32_OSPEED_HIGHEST  0x100u
#define PAL_STM32_PUDR_PULLUP     0x200u
#define PAL_STM32_PUDR_FLOATING   0x400u

#define STM32_PCLK1               42000000u
#define STM32_PCLK2               84000000u
#define STM32_SPI_USE_SPI1        0

#define SPI_CR1_CPHA              0x0001u
#define SPI_CR1_CPOL              0x0002u

#define __NOP()                   do { } while (0)

typedef struct {
	uint32_t mode[16];
	uint8_t out[16];
	uint8_t in[16];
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
	spicallback_t err_cb;
	bool started;
	bool bus_acquired;
	bool selected;
};

void palSetPadMode(stm32_gpio_t *port, int pad, uint32_t mode);
void palSetPad(stm32_gpio_t *port, int pad);
void palClearPad(stm32_gpio_t *port, int pad);
void palWritePad(stm32_gpio_t *port, int pad, int bit);
int palReadPad(stm32_gpio_t *port, int pad);

void spiStart(SPIDriver *spip, const SPIConfig *config);
void spiStop(SPIDriver *spip);
void spiAcquireBus(SPIDriver *spip);
void spiReleaseBus(SPIDriver *spip);
void spiSelect(SPIDriver *spip);
void spiUnselect(SPIDriver *spip);
void spiExchange(SPIDriver *spip, size_t n, const void *txbuf, void *rxbuf);
void spiSend(SPIDriver *spip, size_t n, const void *txbuf);

#endif /* HAL_H */
