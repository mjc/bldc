#ifndef HAL_H_
#define HAL_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	uint32_t unused;
} stm32_gpio_t;

typedef stm32_gpio_t *ioportid_t;
typedef uint16_t ioportmask_t;
typedef struct {
	int unused;
} BaseSequentialStream;
typedef struct {
	int unused;
} SerialDriver;
typedef struct {
	int unused;
} SerialConfig;
typedef struct {
	int unused;
} SPIDriver;
typedef struct {
	int unused;
} SPIConfig;
typedef struct {
	int unused;
} CANRxFrame;

#endif /* HAL_H_ */
