#ifndef HAL_H_
#define HAL_H_

#include <stdint.h>

extern int USBD1;
extern int HW_UART_DEV;

#define PAL_MODE_INPUT 0

static inline void usbDisconnectBus(void *u) { (void)u; }
static inline void usbStop(void *u) { (void)u; }
static inline void sdStop(void *s) { (void)s; }
static inline void palSetPadMode(int port, int pin, int mode) {
	(void)port;
	(void)pin;
	(void)mode;
}

#endif
