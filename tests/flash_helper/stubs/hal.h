#ifndef HAL_H_
#define HAL_H_

#include <stdint.h>

extern int USBD1;
extern int HW_UART_DEV;

#define PAL_MODE_INPUT 0

void usbDisconnectBus(void *u);
void usbStop(void *u);
void sdStop(void *s);
void palSetPadMode(int port, int pin, int mode);

#endif
