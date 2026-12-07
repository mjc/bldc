#ifndef TEST_HAL_H_
#define TEST_HAL_H_

#include "ch.h"

#define PAL_MODE_INPUT 0
#define GPIOA ((void *)0)

extern int USBD1;
extern int HW_UART_DEV;
#define HW_UART_TX_PORT 0
#define HW_UART_TX_PIN 0
#define HW_UART_RX_PORT 0
#define HW_UART_RX_PIN 0

bool palReadPad(void *port, int pin);
void palSetPadMode(void *port, int pin, int mode);
void usbDisconnectBus(void *usbp);
void usbStop(void *usbp);
void sdStop(void *sdp);

#endif
