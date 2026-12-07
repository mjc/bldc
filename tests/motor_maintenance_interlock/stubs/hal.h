#ifndef TEST_STUB_HAL_H_
#define TEST_STUB_HAL_H_

#include "ch.h"

typedef int USBDriver;
typedef int SerialDriver;
extern USBDriver USBD1;
extern SerialDriver SD1;

#define PAL_MODE_INPUT 0
void usbDisconnectBus(USBDriver *usbp);
void usbStop(USBDriver *usbp);
void sdStop(SerialDriver *sdp);
void palSetPadMode(int port, int pad, int mode);

#endif
