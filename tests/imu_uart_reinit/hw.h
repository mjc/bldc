#ifndef HW_H_
#define HW_H_

#include "hal.h"

// Match Thor301/Thor400 style shared COMM-header pins (SD4 on PC10/PC11)
// plus builtin BLE UART (SD3) and extra header UART (SD6).
#define HW_NAME "test_imu_uart"
#define HW_DEFAULT_ID 0

#define HW_UART_DEV SD4
#define HW_UART_GPIO_AF 8
#define HW_UART_TX_PORT GPIOC
#define HW_UART_TX_PIN 10
#define HW_UART_RX_PORT GPIOC
#define HW_UART_RX_PIN 11

#define HW_UART_P_BAUD 115200
#define HW_UART_P_DEV SD3
#define HW_UART_P_GPIO_AF 7
#define HW_UART_P_TX_PORT GPIOB
#define HW_UART_P_TX_PIN 10
#define HW_UART_P_RX_PORT GPIOB
#define HW_UART_P_RX_PIN 11

#define HW_UART_3_BAUD 115200
#define HW_UART_3_DEV SD6
#define HW_UART_3_GPIO_AF 8
#define HW_UART_3_TX_PORT GPIOC
#define HW_UART_3_TX_PIN 6
#define HW_UART_3_RX_PORT GPIOC
#define HW_UART_3_RX_PIN 7

// Defaults required by conf_general.h / appconf_default.h
#define VIN_R1 33000.0
#define VIN_R2 2200.0
#define CURRENT_SHUNT_RES 0.001
#define CURRENT_AMP_GAIN 20.0
#define CURRENT_CAL1 1.0
#define CURRENT_CAL2 1.0
#define CURRENT_CAL3 1.0
#define CURRENT_CAL1_M2 1.0
#define CURRENT_CAL2_M2 1.0
#define CURRENT_CAL3_M2 1.0
#define V_REG 3.3

void hw_start_i2c(void);
void hw_stop_i2c(void);

#endif // HW_H_
