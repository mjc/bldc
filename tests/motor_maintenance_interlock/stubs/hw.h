#ifndef TEST_STUB_HW_H_
#define TEST_STUB_HW_H_

#include <stdbool.h>
#include <stdint.h>

#define HW_ADC_CHANNELS 15
#define HW_ADC_CHANNELS_EXTRA 0
#define HW_UART_DEV SD1
#define HW_UART_TX_PORT 0
#define HW_UART_TX_PIN 0
#define HW_UART_RX_PORT 0
#define HW_UART_RX_PIN 1

#define IS_DRV_FAULT() false
#define IS_DRV_FAULT_2() false
#define HW_RESET_DRV_FAULTS() ((void)0)
#define AUX_ON() ((void)0)
#define AUX_OFF() ((void)0)
#define GET_INPUT_VOLTAGE() 48.0f
#define NTC_TEMP(adc) 25.0f
#define NTC_TEMP_MOS1() 25.0f
#define NTC_TEMP_MOS2() 25.0f
#define NTC_TEMP_MOS3() 25.0f
#define NTC_TEMP_MOS1_M2() 25.0f
#define NTC_TEMP_MOS2_M2() 25.0f
#define NTC_TEMP_MOS3_M2() 25.0f
#define NTC_TEMP_MOTOR(beta) 25.0f
#define NTC_TEMP_MOTOR_2(beta) 25.0f
#define NTC100K_TEMP_MOTOR(beta) 25.0f
#define NTC100K_TEMP_MOTOR_2(beta) 25.0f
#define PTC_TEMP_MOTOR(r, c, t) 25.0f
#define PTC_TEMP_MOTOR_2(r, c, t) 25.0f
#define NTC_RES_MOTOR(adc) 10000.0f
#define NTCX_TEMP_MOTOR(r, b, t) 25.0f
#define NTCX_TEMP_MOTOR_2(r, b, t) 25.0f
#define MOTOR_TEMP_LPF 0.01f
#define HW_MAX_CURRENT_OFFSET 620.0f
#define V_REG 3.3f
#define VIN_R1 39000.0f
#define VIN_R2 2200.0f
#define ADC_VOLTS_PH_FACTOR 1.0f
#define ADC_VOLTS_INPUT_FACTOR 1.0f
#define HW_GET_GATE_DRIVER_SUPPLY_VOLTAGE() 12.0f
#define READ_HALL1() 0
#define READ_HALL2() 0
#define READ_HALL3() 0
#define READ_HALL1_2() 0
#define READ_HALL2_2() 0
#define READ_HALL3_2() 0
#define CURR1_DOUBLE_SAMPLE 0
#define CURR2_DOUBLE_SAMPLE 0
#define CURRENT_FILTER_OFF() ((void)0)
#define CURRENT_FILTER_ON() ((void)0)
#define HW_SAMPLE_TEST_DEBUG() ((void)0)
#define HW_DEFAULT_ID 1
#define HW_LIM_CURRENT -100.0f, 100.0f
#define HW_LIM_CURRENT_IN -100.0f, 100.0f
#define HW_LIM_CURRENT_ABS 0.0f, 150.0f
#define HW_LIM_VIN 6.0f, 60.0f
#define HW_LIM_ERPM -100000.0f, 100000.0f
#define HW_LIM_DUTY_MIN 0.0f, 0.1f
#define HW_LIM_DUTY_MAX 0.0f, 0.99f
#define HW_LIM_TEMP_FET -40.0f, 110.0f
#define HW_LIM_FOC_CTRL_LOOP_FREQ 3000.0f, 30000.0f
#define HW_LIM_FOC_OBSERVER_GAIN 0.0f, 1e10f
#define HW_LIM_FOC_SL_ERPM 0.0f, 100000.0f
#define HW_LIM_FOC_HFI_VOLT 0.0f, 30.0f

#define CURRENT_AMP_GAIN 20.0f
#define CURRENT_SHUNT_RES 0.0005f
#define FAC_CURRENT ((3.3f / 4095.0f) / (CURRENT_SHUNT_RES * CURRENT_AMP_GAIN))
#define GET_CURRENT1() 0.0f
#define GET_CURRENT2() 0.0f
#define GET_CURRENT3() 0.0f
#define GET_CURRENT1_M2() 0.0f
#define GET_CURRENT2_M2() 0.0f
#define GET_CURRENT3_M2() 0.0f

#define ADC_IND_CURR1 0
#define ADC_IND_CURR2 1
#define ADC_IND_CURR3 2
#define ADC_IND_CURR4 3
#define ADC_IND_CURR5 4
#define ADC_IND_CURR6 5
#define ADC_IND_VIN_SENS 6
#define ADC_IND_TEMP_MOS 7
#define ADC_IND_TEMP_MOS_2 8
#define ADC_IND_TEMP_MOTOR 9
#define ADC_IND_TEMP_MOTOR_2 10

#define ADC_V_L1 0
#define ADC_V_L2 0
#define ADC_V_L3 0
#define ADC_V_L4 0
#define ADC_V_L5 0
#define ADC_V_L6 0
#define ADC_V_ZERO 0
#define ADC_V_L1_VOLTS 0.0f
#define ADC_V_L2_VOLTS 0.0f
#define ADC_V_L3_VOLTS 0.0f
#define ADC_V_L4_VOLTS 0.0f
#define ADC_V_L5_VOLTS 0.0f
#define ADC_V_L6_VOLTS 0.0f
#define ADC_IND_EXT2 11
#define ADC_IND_EXT3 12
#define ADC_VOLTS(ind) 0.0f
#define HW_ICU_GPIO 0
#define HW_ICU_PIN 0

#endif
