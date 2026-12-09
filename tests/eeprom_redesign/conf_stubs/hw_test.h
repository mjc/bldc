#ifndef HW_TEST_H_
#define HW_TEST_H_

#include <stdint.h>

#define HW_NAME                     "test_eeprom_redesign"
#define HW_DEFAULT_ID               0
#define APPCONF_CAN_BAUD_RATE       CAN_BAUD_500K
#define MCCONF_M_DRV8301_OC_ADJ     18
#define MCCONF_L_MAX_CURRENT        100.0f
#define MCCONF_L_MIN_CURRENT        -100.0f
#define MCCONF_FOC_OPENLOOP_RPM     1500.0f
#define MCCONF_FOC_SL_ERPM          2500.0f
#define HW_LIM_CURRENT              -100.0f, 100.0f
#define HW_LIM_CURRENT_ABS          0.0f, 150.0f
#define HW_ADC_CHANNELS             18
#define V_REG                       3.3f

extern volatile uint16_t ADC_Value[HW_ADC_CHANNELS];
#define ADC_IND_TEMP_MOTOR          0
#define ADC_IND_TEMP_MOS            1
#define ADC_IND_VIN_SENS            2
#define NTC_TEMP(adc)               25.0f
#define NTC_TEMP_MOTOR(beta)        25.0f
#define GET_INPUT_VOLTAGE()         48.0f

#endif /* HW_TEST_H_ */
