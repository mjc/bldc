#ifndef TEST_HW_H_
#define TEST_HW_H_

#include <stdbool.h>

#define HW_NAME "TestHW"
#define HW_SHUTDOWN_HOLD_ON() ((void)0)
#define HW_SAMPLE_SHUTDOWN() test_hw_sample_shutdown()
#define HW_SHUTDOWN_HOLD_OFF() ((void)0)
#define HW_SHUTDOWN_NO
#define DISABLE_GATE() test_disable_gate()
#define ENABLE_GATE() ((void)0)

#define HW_ICU_GPIO 0
#define HW_ICU_PIN 0
#define ADC_IND_EXT2 0
#define ADC_IND_EXT3 1
#define ADC_VOLTS(x) ((void)(x), 0.0f)
#define READ_HALL1() 0
#define READ_HALL2() 0
#define READ_HALL3() 0
#define READ_HALL1_2() 0
#define READ_HALL2_2() 0
#define READ_HALL3_2() 0

#define VIN_R1 33000.0
#define VIN_R2 2200.0
#define CURRENT_SHUNT_RES 0.0005
#define CURRENT_AMP_GAIN 20.0
#define V_REG 3.3
#define CURRENT_CAL1 1.0
#define CURRENT_CAL2 1.0
#define CURRENT_CAL3 1.0
#define CURRENT_CAL1_M2 1.0
#define CURRENT_CAL2_M2 1.0
#define CURRENT_CAL3_M2 1.0

bool test_hw_sample_shutdown(void);
void test_disable_gate(void);

#endif
