#ifndef MC_INTERFACE_H_
#define MC_INTERFACE_H_

#include <stdbool.h>

#define FAULT_CODE_MCU_UNDER_VOLTAGE 10

void mc_interface_adc_inj_int_handler(void);
void mc_interface_fault_stop(int fault, bool is_second_motor, bool is_isr);

#endif
