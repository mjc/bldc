#ifndef TEST_STUB_ENCODER_H_
#define TEST_STUB_ENCODER_H_

#include <stdbool.h>
#include "datatypes.h"

bool encoder_init(volatile mc_configuration *conf);
void encoder_deinit(void);
void encoder_update_config(volatile mc_configuration *conf);
bool encoder_is_configured(void);
float encoder_read_deg(void);
float encoder_read_deg_multiturn(void);
void encoder_reset_multiturn(void);
void encoder_check_faults(volatile mc_configuration *conf, bool is_second_motor);

#endif
