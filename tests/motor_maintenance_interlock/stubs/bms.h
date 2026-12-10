#ifndef TEST_STUB_BMS_H_
#define TEST_STUB_BMS_H_

#include "datatypes.h"

void bms_init(bms_config *conf);
volatile bms_values *bms_get_values(void);
void bms_update_limits(float *i_in_min, float *i_in_max, float i_in_min_conf, float i_in_max_conf, bms_config *conf);

#endif
