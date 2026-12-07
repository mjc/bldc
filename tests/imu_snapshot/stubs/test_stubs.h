#ifndef TEST_STUBS_H_
#define TEST_STUBS_H_

#include <stdint.h>

typedef void (*imu_cb_t)(float *accel, float *gyro, float *mag, float dt);

void test_stubs_reset(void);
void test_set_systime_ms(uint32_t ms);
void test_set_configured_rate_hz(uint16_t rate_hz);
imu_cb_t test_get_read_callback(void);

#endif // TEST_STUBS_H_
