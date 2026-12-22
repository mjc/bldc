#ifndef TEST_STUB_LEDPWM_H_
#define TEST_STUB_LEDPWM_H_

#define LED_GREEN 0
#define LED_RED 1
void ledpwm_set_intensity(unsigned int led, float intensity);
void ledpwm_update_pwm(void);

#endif
