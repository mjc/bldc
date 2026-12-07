#ifndef TEST_STUB_MCPWM_H_
#define TEST_STUB_MCPWM_H_

#include <stdbool.h>
#include <stdint.h>
#include "datatypes.h"

#define MCPWM_DETECT_STOP_TIME 500

void mcpwm_init(volatile mc_configuration *configuration);
void mcpwm_deinit(void);
bool mcpwm_init_done(void);
void mcpwm_set_configuration(volatile mc_configuration *configuration);
void mcpwm_init_hall_table(int8_t *table);
mc_state mcpwm_get_state(void);
void mcpwm_release_motor(void);
void mcpwm_stop_pwm(void);
void mcpwm_set_duty(float dutyCycle);
void mcpwm_set_duty_noramp(float dutyCycle);
void mcpwm_set_pid_speed(float rpm);
void mcpwm_set_pid_pos(float pos);
void mcpwm_set_current(float current);
void mcpwm_set_brake_current(float current);
int mcpwm_set_tachometer_value(int steps);
int mcpwm_get_tachometer_value(bool reset);
int mcpwm_get_tachometer_abs_value(bool reset);
float mcpwm_get_duty_cycle_set(void);
float mcpwm_get_duty_cycle_now(void);
float mcpwm_get_switching_frequency_now(void);
float mcpwm_get_rpm(void);
float mcpwm_get_tot_current(void);
float mcpwm_get_tot_current_filtered(void);
float mcpwm_get_tot_current_directional(void);
float mcpwm_get_tot_current_directional_filtered(void);
float mcpwm_get_tot_current_in(void);
float mcpwm_get_tot_current_in_filtered(void);
float mcpwm_get_last_inj_adc_isr_duration(void);
float mcpwm_get_pid_pos_set(void);
float mcpwm_get_pid_pos_now(void);
void mcpwm_update_pid_pos_offset(float angle_now, bool store);
void mcpwm_reset_hall_detect_table(void);
int mcpwm_get_hall_detect_result(int8_t *table);
int mcpwm_read_hall_phase(void);
float mcpwm_read_reset_avg_cycle_integrator(void);
void mcpwm_set_detect(void);
float mcpwm_get_detect_pos(void);
void mcpwm_adc_inj_int_handler(void);
void mcpwm_adc_int_handler(void *p, uint32_t flags);

#endif
