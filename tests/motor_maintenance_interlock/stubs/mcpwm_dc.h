#ifndef MCPWM_DC_H_
#define MCPWM_DC_H_

#include <stdbool.h>
#include <stdint.h>
#include "datatypes.h"

#if !defined(HW_HAS_DUAL_PARALLEL) && (!defined(HW_HAS_DUAL_MOTORS) || defined(HW_SET_SINGLE_MOTOR))
#define MCPWM_DC_SUPPORTED		1
#else
#define MCPWM_DC_SUPPORTED		0
#endif

void mcpwm_dc_init(volatile mc_configuration *conf);
void mcpwm_dc_deinit(void);
bool mcpwm_dc_init_done(void);
bool mcpwm_dc_is_dccal_done(void);
void mcpwm_dc_set_configuration(volatile mc_configuration *conf);
void mcpwm_dc_set_duty(float duty);
void mcpwm_dc_set_duty_noramp(float duty);
void mcpwm_dc_set_pid_speed(float rpm);
void mcpwm_dc_set_pid_pos(float pos);
void mcpwm_dc_set_current(float current);
void mcpwm_dc_set_brake_current(float current);
void mcpwm_dc_release_motor(void);
void mcpwm_dc_stop_pwm(void);
mc_state mcpwm_dc_get_state(void);
float mcpwm_dc_get_duty_cycle_set(void);
float mcpwm_dc_get_duty_cycle_now(void);
float mcpwm_dc_get_switching_frequency_now(void);
float mcpwm_dc_get_rpm(void);
float mcpwm_dc_get_tot_current(void);
float mcpwm_dc_get_tot_current_filtered(void);
float mcpwm_dc_get_tot_current_directional(void);
float mcpwm_dc_get_tot_current_directional_filtered(void);
float mcpwm_dc_get_tot_current_in(void);
float mcpwm_dc_get_tot_current_in_filtered(void);
int mcpwm_dc_set_tachometer_value(int steps);
int mcpwm_dc_get_tachometer_value(bool reset);
int mcpwm_dc_get_tachometer_abs_value(bool reset);

#endif
