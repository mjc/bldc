#ifndef MCPWM_FOC_H_
#define MCPWM_FOC_H_

#include <stdbool.h>
#include <stdint.h>
#include "datatypes.h"

typedef struct {
	float i_abs;
	float i_abs_filter;
	float i_bus;
	float id;
	float iq;
	float vd;
	float vq;
} motor_state_t;

typedef struct {
	motor_state_t m_motor_state;
	mc_state m_state;
} motor_all_state_t;

#define FOC_PROFILE_LINE_FINE()

const motor_all_state_t *mcpwm_foc_get_motor_state(bool is_second_motor);
bool mcpwm_foc_get_1dof_active(void);
bool mcpwm_foc_is_shorted(bool is_second_motor);
void mcpwm_foc_short_phases(bool is_second_motor);
void mcpwm_foc_update_openloop_phase(float current, float phase);

void mcpwm_foc_init(mc_configuration *conf_m1, mc_configuration *conf_m2);
void mcpwm_foc_deinit(void);
bool mcpwm_foc_init_done(void);
void mcpwm_foc_set_configuration(mc_configuration *configuration);
mc_state mcpwm_foc_get_state(void);
mc_state mcpwm_foc_get_state_motor(bool is_second_motor);
mc_control_mode mcpwm_foc_control_mode(void);
bool mcpwm_foc_is_dccal_done(void);
int mcpwm_foc_isr_motor(void);
void mcpwm_foc_stop_pwm(bool is_second_motor);
void mcpwm_foc_release_motor(void);
void mcpwm_foc_set_duty(float dutyCycle);
void mcpwm_foc_set_duty_noramp(float dutyCycle);
void mcpwm_foc_set_pid_speed(float rpm);
void mcpwm_foc_set_pid_pos(float pos);
void mcpwm_foc_set_current(float current);
void mcpwm_foc_set_brake_current(float current);
void mcpwm_foc_set_handbrake(float current);
void mcpwm_foc_set_openloop_current(float current, float rpm);
void mcpwm_foc_set_openloop_phase(float current, float phase);
void mcpwm_foc_set_openloop_duty(float dutyCycle, float rpm);
void mcpwm_foc_set_openloop_duty_phase(float dutyCycle, float phase);
void mcpwm_foc_set_current_off_delay(float delay_sec);
int mcpwm_foc_set_tachometer_value(int steps);
int mcpwm_foc_get_tachometer_value(bool reset);
int mcpwm_foc_get_tachometer_abs_value(bool reset);
float mcpwm_foc_get_duty_cycle_set(void);
float mcpwm_foc_get_duty_cycle_now(void);
float mcpwm_foc_get_switching_frequency_now(void);
float mcpwm_foc_get_sampling_frequency_now(void);
float mcpwm_foc_get_rpm(void);
float mcpwm_foc_get_tot_current(void);
float mcpwm_foc_get_tot_current_filtered(void);
float mcpwm_foc_get_tot_current_directional(void);
float mcpwm_foc_get_tot_current_directional_filtered(void);
float mcpwm_foc_get_tot_current_in(void);
float mcpwm_foc_get_tot_current_in_filtered(void);
float mcpwm_foc_get_tot_current_motor(bool is_second_motor);
float mcpwm_foc_get_tot_current_filtered_motor(bool is_second_motor);
float mcpwm_foc_get_tot_current_in_motor(bool is_second_motor);
float mcpwm_foc_get_tot_current_in_filtered_motor(bool is_second_motor);
float mcpwm_foc_get_abs_motor_current_unbalance(void);
float mcpwm_foc_get_id(void);
float mcpwm_foc_get_iq(void);
float mcpwm_foc_get_vd(void);
float mcpwm_foc_get_vq(void);
float mcpwm_foc_get_last_inj_adc_isr_duration(void);
float mcpwm_foc_get_pid_pos_set(void);
float mcpwm_foc_get_pid_pos_now(void);
void mcpwm_foc_update_pid_pos_offset(float angle_now, bool store);
void mcpwm_foc_adc_int_handler(void *p, uint32_t flags);
void mcpwm_foc_get_current_offsets(volatile float *curr0_offset, volatile float *curr1_offset, volatile float *curr2_offset, bool is_second_motor);
void mcpwm_foc_set_current_offsets(volatile float curr0_offset, volatile float curr1_offset, volatile float curr2_offset);
void mcpwm_foc_get_voltage_offsets(float *v0_offset, float *v1_offset, float *v2_offset, bool is_second_motor);
void mcpwm_foc_get_voltage_offsets_undriven(float *v0_offset, float *v1_offset, float *v2_offset, bool is_second_motor);
float mcpwm_foc_get_phase_observer(void);
float mcpwm_foc_get_phase_encoder(void);
float mcpwm_foc_get_phase_hall(void);
float mcpwm_foc_get_phase(void);
float mcpwm_foc_get_rpm_fast(void);
float mcpwm_foc_get_rpm_faster(void);
float mcpwm_foc_get_id_set(void);
float mcpwm_foc_get_iq_set(void);
float mcpwm_foc_get_est_lambda(void);
float mcpwm_foc_get_est_res(void);
float mcpwm_foc_get_hfi_voltage_run(void);
void mcpwm_foc_tim_sample_int_handler(void);

#endif
