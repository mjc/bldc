/*
 * Internal battery orchestration shared with mc_interface.c.
 */
#ifndef MC_BATT_H_
#define MC_BATT_H_

#include "mc_interface.h"
#include <stdint.h>

#define BATT_MEAS_V_INVALID		(1U << 0)
#define BATT_MEAS_I_INVALID		(1U << 1)

void mc_batt_init(bool reset_conf, BATTERY_TYPE batt_type, int cells, float batt_ah);
/* Called while chSysLock() is held during startup filter seeding. */
void mc_batt_boot_seed(float v_seed, BATTERY_TYPE batt_type, int cells, float batt_ah);
/* Caller holds m_mc_conf_mtx first, then utils_sys_lock_cnt(). */
void mc_batt_sync_conf_locked(BATTERY_TYPE batt_type, int cells, float batt_ah);
bool mc_batt_accumulate_sample(float v_1ms, float i_1ms, uint8_t bad_flags);
void mc_batt_step_100hz(volatile float *v_filtered,
		volatile float *i_filtered, volatile uint8_t *batt_isr_bad,
#ifdef HW_HAS_DUAL_MOTORS
		volatile float *i_filtered_2, volatile uint8_t *batt_isr_bad_2,
#endif
		volatile float *v_filtered_slower, bool fault_now);
void mc_batt_display_voltage_update(float voltage_fc);

void mc_interface_conf_mtx_lock(void);
void mc_interface_conf_mtx_unlock(void);
float mc_interface_take_batt_amp_seconds_delta(void);

#endif /* MC_BATT_H_ */
