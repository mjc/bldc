/*
	Copyright 2026 VESC Contributors

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#ifndef BATT_ESR_H_
#define BATT_ESR_H_

#include <stdbool.h>
#include <stdint.h>

// Matched band-pass time constants for synchronous 100 Hz dV/dI step extraction.
#define BATT_ESR_TAU_FAST_S				0.08f
#define BATT_ESR_TAU_SLOW_S				1.00f
// Longer band-pass constants used when learning aligns to lower-rate CAN STATUS_4 frames.
#define BATT_ESR_CAN_TAU_FAST_S			0.40f
#define BATT_ESR_CAN_TAU_SLOW_S			2.00f
// Maximum age for holding an aligned CAN-compensated sample before falling back to raw voltage.
#define BATT_ESR_CAN_COMP_HOLD_MAX_S	0.30f
// Minimum high-pass current excursion (A) required to update ESR.
#define BATT_ESR_CURRENT_THRESH_A		5.0f
// Normalized LMS adaptation rate (1/s) while above current threshold.
#define BATT_ESR_ADAPT_RATE_HZ			1.5f
// Excitation duration (s) required to ramp model confidence to full scale.
#define BATT_ESR_CONF_TIME_S			0.80f
// Time-normalized EMA constants (s) for confidence acquisition and contradiction decay.
#define BATT_ESR_CONF_RES_TAU_S			0.45f
#define BATT_ESR_CONF_DECAY_TAU_S		0.45f
// Slow confidence expiry after prolonged inactivity (grace period + decay constant, s).
#define BATT_ESR_CONF_IDLE_GRACE_S		600.0f
#define BATT_ESR_CONF_IDLE_TAU_S		1800.0f
// Physical sanity bounds scaled by series cell count.
#define BATT_ESR_MAX_OHM_PER_CELL		0.05f
#define BATT_ESR_MAX_COMP_V_PER_CELL	0.25f

typedef enum {
	BATT_ESR_STATUS_NONE             = 0,
	BATT_ESR_STATUS_VALID            = (1U << 0),
	BATT_ESR_STATUS_COMPENSATED      = (1U << 1),
	BATT_ESR_STATUS_DEGRADED         = (1U << 2),
	BATT_ESR_STATUS_LEARNING_STARVED = (1U << 3),
	BATT_ESR_STATUS_INVALID_VOLTAGE  = (1U << 4),
	BATT_ESR_STATUS_UNCOMPENSATED    = (1U << 5),
} batt_esr_status_flags_t;

typedef struct {
	bool initialized;
	bool override_enabled;
	bool rebase_pending;
	bool has_aligned_vcomp;
	bool meas_valid;
	bool compensated;
	uint32_t status_flags;
	float v_fast;
	float v_slow;
	float i_fast;
	float i_slow;
	float dv_hp;
	float di_hp;
	float r_esr_ohm;
	float r_override_ohm;
	float residual_ema;
	float good_time_s;
	float idle_s;
	float confidence;
	float v_comp;
	float v_comp_aligned;
	float holdoff_s;
	float learn_dt_accum;
	float can_comp_hold_s;
	uint32_t update_count;
} batt_esr_state_t;

typedef struct {
	bool override_enabled;
	float r_override_ohm;
	uint32_t reset_gen;
	uint32_t invalidate_gen;
	uint32_t override_gen;
} batt_esr_ctrl_sync_t;

void batt_esr_init(batt_esr_state_t *st);
void batt_esr_reset(batt_esr_state_t *st);
void batt_esr_invalidate_pack(batt_esr_state_t *st);
void batt_esr_apply_ctrl(batt_esr_state_t *st, batt_esr_ctrl_sync_t *cur,
		const batt_esr_ctrl_sync_t *next);
void batt_esr_notify_discontinuity(batt_esr_state_t *st, float v_in, float i_batt);
void batt_esr_set_override(batt_esr_state_t *st, bool enable, float r_ohm);
float batt_esr_max_ohm(int cells);
float batt_esr_get_resistance(const batt_esr_state_t *st);
float batt_esr_get_confidence(const batt_esr_state_t *st);
float batt_esr_compute_vcomp(const batt_esr_state_t *st, float v_in, float i_batt, int cells);
float batt_esr_step(batt_esr_state_t *st, float v_in, float i_batt, int cells, float dt);
float batt_esr_step_synced(batt_esr_state_t *st, float v_in, float i_batt, int cells, float dt,
		bool can_mode, bool pack_complete, bool learn_sample_ready, bool can_starved);

#endif /* BATT_ESR_H_ */
