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

#ifndef BATT_OCV_H_
#define BATT_OCV_H_

#include "datatypes.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BATT_OCV_BINS					20
#define BATT_OCV_LIION_VMIN				3.20f
#define BATT_OCV_LIION_VMAX				4.20f
#define BATT_OCV_PMIN					0.05f
#define BATT_OCV_ACTIVE_MIN_COV			0.25f

#define BATT_OCV_REST_CURRENT_A			0.30f
#define BATT_OCV_REST_DVDT_V_S			0.00015f
#define BATT_OCV_REST_DRIFT_V			0.004f
#define BATT_OCV_REST_DWELL_S			90.0f
#define BATT_OCV_MIN_DV_CELL_V			0.10f
#define BATT_OCV_MIN_DQ_FRAC			0.05f
#define BATT_OCV_MAX_TRIP_S				7200.0f
#define BATT_OCV_LOAD_CURRENT_MIN_A		2.0f
#define BATT_OCV_LOAD_SETTLE_S			20.0f
#define BATT_OCV_LOAD_WEIGHT			0.20f
#define BATT_OCV_LOAD_REST_WEIGHT		0.50f

#define BATT_OCV_CHARGE_ABORT_V			0.05f

#define BATT_OCV_EE_SLOTS				28U
#define BATT_OCV_EE_MAGIC				0xB0C8U

#define BATT_OCV_INV_BIN_DV				((float)BATT_OCV_BINS / (BATT_OCV_LIION_VMAX - BATT_OCV_LIION_VMIN))

typedef struct {
	uint16_t q_cum[BATT_OCV_BINS];
	uint16_t wh_cum[BATT_OCV_BINS];
	float q_total;
	float wh_total;
	int16_t cells;
	BATTERY_TYPE type;
	bool valid;
} batt_ocv_curve_t;

static inline float batt_ocv_curve_q_total(const batt_ocv_curve_t *c) {
	return c ? c->q_total : 0.0f;
}

static inline float batt_ocv_curve_wh_total(const batt_ocv_curve_t *c) {
	return c ? c->wh_total : 0.0f;
}

typedef struct {
	float q[BATT_OCV_BINS];
	uint16_t p[BATT_OCV_BINS];
	float ah_config;
	float q_usable;
	uint16_t update_count;
	int16_t cells;
	BATTERY_TYPE type;
	bool initialized;
} batt_ocv_state_t;

typedef struct {
	float v_cell_filt;
	float dv_cell_dt;
	float rest_time_s;
	float rest_v_ref;
	float v_start_cell;
	float trip_ah;
	float trip_ah_comp;
	float trip_s;
	float trip_weight;
	float load_anchor_v;
	float load_ah;
	float load_ah_comp;
	float load_s;
	float load_i_filt;
	float load_v_filt;
	float load_stable_s;
	bool v_filt_valid;
	bool has_anchor;
	bool in_trip;
	bool rest_qualified;
	bool endpoint_done;
	bool load_anchor_valid;
	bool load_filt_valid;
} batt_ocv_collect_t;

typedef enum {
	BATT_OCV_EE_LOAD_EMPTY = 0,
	BATT_OCV_EE_LOAD_OK,
	BATT_OCV_EE_LOAD_MISMATCH,
} batt_ocv_ee_load_res_t;

bool batt_ocv_pack_supported(BATTERY_TYPE type, int cells, float si_battery_ah);
bool batt_ocv_init(batt_ocv_state_t *st, BATTERY_TYPE type, int cells, float si_battery_ah);
bool batt_ocv_observe_weighted(batt_ocv_state_t *st, float v_start_cell,
		float v_end_cell, float delta_ah, float weight);
static inline bool batt_ocv_observe(batt_ocv_state_t *st, float v_start_cell,
		float v_end_cell, float delta_ah) {
	return batt_ocv_observe_weighted(st, v_start_cell, v_end_cell, delta_ah, 1.0f);
}
float batt_ocv_export(const batt_ocv_state_t *st, bool enabled, batt_ocv_curve_t *out);
bool batt_ocv_eval_v(const batt_ocv_curve_t *c, BATTERY_TYPE type, int cells,
		float v_cell, float *ah_soc_out, float *wh_level_out, float *wh_rem_out);
bool batt_ocv_eval_soc(const batt_ocv_curve_t *c, BATTERY_TYPE type, int cells,
		float ah_soc, float ah_left, float *wh_level_out, float *wh_rem_out);

void batt_ocv_collect_reset(batt_ocv_collect_t *col);
bool batt_ocv_collect_step(batt_ocv_collect_t *col, batt_ocv_state_t *lrn,
		float v_in, float v_comp, bool comp_valid, float i_batt_tot, float delta_ah_net, float dt,
		bool meas_valid, bool fault_active);

bool batt_ocv_encode(const batt_ocv_state_t *st, bool enabled,
		uint16_t slots[BATT_OCV_EE_SLOTS]);
bool batt_ocv_encode_prior(BATTERY_TYPE type, int cells, float si_battery_ah,
		bool enabled, uint16_t slots[BATT_OCV_EE_SLOTS]);
void batt_ocv_set_encoded_enabled(uint16_t slots[BATT_OCV_EE_SLOTS], bool enabled);
uint16_t batt_ocv_get_encoded_seq(const uint16_t slots[BATT_OCV_EE_SLOTS]);
void batt_ocv_set_encoded_seq(uint16_t slots[BATT_OCV_EE_SLOTS], uint16_t seq);
bool batt_ocv_validate_encoded(const uint16_t slots[BATT_OCV_EE_SLOTS]);
batt_ocv_ee_load_res_t batt_ocv_decode(const uint16_t slots[BATT_OCV_EE_SLOTS],
		BATTERY_TYPE expected_type, int expected_cells, float expected_ah,
		batt_ocv_state_t *out_st, bool *out_enabled);

#endif /* BATT_OCV_H_ */
