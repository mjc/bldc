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

#if defined(__GNUC__) && !defined(__clang__) && !defined(NO_STM32)
#pragma GCC optimize ("Os")
#endif

#include "batt_ocv.h"
#include "batt_soc.h"
#include "crc.h"
#include "utils_math.h"
#include <math.h>
#include <string.h>

static const float BATT_OCV_BIN_DV = (BATT_OCV_LIION_VMAX - BATT_OCV_LIION_VMIN) / (float)BATT_OCV_BINS;

static float prior_bin_ah(BATTERY_TYPE type, float q_usable, int bin) {
	const float v0 = BATT_OCV_LIION_VMIN + (float)bin * BATT_OCV_BIN_DV;
	const float v1 = v0 + BATT_OCV_BIN_DV;
	float ds = batt_soc_ocv_to_soc(type, v1) - batt_soc_ocv_to_soc(type, v0);
	if (ds < 1e-4f) {
		ds = 1e-4f;
	}
	return ds * q_usable;
}

static float bin_conf(float p) {
	float conf = (1.0f - p) / (1.0f - BATT_OCV_PMIN);
	utils_truncate_number(&conf, 0.0f, 1.0f);
	return conf;
}

static float p_to_float(uint16_t p16) {
	return (float)p16 * (1.0f / 65535.0f);
}

static uint16_t float_to_p(float p) {
	utils_truncate_number(&p, BATT_OCV_PMIN, 1.0f);
	return (uint16_t)lroundf(p * 65535.0f);
}

static float bin_overlap(int i, float v_end, float v_start) {
	const float b0 = BATT_OCV_LIION_VMIN + (float)i * BATT_OCV_BIN_DV;
	const float b1 = b0 + BATT_OCV_BIN_DV;
	const float lo = (v_end > b0) ? v_end : b0;
	const float hi = (v_start < b1) ? v_start : b1;
	return (hi > lo) ? ((hi - lo) / BATT_OCV_BIN_DV) : 0.0f;
}

bool batt_ocv_pack_supported(BATTERY_TYPE type, int cells, float si_battery_ah) {
	return type == BATTERY_TYPE_LIION_3_0__4_2 && cells > 0 && cells <= 255 &&
			batt_soc_usable_ah(type, si_battery_ah) > 0.0f;
}

bool batt_ocv_init(batt_ocv_state_t *st, BATTERY_TYPE type, int cells, float si_battery_ah) {
	if (!st) {
		return false;
	}
	memset(st, 0, sizeof(*st));
	if (!batt_ocv_pack_supported(type, cells, si_battery_ah)) {
		return false;
	}
	const float q_usable = batt_soc_usable_ah(type, si_battery_ah);
	st->type = type;
	st->cells = (int16_t)cells;
	st->ah_config = si_battery_ah;
	st->q_usable = q_usable;
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		st->q[i] = prior_bin_ah(type, q_usable, i);
		st->p[i] = 65535U;
	}
	st->initialized = true;
	return true;
}

bool batt_ocv_observe_weighted(batt_ocv_state_t *st, float v_start_cell, float v_end_cell, float delta_ah, float weight) {
	if (!st || !st->initialized || !isfinite(v_start_cell) || !isfinite(v_end_cell) ||
			!isfinite(delta_ah) || !isfinite(weight) || weight <= 0.0f || weight > 1.0f || v_start_cell <= v_end_cell ||
			v_end_cell < (BATT_OCV_LIION_VMIN - 0.10f) ||
			v_start_cell > (BATT_OCV_LIION_VMAX + 0.05f) ||
			delta_ah < BATT_OCV_MIN_DQ_FRAC * st->q_usable) {
		return false;
	}
	utils_truncate_number(&v_start_cell, BATT_OCV_LIION_VMIN, BATT_OCV_LIION_VMAX);
	utils_truncate_number(&v_end_cell, BATT_OCV_LIION_VMIN, BATT_OCV_LIION_VMAX);
	if ((v_start_cell - v_end_cell) < BATT_OCV_MIN_DV_CELL_V) {
		return false;
	}

	float q_pred = 0.0f, q_prior = 0.0f, s_var = 0.0f;
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		const float f = bin_overlap(i, v_end_cell, v_start_cell);
		q_pred += f * st->q[i];
		q_prior += f * prior_bin_ah(st->type, st->q_usable, i);
		s_var += f * f * p_to_float(st->p[i]);
	}
	if (q_prior <= 1e-4f || delta_ah < 0.25f * q_prior || delta_ah > 1.35f * q_prior) {
		return false;
	}

	// Scalar measurement noise variance relative to unit bin prior variance.
	const float denom = s_var + 0.15f;
	const float innov = delta_ah - q_pred;
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		const float f = bin_overlap(i, v_end_cell, v_start_cell);
		if (f <= 0.0f) {
			continue;
		}
		const float p_old = p_to_float(st->p[i]);
		const float k = (weight * f * p_old) / denom;
		float q_new = st->q[i] + k * innov;
		const float q_min = 0.05f * prior_bin_ah(st->type, st->q_usable, i);
		if (q_new < q_min) {
			q_new = q_min;
		}
		st->q[i] = q_new;
		float p_new = (1.0f - k * f) * p_old;
		st->p[i] = float_to_p((p_new < BATT_OCV_PMIN) ? BATT_OCV_PMIN : p_new);
	}
	if (st->update_count < UINT16_MAX) {
		st->update_count++;
	}
	return true;
}

float batt_ocv_export(const batt_ocv_state_t *st, bool enabled, batt_ocv_curve_t *out) {
	if (out) {
		memset(out, 0, sizeof(*out));
	}
	if (!st || !st->initialized) {
		return 0.0f;
	}

	float conf_sum = 0.0f, q_obs = 0.0f, q_pri_obs = 0.0f;
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		float conf = bin_conf(p_to_float(st->p[i]));
		const float pri = prior_bin_ah(st->type, st->q_usable, i);
		conf_sum += conf;
		q_obs += conf * st->q[i];
		q_pri_obs += conf * pri;
	}
	const float cov = conf_sum / (float)BATT_OCV_BINS;
	float alpha = (q_pri_obs > 1e-4f) ? (q_obs / q_pri_obs) : 1.0f;
	utils_truncate_number(&alpha, 0.5f, 1.5f);

	if (out) {
		float q_tot = 0.0f, wh_tot = 0.0f;
		for (int i = 0; i < BATT_OCV_BINS; i++) {
			float conf = bin_conf(p_to_float(st->p[i]));
			const float pri = prior_bin_ah(st->type, st->q_usable, i);
			const float q_eff = conf * st->q[i] + (1.0f - conf) * (alpha * pri);
			const float b0 = BATT_OCV_LIION_VMIN + (float)i * BATT_OCV_BIN_DV;
			const float v_mid = (b0 + 0.5f * BATT_OCV_BIN_DV) * (float)st->cells;
			q_tot += q_eff;
			wh_tot += q_eff * v_mid;
		}
		out->q_total = q_tot;
		out->wh_total = wh_tot;
		if (q_tot > 0.0f && wh_tot > 0.0f) {
			float q_run = 0.0f, wh_run = 0.0f;
			uint16_t q_prev = 0U, wh_prev = 0U;
			for (int i = 0; i < BATT_OCV_BINS; i++) {
				const float conf = bin_conf(p_to_float(st->p[i]));
				const float pri = prior_bin_ah(st->type, st->q_usable, i);
				const float q_eff = conf * st->q[i] + (1.0f - conf) * (alpha * pri);
				const float b0 = BATT_OCV_LIION_VMIN + (float)i * BATT_OCV_BIN_DV;
				const float v_mid = (b0 + 0.5f * BATT_OCV_BIN_DV) * (float)st->cells;
				q_run += q_eff;
				wh_run += q_eff * v_mid;
				uint16_t qv = (i == BATT_OCV_BINS - 1) ? 65535U : (uint16_t)lroundf((q_run / q_tot) * 65535.0f);
				uint16_t whv = (i == BATT_OCV_BINS - 1) ? 65535U : (uint16_t)lroundf((wh_run / wh_tot) * 65535.0f);
				if (qv < q_prev) qv = q_prev;
				if (whv < wh_prev) whv = wh_prev;
				out->q_cum[i] = qv;
				out->wh_cum[i] = whv;
				q_prev = qv;
				wh_prev = whv;
			}
		}
		out->type = st->type;
		out->cells = (int16_t)st->cells;
		out->valid = enabled && (cov >= BATT_OCV_ACTIVE_MIN_COV) &&
				(q_tot > 0.0f) && (wh_tot > 0.0f);
	}
	return cov;
}

static bool curve_matches(const batt_ocv_curve_t *c, BATTERY_TYPE type, int cells) {
	return c && c->valid && c->type == type && (int)c->cells == cells &&
			c->q_total > 0.0f && c->wh_total > 0.0f &&
			c->q_cum[BATT_OCV_BINS - 1] > 0U && c->wh_cum[BATT_OCV_BINS - 1] > 0U;
}

bool batt_ocv_eval_v(const batt_ocv_curve_t *c, BATTERY_TYPE type, int cells,
		float v_cell, float *ah_soc_out, float *wh_level_out, float *wh_rem_out) {
	if (!curve_matches(c, type, cells) || !isfinite(v_cell)) {
		return false;
	}
	float pos = (v_cell - BATT_OCV_LIION_VMIN) * BATT_OCV_INV_BIN_DV;
	utils_truncate_number(&pos, 0.0f, (float)BATT_OCV_BINS);
	float q_norm, wh_norm;
	if (pos >= (float)BATT_OCV_BINS) {
		q_norm = 1.0f;
		wh_norm = 1.0f;
	} else {
		const int i = (int)pos;
		const float frac = pos - (float)i;
		const uint16_t q_lo = (i > 0) ? c->q_cum[i - 1] : 0U;
		const uint16_t wh_lo = (i > 0) ? c->wh_cum[i - 1] : 0U;
		q_norm = ((float)q_lo + frac * (float)(c->q_cum[i] - q_lo)) * (1.0f / 65535.0f);
		wh_norm = ((float)wh_lo + frac * (float)(c->wh_cum[i] - wh_lo)) * (1.0f / 65535.0f);
	}
	utils_truncate_number(&q_norm, 0.0f, 1.0f);
	utils_truncate_number(&wh_norm, 0.0f, 1.0f);
	if (ah_soc_out) {
		*ah_soc_out = q_norm;
	}
	if (wh_level_out) *wh_level_out = wh_norm;
	if (wh_rem_out) *wh_rem_out = wh_norm * c->wh_total;
	return true;
}

bool batt_ocv_eval_soc(const batt_ocv_curve_t *c, BATTERY_TYPE type, int cells,
		float ah_soc, float ah_left, float *wh_level_out, float *wh_rem_out) {
	if (!curve_matches(c, type, cells) || !isfinite(ah_soc) || !isfinite(ah_left)) {
		return false;
	}
	utils_truncate_number(&ah_soc, 0.0f, 1.0f);
	const float q_scaled = ah_soc * 65535.0f;
	const int q_floor = (int)q_scaled;
	const uint32_t q_ceil = (uint32_t)q_floor + ((q_scaled > (float)q_floor) ? 1U : 0U);
	int lo = 0, hi = BATT_OCV_BINS - 1;
	while (lo < hi) {
		const int mid = (lo + hi) >> 1;
		if ((uint32_t)c->q_cum[mid] < q_ceil) {
			lo = mid + 1;
		} else {
			hi = mid;
		}
	}
	const uint16_t q_lo = (lo > 0) ? c->q_cum[lo - 1] : 0U;
	const uint16_t wh_lo = (lo > 0) ? c->wh_cum[lo - 1] : 0U;
	const uint16_t dq = (c->q_cum[lo] > q_lo) ? (uint16_t)(c->q_cum[lo] - q_lo) : 0U;
	const float frac = (dq > 0U) ? ((q_scaled - (float)q_lo) / (float)dq) : 0.0f;
	float wh_norm = ((float)wh_lo + frac * (float)(c->wh_cum[lo] - wh_lo)) * (1.0f / 65535.0f);
	const float q_target = ah_soc * c->q_total;
	if (q_target > 1e-4f && ah_left >= 0.0f) wh_norm *= ah_left / q_target;
	utils_truncate_number(&wh_norm, 0.0f, 1.0f);
	if (wh_rem_out) *wh_rem_out = wh_norm * c->wh_total;
	if (wh_level_out) *wh_level_out = wh_norm;
	return true;
}

void batt_ocv_collect_reset(batt_ocv_collect_t *col) {
	if (col) {
		memset(col, 0, sizeof(*col));
	}
}

static void reset_rest(batt_ocv_collect_t *col) {
	col->rest_time_s = 0.0f;
	col->rest_v_ref = 0.0f;
	col->rest_qualified = false;
	col->endpoint_done = false;
}

static void abort_trip(batt_ocv_collect_t *col) {
	col->has_anchor = false;
	col->in_trip = false;
	col->trip_ah = 0.0f;
	col->trip_ah_comp = 0.0f;
	col->trip_s = 0.0f;
	col->trip_weight = 1.0f;
	col->load_anchor_v = 0.0f;
	col->load_ah = 0.0f;
	col->load_ah_comp = 0.0f;
	col->load_s = 0.0f;
	col->load_i_filt = 0.0f;
	col->load_v_filt = 0.0f;
	col->load_stable_s = 0.0f;
	col->load_anchor_valid = false;
	col->load_filt_valid = false;
}

static bool observe_steady_load(batt_ocv_collect_t *col, batt_ocv_state_t *lrn,
		float v_comp, bool comp_valid, float i_batt_tot, float delta_ah_net, float dt) {
	const float LOAD_VFILT_TAU_S = 4.0f;
	const float LOAD_IFILT_TAU_S = 2.0f;
	const float LOAD_CURRENT_TOL_A = 0.5f;
	const float LOAD_CURRENT_TOL_FRAC = 0.10f;
	if (col->load_anchor_valid && delta_ah_net > 0.0f) {
		const float y = delta_ah_net - col->load_ah_comp;
		const float t = col->load_ah + y;
		col->load_ah_comp = (t - col->load_ah) - y;
		col->load_ah = t;
		col->load_s += dt;
		if (!isfinite(col->load_ah)) col->load_anchor_valid = false;
	}
	const bool valid_discharge = comp_valid && isfinite(v_comp) && v_comp > 0.0f &&
			i_batt_tot >= BATT_OCV_LOAD_CURRENT_MIN_A && delta_ah_net > 0.0f && dt <= 1.0f;
	if (!valid_discharge) {
		col->load_stable_s = 0.0f;
		col->load_filt_valid = false;
		if (delta_ah_net < 0.0f || i_batt_tot < 0.0f) {
			col->load_anchor_valid = false;
			col->load_ah = col->load_ah_comp = col->load_s = 0.0f;
		}
		return false;
	}
	const float v_cell = v_comp / (float)lrn->cells;
	if (!col->load_filt_valid) {
		col->load_i_filt = i_batt_tot;
		col->load_v_filt = v_cell;
		col->load_filt_valid = true;
		col->load_stable_s = 0.0f;
	} else {
		const float current_ref = col->load_i_filt;
		const float tol_a = fmaxf(LOAD_CURRENT_TOL_A,
				fabsf(current_ref) * LOAD_CURRENT_TOL_FRAC);
		if (fabsf(i_batt_tot - current_ref) <= tol_a) col->load_stable_s += dt;
		else col->load_stable_s = 0.0f;
		col->load_i_filt += batt_soc_lp_alpha(LOAD_IFILT_TAU_S, dt) * (i_batt_tot - col->load_i_filt);
		col->load_v_filt += batt_soc_lp_alpha(LOAD_VFILT_TAU_S, dt) * (v_cell - col->load_v_filt);
	}
	if (col->load_stable_s < BATT_OCV_LOAD_SETTLE_S) return false;
	if (!col->load_anchor_valid) {
		col->load_anchor_v = col->load_v_filt;
		col->load_ah = col->load_ah_comp = col->load_s = 0.0f;
		col->load_anchor_valid = true;
		return false;
	}
	if (col->load_ah >= BATT_OCV_MIN_DQ_FRAC * lrn->q_usable &&
			(col->load_anchor_v - col->load_v_filt) >= BATT_OCV_MIN_DV_CELL_V - 1e-5f) {
		const bool emitted = batt_ocv_observe_weighted(lrn, col->load_anchor_v,
				col->load_v_filt, col->load_ah, BATT_OCV_LOAD_WEIGHT);
		col->load_anchor_v = col->load_v_filt;
		col->load_ah = col->load_ah_comp = col->load_s = 0.0f;
		if (col->has_anchor) {
			col->v_start_cell = col->load_v_filt;
			col->trip_ah = col->trip_ah_comp = col->trip_s = 0.0f;
			col->trip_weight = BATT_OCV_LOAD_REST_WEIGHT;
		}
		return emitted;
	}
	if (col->load_s > BATT_OCV_MAX_TRIP_S) {
		col->load_anchor_v = col->load_v_filt;
		col->load_ah = col->load_ah_comp = col->load_s = 0.0f;
	}
	return false;
}

bool batt_ocv_collect_step(batt_ocv_collect_t *col, batt_ocv_state_t *lrn,
		float v_in, float v_comp, bool comp_valid, float i_batt_tot, float delta_ah_net, float dt,
		bool meas_valid, bool fault_active) {
	if (!col || !lrn || !lrn->initialized || !isfinite(dt) || dt <= 0.0f) {
		return false;
	}
	if (!meas_valid || fault_active || !isfinite(v_in) || v_in <= 0.0f ||
			!isfinite(i_batt_tot) || !isfinite(delta_ah_net)) {
		abort_trip(col);
		reset_rest(col);
		col->v_filt_valid = false;
		return false;
	}

	(void)batt_soc_v_filt_step(&col->v_cell_filt, &col->dv_cell_dt,
			&col->v_filt_valid, v_in / (float)lrn->cells, 4.0f, dt);

	const bool idle = fabsf(i_batt_tot) < BATT_OCV_REST_CURRENT_A &&
			(fabsf(delta_ah_net) * 3600.0f) < (BATT_OCV_REST_CURRENT_A * dt);
	if (col->has_anchor && !idle) {
		col->in_trip = true;
	}
	if (col->has_anchor && col->in_trip) {
		const float y = delta_ah_net - col->trip_ah_comp;
		const float t = col->trip_ah + y;
		col->trip_ah_comp = (t - col->trip_ah) - y;
		col->trip_ah = t;
		col->trip_s += dt;
		if (col->trip_s > BATT_OCV_MAX_TRIP_S ||
				(col->v_cell_filt - col->v_start_cell) > BATT_OCV_CHARGE_ABORT_V) {
			// Drop trips that exceed max duration or rise above anchor (external charge).
			abort_trip(col);
		}
	}
	const bool load_emitted = observe_steady_load(col, lrn, v_comp, comp_valid, i_batt_tot, delta_ah_net, dt);

	if (!idle || dt > 1.0f) {
		reset_rest(col);
		return load_emitted;
	}

	// Reject rest if cell voltage drifts more than 4 mV from rest-start reference.
	if (col->rest_time_s <= 0.0f) {
		col->rest_v_ref = col->v_cell_filt;
	} else if (fabsf(col->v_cell_filt - col->rest_v_ref) > BATT_OCV_REST_DRIFT_V) {
		reset_rest(col);
		col->rest_v_ref = col->v_cell_filt;
		return false;
	}

	col->rest_time_s += dt;
	const bool qual = (col->rest_time_s >= BATT_OCV_REST_DWELL_S) &&
			(fabsf(col->dv_cell_dt) < BATT_OCV_REST_DVDT_V_S);
	col->rest_qualified = qual;
	if (!qual) {
		col->endpoint_done = false;
		return false;
	}

	bool emitted = false;
	if (!col->endpoint_done) {
		if (col->has_anchor && col->in_trip) {
			emitted = batt_ocv_observe_weighted(lrn, col->v_start_cell, col->v_cell_filt, col->trip_ah,
					(col->trip_weight > 0.0f) ? col->trip_weight : 1.0f);
		}
		col->v_start_cell = col->v_cell_filt;
		col->has_anchor = true;
		col->in_trip = false;
		col->trip_ah = 0.0f;
		col->trip_ah_comp = 0.0f;
		col->trip_s = 0.0f;
		col->trip_weight = 1.0f;
		col->load_anchor_v = col->v_cell_filt;
		col->load_anchor_valid = true;
		col->load_ah = col->load_ah_comp = col->load_s = 0.0f;
		col->load_stable_s = 0.0f;
		col->load_filt_valid = false;
		col->endpoint_done = true;
	} else if (col->has_anchor && !col->in_trip) {
		// Track slow resting drift (e.g., trickle charging) until departure.
		col->v_start_cell = col->v_cell_filt;
		col->load_anchor_v = col->v_cell_filt;
	}
	return emitted;
}

static uint32_t record_crc(const uint16_t slots[BATT_OCV_EE_SLOTS]) {
	return crc32_with_init((const uint8_t *)slots,
			(BATT_OCV_EE_SLOTS - 2U) * sizeof(uint16_t), 0U);
}

static void encode_slots(BATTERY_TYPE type, int cells, float ah_config,
		const batt_ocv_state_t *st, bool enabled, uint16_t slots[BATT_OCV_EE_SLOTS]) {
	const float q_usable = st ? st->q_usable : batt_soc_usable_ah(type, ah_config);
	memset(slots, 0, BATT_OCV_EE_SLOTS * sizeof(uint16_t));
	slots[0] = (uint16_t)(BATT_OCV_EE_MAGIC | (enabled ? 1U : 0U));
	slots[1] = (uint16_t)((((uint16_t)type & 0xFFU) << 8) | ((uint16_t)cells & 0xFFU));
	slots[2] = st ? st->update_count : 0U;
	uint32_t ah_u32;
	memcpy(&ah_u32, &ah_config, sizeof(ah_u32));
	slots[3] = (uint16_t)(ah_u32 & 0xFFFFU);
	slots[4] = (uint16_t)(ah_u32 >> 16);
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		float qn = st ? ((q_usable > 0.0f) ? (st->q[i] / (0.5f * q_usable)) : 0.0f)
				: (prior_bin_ah(type, q_usable, i) / (0.5f * q_usable));
		utils_truncate_number(&qn, 0.0f, 1.0f);
		const uint16_t q10 = (uint16_t)lroundf(qn * 1023.0f);
		float pf = st ? p_to_float(st->p[i]) : 1.0f;
		float pn = (pf - BATT_OCV_PMIN) / (1.0f - BATT_OCV_PMIN);
		utils_truncate_number(&pn, 0.0f, 1.0f);
		const uint16_t p6 = (uint16_t)lroundf(pn * 63.0f);
		slots[5 + i] = (uint16_t)((q10 << 6) | (p6 & 0x3FU));
	}
	const uint32_t crc = record_crc(slots);
	slots[26] = (uint16_t)(crc & 0xFFFFU);
	slots[27] = (uint16_t)(crc >> 16);
}

bool batt_ocv_encode(const batt_ocv_state_t *st, bool enabled,
		uint16_t slots[BATT_OCV_EE_SLOTS]) {
	if (!st || !st->initialized || !slots) return false;
	encode_slots(st->type, st->cells, st->ah_config, st, enabled, slots);
	return true;
}

bool batt_ocv_encode_prior(BATTERY_TYPE type, int cells, float si_battery_ah,
		bool enabled, uint16_t slots[BATT_OCV_EE_SLOTS]) {
	if (!slots || !batt_ocv_pack_supported(type, cells, si_battery_ah)) return false;
	encode_slots(type, cells, si_battery_ah, NULL, enabled, slots);
	return true;
}

void batt_ocv_set_encoded_enabled(uint16_t slots[BATT_OCV_EE_SLOTS], bool enabled) {
	if (!slots) return;
	slots[0] = (uint16_t)(BATT_OCV_EE_MAGIC | (enabled ? 1U : 0U));
	const uint32_t crc = record_crc(slots);
	slots[26] = (uint16_t)(crc & 0xFFFFU);
	slots[27] = (uint16_t)(crc >> 16);
}

uint16_t batt_ocv_get_encoded_seq(const uint16_t slots[BATT_OCV_EE_SLOTS]) {
	return slots ? slots[25] : 0U;
}

void batt_ocv_set_encoded_seq(uint16_t slots[BATT_OCV_EE_SLOTS], uint16_t seq) {
	if (!slots) return;
	slots[25] = seq;
	const uint32_t crc = record_crc(slots);
	slots[26] = (uint16_t)(crc & 0xFFFFU);
	slots[27] = (uint16_t)(crc >> 16);
}

bool batt_ocv_validate_encoded(const uint16_t slots[BATT_OCV_EE_SLOTS]) {
	return slots && (slots[0] & (uint16_t)~1U) == BATT_OCV_EE_MAGIC &&
			((uint32_t)slots[26] | ((uint32_t)slots[27] << 16)) == record_crc(slots);
}

batt_ocv_ee_load_res_t batt_ocv_decode(const uint16_t slots[BATT_OCV_EE_SLOTS],
		BATTERY_TYPE expected_type, int expected_cells, float expected_ah,
		batt_ocv_state_t *out_st, bool *out_enabled) {
	if (!slots || !out_st || (slots[0] & (uint16_t)~1U) != BATT_OCV_EE_MAGIC ||
			((uint32_t)slots[26] | ((uint32_t)slots[27] << 16)) != record_crc(slots)) {
		return BATT_OCV_EE_LOAD_EMPTY;
	}
	const BATTERY_TYPE type = (BATTERY_TYPE)((slots[1] >> 8) & 0xFFU);
	const int cells = (int)(slots[1] & 0xFFU);
	const uint32_t ah_u32 = (uint32_t)slots[3] | ((uint32_t)slots[4] << 16);
	float ah;
	memcpy(&ah, &ah_u32, sizeof(ah));
	if (!batt_ocv_pack_supported(type, cells, ah)) return BATT_OCV_EE_LOAD_EMPTY;
	if (type != expected_type || cells != expected_cells || fabsf(ah - expected_ah) > 1e-4f)
		return BATT_OCV_EE_LOAD_MISMATCH;
	if (!batt_ocv_init(out_st, type, cells, ah)) return BATT_OCV_EE_LOAD_MISMATCH;
	out_st->update_count = slots[2];
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		const uint16_t q10 = slots[5 + i] >> 6;
		const uint16_t p6 = slots[5 + i] & 0x3FU;
		out_st->q[i] = ((float)q10 * (0.5f / 1023.0f)) * out_st->q_usable;
		const float pf = BATT_OCV_PMIN + ((float)p6 / 63.0f) * (1.0f - BATT_OCV_PMIN);
		out_st->p[i] = float_to_p(pf);
	}
	if (out_enabled) *out_enabled = (slots[0] & 1U) != 0U;
	return BATT_OCV_EE_LOAD_OK;
}
