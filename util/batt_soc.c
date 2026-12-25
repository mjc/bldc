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

#include "batt_soc.h"
#include "utils_math.h"
#include <math.h>
#include <string.h>

float batt_soc_lp_alpha(float tau_s, float dt) {
	if (dt <= 0.0f) {
		return 0.0f;
	}
	const float x = dt / tau_s;
	return (x >= 10.0f) ? 1.0f : (1.0f - expf(-x));
}

float batt_soc_v_filt_step(float *v_filt, float *dv_dt, bool *valid,
		float v_cell, float tau_s, float dt) {
	if (!v_filt || !dv_dt || !valid || !isfinite(dt) || dt <= 0.0f) {
		return 0.0f;
	}
	if (!isfinite(v_cell) || v_cell <= 0.0f) {
		*valid = false;
		return 0.0f;
	}
	if (!*valid) {
		*v_filt = v_cell;
		*dv_dt = 0.0f;
		*valid = true;
		return 0.0f;
	}

	const float prev = *v_filt;
	const float alpha = batt_soc_lp_alpha(tau_s, dt);
	const float raw_dvdt = (v_cell - prev) / dt;
	*v_filt += alpha * (v_cell - prev);
	const float slope = (*v_filt - prev) / dt;
	*dv_dt += alpha * (slope - *dv_dt);
	return raw_dvdt;
}

batt_soc_policy_t batt_soc_chemistry_policy(BATTERY_TYPE type) {
	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2:
		return BATT_SOC_POLICY_FULL_HYBRID;
	case BATTERY_TYPE_LIIRON_2_6__3_6:
		return BATT_SOC_POLICY_KNEE_ONLY;
	default:
		return BATT_SOC_POLICY_VOLTAGE_ONLY;
	}
}

float batt_soc_usable_ah(BATTERY_TYPE type, float si_battery_ah) {
	if (!isfinite(si_battery_ah) || si_battery_ah <= 0.0f) {
		return 0.0f;
	}
	return (type == BATTERY_TYPE_LIION_3_0__4_2) ? (si_battery_ah * 0.85f) : si_battery_ah;
}

float batt_soc_pack_wh_tot(BATTERY_TYPE type, int cells, float si_battery_ah) {
	if (cells <= 0 || !isfinite(si_battery_ah) || si_battery_ah <= 0.0f) {
		return 0.0f;
	}
	float avg_v = 0.0f;
	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2:
		avg_v = ((3.2f + 4.2f) / 2.0f) * (float)cells;
		break;
	case BATTERY_TYPE_LIIRON_2_6__3_6:
		avg_v = ((2.8f + 3.6f) / 2.0f) * (float)cells;
		break;
	case BATTERY_TYPE_LEAD_ACID:
		avg_v = ((2.1f + 2.36f) / 2.0f) * (float)cells;
		break;
	default:
		return 0.0f;
	}
	return batt_soc_usable_ah(type, si_battery_ah) * avg_v;
}

float batt_soc_ocv_to_soc(BATTERY_TYPE type, float v_cell) {
	if (!isfinite(v_cell) || v_cell <= 0.0f) {
		return 0.0f;
	}
	float soc = 0.0f;
	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2:
		soc = utils_map(v_cell, 3.2f, 4.2f, 0.0f, 1.0f);
		soc = utils_batt_liion_norm_v_to_capacity(soc);
		break;
	case BATTERY_TYPE_LIIRON_2_6__3_6:
		soc = utils_map(v_cell, 2.6f, 3.6f, 0.0f, 1.0f);
		break;
	case BATTERY_TYPE_LEAD_ACID:
		soc = utils_map(v_cell, 2.1f, 2.36f, 0.0f, 1.0f);
		break;
	default:
		return 0.0f;
	}
	utils_truncate_number(&soc, 0.0f, 1.0f);
	return soc;
}

static float soc_to_v_cell(BATTERY_TYPE type, float soc) {
	utils_truncate_number(&soc, 0.0f, 1.0f);
	if (type == BATTERY_TYPE_LIIRON_2_6__3_6) {
		return 2.6f + soc * (3.6f - 2.6f);
	}
	if (type == BATTERY_TYPE_LEAD_ACID) {
		return 2.1f + soc * (2.36f - 2.1f);
	}
	if (type != BATTERY_TYPE_LIION_3_0__4_2) {
		return 0.0f;
	}
	// Invert monotonic Li-ion curve by 12-step bisection (~0.25 mV resolution).
	float lo = 3.2f, hi = 4.2f;
	for (int i = 0; i < 12; i++) {
		float mid = 0.5f * (lo + hi);
		if (batt_soc_ocv_to_soc(type, mid) < soc) {
			lo = mid;
		} else {
			hi = mid;
		}
	}
	return 0.5f * (lo + hi);
}

static float cell_v_min(BATTERY_TYPE type) {
	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2: return 3.2f;
	case BATTERY_TYPE_LIIRON_2_6__3_6: return 2.8f;
	case BATTERY_TYPE_LEAD_ACID: return 2.1f;
	default: return 0.0f;
	}
}

static float pack_wh_level(BATTERY_TYPE type, int cells, float si_battery_ah,
		float ah_left, float pack_v, float *wh_left) {
	const float wh_tot = batt_soc_pack_wh_tot(type, cells, si_battery_ah);
	if (wh_tot <= 0.0f) {
		if (wh_left) {
			*wh_left = 0.0f;
		}
		return 0.0f;
	}
	const float avg_v = 0.5f * (cell_v_min(type) * (float)cells + pack_v);
	float wh = ah_left * avg_v;
	utils_truncate_number(&wh, 0.0f, wh_tot);
	if (wh_left) {
		*wh_left = wh;
	}
	float level = wh / wh_tot;
	utils_truncate_number(&level, 0.0f, 1.0f);
	return level;
}

float batt_soc_level_from_soc(BATTERY_TYPE type, int cells, float si_battery_ah,
		float soc, float ah_left, float *wh_left) {
	if (!isfinite(soc) || !isfinite(ah_left) || ah_left <= 0.0f) {
		if (wh_left) {
			*wh_left = 0.0f;
		}
		return 0.0f;
	}
	const float v_pack = soc_to_v_cell(type, soc) * (float)cells;
	return pack_wh_level(type, cells, si_battery_ah, ah_left, v_pack, wh_left);
}

void batt_soc_init(batt_soc_state_t *st) {
	if (st) {
		memset(st, 0, sizeof(*st));
	}
}

void batt_soc_set_soc(batt_soc_state_t *st, float soc) {
	if (!st || !isfinite(soc) || st->ah_usable <= 0.0f) {
		return;
	}
	utils_truncate_number(&soc, 0.0f, 1.0f);
	st->soc = soc;
	st->ah_left = soc * st->ah_usable;
	st->ah_comp = 0.0f;
	st->rest_time_s = 0.0f;
	st->charge_time_s = 0.0f;
	st->initialized = true;
}

static void apply_ah_delta(batt_soc_state_t *st, float delta_ah_net) {
	if (!isfinite(delta_ah_net) || delta_ah_net == 0.0f) {
		return;
	}
	// Kahan compensated subtraction prevents float32 ULP stall at 100 Hz on large packs.
	const float y = -delta_ah_net - st->ah_comp;
	const float t = st->ah_left + y;
	st->ah_comp = (t - st->ah_left) - y;
	st->ah_left = t;
	if (!isfinite(st->ah_left) || st->ah_left <= 0.0f) {
		st->ah_left = 0.0f;
		if (!isfinite(st->ah_comp) || st->ah_comp > 0.0f) {
			st->ah_comp = 0.0f;
		}
	} else if (st->ah_left >= st->ah_usable) {
		st->ah_left = st->ah_usable;
		if (!isfinite(st->ah_comp) || st->ah_comp < 0.0f) {
			st->ah_comp = 0.0f;
		}
	}
	st->soc = st->ah_left / st->ah_usable;
	utils_truncate_number(&st->soc, 0.0f, 1.0f);
}

static void blend_soc_toward(batt_soc_state_t *st, float target, float alpha) {
	st->soc += alpha * (target - st->soc);
	utils_truncate_number(&st->soc, 0.0f, 1.0f);
	st->ah_left = st->soc * st->ah_usable;
	st->ah_comp = 0.0f;
}

static float ocv_to_soc_for_curve(const batt_ocv_curve_t *curve, BATTERY_TYPE type,
		int cells, float v_cell) {
	float soc = 0.0f;
	if (curve && batt_ocv_eval_v(curve, type, cells, v_cell, &soc, NULL, NULL)) {
		return soc;
	}
	return batt_soc_ocv_to_soc(type, v_cell);
}

static void batt_soc_step_impl(batt_soc_state_t *st, const batt_ocv_curve_t *curve,
		BATTERY_TYPE type, int cells, float si_battery_ah, float v_in,
		float i_batt_tot, float delta_ah_net, float dt) {
	if (!st || !isfinite(dt) || dt <= 0.0f) {
		return;
	}
	const batt_soc_policy_t pol = batt_soc_chemistry_policy(type);
	const bool use_curve = curve && curve->valid && curve->type == type &&
			(int)curve->cells == cells && batt_ocv_curve_q_total(curve) > 0.0f;
	const float usable = use_curve ? batt_ocv_curve_q_total(curve) :
			batt_soc_usable_ah(type, si_battery_ah);
	if (pol == BATT_SOC_POLICY_VOLTAGE_ONLY || cells <= 0 || usable <= 0.0f) {
		batt_soc_reset(st);
		return;
	}

	if (st->type != type || (int)st->cells != cells) {
		batt_soc_reset(st);
		st->type = type;
		st->cells = (int16_t)cells;
		st->ah_usable = usable;
	} else if (fabsf(usable - st->ah_usable) > 1e-6f) {
		st->ah_usable = usable;
		if (st->initialized) {
			st->ah_left = st->soc * usable;
			st->ah_comp = 0.0f;
		}
	}

	const bool v_ok = isfinite(v_in) && v_in > 0.0f;
	const bool i_ok = isfinite(i_batt_tot);
	float raw_dvdt = 0.0f;
	if (v_ok) {
		const float v_cell = v_in / (float)cells;
		raw_dvdt = batt_soc_v_filt_step(&st->v_cell_filt, &st->dv_cell_dt,
				&st->v_filt_valid, v_cell, BATT_SOC_REST_VFILT_TAU_S, dt);
	} else {
		(void)batt_soc_v_filt_step(&st->v_cell_filt, &st->dv_cell_dt,
				&st->v_filt_valid, NAN, BATT_SOC_REST_VFILT_TAU_S, dt);
		st->rest_time_s = 0.0f;
		st->charge_time_s = 0.0f;
	}

	if (!st->initialized) {
		if (!v_ok || !i_ok || fabsf(i_batt_tot) >= BATT_SOC_REST_CURRENT_THRESH_A) {
			st->boot_settle_s = 0.0f;
			st->v_filt_valid = false;
			return;
		}
		st->boot_settle_s += dt;
		if (st->boot_settle_s >= BATT_SOC_BOOT_SETTLE_S) {
			batt_soc_set_soc(st, ocv_to_soc_for_curve(curve, type, cells, st->v_cell_filt));
		}
		return;
	}

	apply_ah_delta(st, delta_ah_net);

	if (!v_ok || !i_ok || fabsf(i_batt_tot) >= BATT_SOC_REST_CURRENT_THRESH_A) {
		st->rest_time_s = 0.0f;
		st->charge_time_s = 0.0f;
		return;
	}

	const bool in_lfp_plateau = (pol == BATT_SOC_POLICY_KNEE_ONLY) &&
			(st->v_cell_filt >= BATT_SOC_LIFEPO4_PLAT_LOW_V) &&
			(st->v_cell_filt <= BATT_SOC_LIFEPO4_PLAT_HIGH_V);
	const float ocv_soc = ocv_to_soc_for_curve(curve, type, cells, st->v_cell_filt);
	(void)raw_dvdt;
	if (!in_lfp_plateau && st->dv_cell_dt > BATT_SOC_EXT_CHARGE_DVDT_V_CELL_S &&
			ocv_soc > st->soc + BATT_SOC_EXT_CHARGE_SOC_MARGIN) {
		st->rest_time_s = 0.0f;
		st->charge_time_s += dt;
		if (st->charge_time_s >= BATT_SOC_EXT_CHARGE_DWELL_S) {
			blend_soc_toward(st, ocv_soc, batt_soc_lp_alpha(BATT_SOC_EXT_CHARGE_TAU_S, dt));
		}
		return;
	}
	st->charge_time_s = 0.0f;

	if (fabsf(st->dv_cell_dt) < BATT_SOC_REST_DVDT_THRESH_V_CELL_S) {
		st->rest_time_s += dt;
		if (st->rest_time_s >= BATT_SOC_REST_DWELL_S && !in_lfp_plateau) {
			blend_soc_toward(st, ocv_soc, batt_soc_lp_alpha(BATT_SOC_REST_BLEND_TAU_S, dt));
		}
	} else {
		st->rest_time_s = 0.0f;
	}
}

float batt_soc_voltage_level_curve(const batt_ocv_curve_t *curve, BATTERY_TYPE type,
		int cells, float si_battery_ah, float v_in, float *wh_left) {
	float level = 0.0f, wh = 0.0f;
	if (curve && cells > 0 && isfinite(v_in) && v_in > 0.0f &&
			batt_ocv_eval_v(curve, type, cells, v_in / (float)cells, NULL, &level, &wh)) {
		if (wh_left) {
			*wh_left = wh;
		}
		return level;
	}
	if (cells <= 0 || !isfinite(si_battery_ah) || si_battery_ah <= 0.0f ||
			!isfinite(v_in) || v_in <= 0.0f) {
		if (wh_left) {
			*wh_left = 0.0f;
		}
		return 0.0f;
	}
	const float soc = batt_soc_ocv_to_soc(type, v_in / (float)cells);
	const float ah_left = soc * batt_soc_usable_ah(type, si_battery_ah);
	return pack_wh_level(type, cells, si_battery_ah, ah_left, v_in, wh_left);
}

void batt_soc_step_curve(batt_soc_state_t *st, const batt_ocv_curve_t *curve,
		BATTERY_TYPE type, int cells, float si_battery_ah, float v_in,
		float i_batt_tot, float delta_ah_net, float dt) {
	batt_soc_step_impl(st, curve, type, cells, si_battery_ah, v_in, i_batt_tot,
			delta_ah_net, dt);
}

float batt_soc_get_level_curve(const batt_ocv_curve_t *curve, const batt_soc_state_t *st,
		BATTERY_TYPE type, int cells, float si_battery_ah, float v_in, float *wh_left) {
	if (st && st->initialized && st->type == type && st->cells == cells &&
			st->ah_usable > 0.0f &&
			batt_soc_chemistry_policy(type) != BATT_SOC_POLICY_VOLTAGE_ONLY) {
		float level = 0.0f, wh = 0.0f;
		if (curve && batt_ocv_eval_soc(curve, type, cells, st->soc, st->ah_left, &level, &wh)) {
			if (wh_left) {
				*wh_left = wh;
			}
			return level;
		}
		return batt_soc_level_from_soc(type, cells, si_battery_ah, st->soc, st->ah_left, wh_left);
	}
	return batt_soc_voltage_level_curve(curve, type, cells, si_battery_ah, v_in, wh_left);
}
