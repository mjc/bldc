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

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os")
#endif

#include "batt_soc.h"
#include "utils_math.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

typedef struct {
	float v_cell;
	float soc;
} ocv_point_t;

// Typical resting LiFePO4 (25 C) open-circuit voltage curve across 2.60-3.60 V/cell.
static const ocv_point_t m_lifepo4_ocv_table[] = {
	{ 2.60f, 0.00f },
	{ 2.80f, 0.02f },
	{ 3.00f, 0.05f },
	{ 3.10f, 0.10f },
	{ 3.20f, 0.20f },
	{ 3.25f, 0.30f },
	{ 3.28f, 0.40f },
	{ 3.30f, 0.50f },
	{ 3.31f, 0.60f },
	{ 3.32f, 0.70f },
	{ 3.33f, 0.80f },
	{ 3.35f, 0.90f },
	{ 3.40f, 0.95f },
	{ 3.60f, 1.00f },
};

static float clamp_unit(float x) {
	if (!isfinite(x)) {
		return 0.0f;
	}
	utils_truncate_number(&x, 0.0f, 1.0f);
	return x;
}

static float interp_ocv_table(const ocv_point_t *pts, size_t count, float v_cell) {
	if (count == 0 || !isfinite(v_cell)) {
		return 0.0f;
	}
	if (v_cell <= pts[0].v_cell) {
		return pts[0].soc;
	}
	if (v_cell >= pts[count - 1].v_cell) {
		return pts[count - 1].soc;
	}

	for (size_t i = 0; i + 1 < count; i++) {
		if (v_cell <= pts[i + 1].v_cell) {
			float dv = pts[i + 1].v_cell - pts[i].v_cell;
			if (dv <= 0.0f) {
				return pts[i].soc;
			}
			float t = (v_cell - pts[i].v_cell) / dv;
			return pts[i].soc + t * (pts[i + 1].soc - pts[i].soc);
		}
	}

	return pts[count - 1].soc;
}

float batt_soc_ocv_to_soc(BATTERY_TYPE type, float v_cell) {
	if (!isfinite(v_cell)) {
		return 0.0f;
	}

	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2: {
		if (v_cell <= 3.2f) {
			return 0.0f;
		}
		if (v_cell >= 4.2f) {
			return 1.0f;
		}
		float norm_v = utils_map(v_cell, 3.2f, 4.2f, 0.0f, 1.0f);
		return clamp_unit(utils_batt_liion_norm_v_to_capacity(norm_v));
	}

	case BATTERY_TYPE_LIIRON_2_6__3_6: {
		const size_t n = sizeof(m_lifepo4_ocv_table) / sizeof(m_lifepo4_ocv_table[0]);
		return clamp_unit(interp_ocv_table(m_lifepo4_ocv_table, n, v_cell));
	}

	case BATTERY_TYPE_LEAD_ACID: {
		if (v_cell <= 2.1f) {
			return 0.0f;
		}
		if (v_cell >= 2.36f) {
			return 1.0f;
		}
		return clamp_unit(utils_map(v_cell, 2.1f, 2.36f, 0.0f, 1.0f));
	}

	default:
		return 0.0f;
	}
}

static float batt_soc_usable_ah(BATTERY_TYPE type, float si_battery_ah) {
	if (!isfinite(si_battery_ah) || si_battery_ah <= 0.0f) {
		return 0.0f;
	}

	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2:
		// 0.85 matches the 3.2-4.2 V/cell usable window of the Li-Ion curve.
		return si_battery_ah * 0.85f;

	case BATTERY_TYPE_LIIRON_2_6__3_6:
	case BATTERY_TYPE_LEAD_ACID:
		return si_battery_ah;

	default:
		return 0.0f;
	}
}

static bool batt_soc_wh_voltage_window(BATTERY_TYPE type, float *v_min_cell, float *v_max_cell) {
	switch (type) {
	case BATTERY_TYPE_LIION_3_0__4_2:
		*v_min_cell = 3.2f;
		*v_max_cell = 4.2f;
		return true;

	case BATTERY_TYPE_LIIRON_2_6__3_6:
		*v_min_cell = 2.8f;
		*v_max_cell = 3.6f;
		return true;

	case BATTERY_TYPE_LEAD_ACID:
		*v_min_cell = 2.1f;
		*v_max_cell = 2.36f;
		return true;

	default:
		return false;
	}
}

float batt_soc_voltage_level(BATTERY_TYPE type, int cells, float si_battery_ah,
		float v_in, float *wh_left) {
	if (cells <= 0 || !isfinite(v_in)) {
		if (wh_left) {
			*wh_left = 0.0f;
		}
		return 0.0f;
	}

	float v_min_cell = 0.0f;
	float v_max_cell = 0.0f;
	if (!batt_soc_wh_voltage_window(type, &v_min_cell, &v_max_cell)) {
		if (wh_left) {
			*wh_left = 0.0f;
		}
		return 0.0f;
	}

	const float v_cell = v_in / (float)cells;
	const float soc = batt_soc_ocv_to_soc(type, v_cell);
	float v_cell_wh = v_cell;
	utils_truncate_number(&v_cell_wh, v_min_cell, v_max_cell);

	const float v_avg_cell = (v_min_cell + v_max_cell) * 0.5f;
	const float v_left_cell = (v_min_cell + v_cell_wh) * 0.5f;
	const float level = soc * (v_left_cell / v_avg_cell);

	if (wh_left) {
		const float ah_usable = batt_soc_usable_ah(type, si_battery_ah);
		const float wh = soc * ah_usable * (v_left_cell * (float)cells);
		*wh_left = (wh > 0.0f) ? (isfinite(wh) ? wh : FLT_MAX) : 0.0f;
	}

	return level;
}
