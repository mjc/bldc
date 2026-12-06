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

#include "batt_esr.h"
#include "ema.h"
#include "utils_math.h"
#include <math.h>
#include <string.h>

float batt_esr_max_ohm(int cells) {
	if (cells > 0) {
		return BATT_ESR_MAX_OHM_PER_CELL * (float)cells;
	}
	return 1.0f;
}

static float max_comp_delta_v(int cells) {
	if (cells > 0) {
		return BATT_ESR_MAX_COMP_V_PER_CELL * (float)cells;
	}
	return 5.0f;
}

void batt_esr_init(batt_esr_state_t *st) {
	if (!st) {
		return;
	}
	memset(st, 0, sizeof(*st));
	st->residual_ema = 1.0f;
}

void batt_esr_reset(batt_esr_state_t *st) {
	if (!st) {
		return;
	}
	st->r_esr_ohm = 0.0f;
	st->update_count = 0;
	st->dv_hp = 0.0f;
	st->di_hp = 0.0f;
	st->residual_ema = 1.0f;
	st->good_time_s = 0.0f;
	st->idle_s = 0.0f;
	st->confidence = 0.0f;
	st->holdoff_s = 0.0f;
	st->learn_dt_accum = 0.0f;
	st->can_comp_hold_s = 0.0f;
	st->rebase_pending = false;
	st->has_aligned_vcomp = false;
	st->meas_valid = false;
	st->compensated = false;
	st->status_flags = BATT_ESR_STATUS_NONE;
	st->initialized = false;
}

void batt_esr_invalidate_pack(batt_esr_state_t *st) {
	if (!st) {
		return;
	}
	batt_esr_reset(st);
	st->override_enabled = false;
	st->r_override_ohm = 0.0f;
}

void batt_esr_apply_ctrl(batt_esr_state_t *st, batt_esr_ctrl_sync_t *cur,
		const batt_esr_ctrl_sync_t *next) {
	if (!st || !cur || !next) {
		return;
	}
	if (next->invalidate_gen != cur->invalidate_gen) {
		batt_esr_invalidate_pack(st);
		cur->invalidate_gen = next->invalidate_gen;
		cur->override_enabled = false;
		cur->r_override_ohm = 0.0f;
	}
	if (next->reset_gen != cur->reset_gen) {
		batt_esr_reset(st);
		cur->reset_gen = next->reset_gen;
	}
	if (next->override_gen != cur->override_gen ||
			next->override_enabled != cur->override_enabled ||
			next->r_override_ohm != cur->r_override_ohm) {
		batt_esr_set_override(st, next->override_enabled, next->r_override_ohm);
		cur->override_enabled = next->override_enabled;
		cur->r_override_ohm = next->r_override_ohm;
		cur->override_gen = next->override_gen;
	}
}

void batt_esr_notify_discontinuity(batt_esr_state_t *st, float v_in, float i_batt) {
	if (!st || !isfinite(v_in) || !isfinite(i_batt)) {
		return;
	}
	if (st->initialized) {
		st->v_fast = v_in;
		st->v_slow = v_in;
		st->i_fast = i_batt;
		st->i_slow = i_batt;
	}
	st->dv_hp = 0.0f;
	st->di_hp = 0.0f;
	st->learn_dt_accum = 0.0f;
	st->can_comp_hold_s = 0.0f;
	st->has_aligned_vcomp = false;
	st->holdoff_s = BATT_ESR_TAU_SLOW_S * 0.5f;
	st->rebase_pending = true;
}

void batt_esr_set_override(batt_esr_state_t *st, bool enable, float r_ohm) {
	if (!st) {
		return;
	}
	st->override_enabled = enable;
	if (enable && isfinite(r_ohm) && r_ohm >= 0.0f) {
		st->r_override_ohm = (r_ohm == 0.0f) ? 0.0f : r_ohm;
	} else if (enable) {
		st->r_override_ohm = 0.0f;
	}
	st->has_aligned_vcomp = false;
	st->can_comp_hold_s = 0.0f;
}

float batt_esr_get_resistance(const batt_esr_state_t *st) {
	if (!st) {
		return 0.0f;
	}
	return st->override_enabled ? st->r_override_ohm : st->r_esr_ohm;
}

float batt_esr_get_confidence(const batt_esr_state_t *st) {
	if (!st) {
		return 0.0f;
	}
	if (st->override_enabled) {
		return 1.0f;
	}
	return st->confidence;
}

float batt_esr_compute_vcomp(const batt_esr_state_t *st, float v_in, float i_batt, int cells) {
	if (!isfinite(v_in) || v_in < 0.0f) {
		return 0.0f;
	}
	if (!st || !isfinite(i_batt)) {
		return v_in;
	}

	float r_use = batt_esr_get_resistance(st);
	utils_truncate_number(&r_use, 0.0f, batt_esr_max_ohm(cells));
	if (!st->override_enabled) {
		float conf = st->confidence;
		utils_truncate_number(&conf, 0.0f, 1.0f);
		r_use *= conf;
	}

	float delta_v = i_batt * r_use;
	const float delta_max = max_comp_delta_v(cells);
	utils_truncate_number(&delta_v, -delta_max, delta_max);

	float v_comp = v_in + delta_v;
	if (v_comp < 0.0f) {
		v_comp = 0.0f;
	} else if (!isfinite(v_comp)) {
		v_comp = v_in;
	}
	return v_comp;
}

static void update_esr_confidence(batt_esr_state_t *st, float dv_hp, float di_hp,
		float r_next, int cells, float learn_dt) {
	const float pred_dv = -r_next * di_hp;
	const float abs_dv = fabsf(dv_hp);
	const float dv_floor = (cells > 0) ? (0.025f * (float)cells) : 0.25f;
	const float denom = (abs_dv > dv_floor) ? abs_dv : dv_floor;
	float rel_err = fabsf(dv_hp - pred_dv) / denom;
	utils_truncate_number(&rel_err, 0.0f, 1.0f);

	if (-dv_hp * di_hp > 0.0f) {
		st->good_time_s += learn_dt;
		if (st->good_time_s > BATT_ESR_CONF_TIME_S) {
			st->good_time_s = BATT_ESR_CONF_TIME_S;
		}
		const float alpha_res = ema_alpha_tau(BATT_ESR_CONF_RES_TAU_S, learn_dt);
		ema_step(&st->residual_ema, rel_err, alpha_res);
		float fit = 1.0f - st->residual_ema;
		utils_truncate_number(&fit, 0.0f, 1.0f);
		float hist = st->good_time_s / BATT_ESR_CONF_TIME_S;
		utils_truncate_number(&hist, 0.0f, 1.0f);
		st->confidence = fit * hist;
	} else {
		const float alpha_bad = ema_alpha_tau(BATT_ESR_CONF_DECAY_TAU_S, learn_dt);
		ema_step(&st->residual_ema, 1.0f, alpha_bad);
		st->good_time_s *= (1.0f - alpha_bad);
		st->confidence *= (1.0f - alpha_bad);
		if (st->confidence < 0.01f) {
			st->confidence = 0.0f;
		}
	}
}

static void decay_esr_idle_confidence(batt_esr_state_t *st, float dt) {
	if (st->override_enabled || st->confidence <= 0.0f || dt <= 0.0f) {
		return;
	}
	st->idle_s += dt;
	if (st->idle_s > BATT_ESR_CONF_IDLE_GRACE_S) {
		float step_dt = dt;
		utils_truncate_number(&step_dt, 0.001f, 10.0f);
		float alpha_idle = ema_alpha_tau(BATT_ESR_CONF_IDLE_TAU_S, step_dt);
		st->good_time_s *= (1.0f - alpha_idle);
		st->confidence *= (1.0f - alpha_idle);
		if (st->confidence < 0.01f) {
			st->confidence = 0.0f;
			st->good_time_s = 0.0f;
		}
	}
}

float batt_esr_step_synced(batt_esr_state_t *st, float v_in, float i_batt, int cells, float dt,
		bool can_mode, bool pack_complete, bool learn_sample_ready, bool can_starved) {
	const bool v_valid = isfinite(v_in) && v_in > 0.0f;
	if (!st) {
		return v_valid ? v_in : 0.0f;
	}

	uint32_t flags = BATT_ESR_STATUS_NONE;
	if (can_starved) {
		flags |= BATT_ESR_STATUS_LEARNING_STARVED;
	}

	const bool dt_valid = isfinite(dt) && dt > 0.0f;

	// Never freeze stale compensation when voltage or current becomes invalid, and mark filters
	// for rebase so post-gap recovery never differentiates pre-gap vs post-gap measurements.
	if (!v_valid) {
		if (dt_valid) {
			decay_esr_idle_confidence(st, dt);
		}
		st->meas_valid = false;
		st->compensated = false;
		st->has_aligned_vcomp = false;
		st->can_comp_hold_s = 0.0f;
		st->dv_hp = 0.0f;
		st->di_hp = 0.0f;
		st->learn_dt_accum = 0.0f;
		st->rebase_pending = true;
		st->status_flags = flags | BATT_ESR_STATUS_INVALID_VOLTAGE | BATT_ESR_STATUS_UNCOMPENSATED;
		return 0.0f;
	}

	const bool i_valid = isfinite(i_batt);
	if (!i_valid || !dt_valid) {
		if (dt_valid) {
			decay_esr_idle_confidence(st, dt);
		}
		st->meas_valid = true;
		st->compensated = false;
		st->has_aligned_vcomp = false;
		st->can_comp_hold_s = 0.0f;
		st->dv_hp = 0.0f;
		st->di_hp = 0.0f;
		st->learn_dt_accum = 0.0f;
		st->rebase_pending = true;
		st->v_comp = v_in;
		st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_UNCOMPENSATED;
		return v_in;
	}

	// Suspend automatic adaptation whenever configured remote pack telemetry is incomplete.
	const bool can_learn_allowed = !can_mode || pack_complete;
	if (!can_learn_allowed) {
		decay_esr_idle_confidence(st, dt);
		st->dv_hp = 0.0f;
		st->di_hp = 0.0f;
		st->learn_dt_accum = 0.0f;
		st->has_aligned_vcomp = false;
		st->can_comp_hold_s = 0.0f;
		st->rebase_pending = true;
		st->meas_valid = true;
		st->compensated = false;
		st->v_comp = v_in;
		st->status_flags = flags | BATT_ESR_STATUS_VALID |
				BATT_ESR_STATUS_DEGRADED | BATT_ESR_STATUS_UNCOMPENSATED;
		return v_in;
	}

	if (!st->initialized) {
		st->v_fast = v_in;
		st->v_slow = v_in;
		st->i_fast = i_batt;
		st->i_slow = i_batt;
		st->dv_hp = 0.0f;
		st->di_hp = 0.0f;
		st->learn_dt_accum = 0.0f;
		st->initialized = true;
		if (!can_mode || learn_sample_ready) {
			st->rebase_pending = false;
		}
	} else if (st->holdoff_s > 0.0f) {
		st->holdoff_s -= dt;
		if (st->holdoff_s < 0.0f) {
			st->holdoff_s = 0.0f;
		}
		st->learn_dt_accum = 0.0f;
		if (!can_mode || learn_sample_ready) {
			st->v_fast = v_in;
			st->v_slow = v_in;
			st->i_fast = i_batt;
			st->i_slow = i_batt;
			st->rebase_pending = false;
		}
	} else if (st->rebase_pending) {
		if (!can_mode || learn_sample_ready) {
			st->v_fast = v_in;
			st->v_slow = v_in;
			st->i_fast = i_batt;
			st->i_slow = i_batt;
			st->dv_hp = 0.0f;
			st->di_hp = 0.0f;
			st->learn_dt_accum = 0.0f;
			st->rebase_pending = false;
		} else {
			decay_esr_idle_confidence(st, dt);
		}
	} else {
		float dt_math = dt;
		utils_truncate_number(&dt_math, 0.001f, 0.2f);
		float learn_dt = dt_math;
		bool run_learn = true;
		float tau_fast = BATT_ESR_TAU_FAST_S;
		float tau_slow = BATT_ESR_TAU_SLOW_S;

		if (can_mode) {
			st->learn_dt_accum += dt;
			if (st->learn_dt_accum > BATT_ESR_CAN_TAU_SLOW_S) {
				st->learn_dt_accum = BATT_ESR_CAN_TAU_SLOW_S;
			}
			if (learn_sample_ready) {
				learn_dt = st->learn_dt_accum;
				utils_truncate_number(&learn_dt, 0.01f, BATT_ESR_CAN_TAU_SLOW_S);
				st->learn_dt_accum = 0.0f;
				tau_fast = BATT_ESR_CAN_TAU_FAST_S;
				tau_slow = BATT_ESR_CAN_TAU_SLOW_S;
			} else {
				run_learn = false;
			}
		} else {
			st->learn_dt_accum = 0.0f;
		}

		if (run_learn) {
			// In CAN mode, learn_dt can reach BATT_ESR_CAN_TAU_SLOW_S (2.0 s), where the
			// second-order Taylor ema_alpha_tau() would saturate both fast and slow alphas at 0.375.
			const float alpha_fast = can_mode ?
					(1.0f - expf(-learn_dt / tau_fast)) :
					ema_alpha_tau(tau_fast, learn_dt);
			const float alpha_slow = can_mode ?
					(1.0f - expf(-learn_dt / tau_slow)) :
					ema_alpha_tau(tau_slow, learn_dt);

			ema_step(&st->v_fast, v_in, alpha_fast);
			ema_step(&st->v_slow, v_in, alpha_slow);
			ema_step(&st->i_fast, i_batt, alpha_fast);
			ema_step(&st->i_slow, i_batt, alpha_slow);

			st->dv_hp = st->v_fast - st->v_slow;
			st->di_hp = st->i_fast - st->i_slow;

			if (!st->override_enabled && fabsf(st->di_hp) >= BATT_ESR_CURRENT_THRESH_A) {
				const float eps = BATT_ESR_CURRENT_THRESH_A * BATT_ESR_CURRENT_THRESH_A;
				const float err = -st->dv_hp - st->r_esr_ohm * st->di_hp;
				float rate = BATT_ESR_ADAPT_RATE_HZ * learn_dt;
				if (rate > 0.5f) {
					rate = 0.5f;
				}
				const float denom = st->di_hp * st->di_hp + eps;
				float r_next = st->r_esr_ohm + rate * (err * st->di_hp) / denom;
				if (isfinite(r_next)) {
					utils_truncate_number(&r_next, 0.0f, batt_esr_max_ohm(cells));
					update_esr_confidence(st, st->dv_hp, st->di_hp, r_next, cells, learn_dt);
					st->r_esr_ohm = r_next;
					st->idle_s = 0.0f;
					st->update_count++;
				}
			} else {
				decay_esr_idle_confidence(st, dt);
			}
		} else {
			decay_esr_idle_confidence(st, dt);
		}
	}

	float r_eff = batt_esr_get_resistance(st);
	utils_truncate_number(&r_eff, 0.0f, batt_esr_max_ohm(cells));
	if (!st->override_enabled) {
		float conf = st->confidence;
		utils_truncate_number(&conf, 0.0f, 1.0f);
		r_eff *= conf;
	}
	const bool comp_active = r_eff > 0.0f;

	float v_comp = v_in;
	st->meas_valid = true;

	if (!can_mode) {
		if (comp_active) {
			v_comp = batt_esr_compute_vcomp(st, v_in, i_batt, cells);
			st->compensated = true;
			st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_COMPENSATED;
		} else {
			st->compensated = false;
			st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_UNCOMPENSATED;
		}
	} else if (learn_sample_ready) {
		if (comp_active) {
			// In CAN mode, compute compensation only from time-aligned V/I snapshots.
			v_comp = batt_esr_compute_vcomp(st, v_in, i_batt, cells);
			st->v_comp_aligned = v_comp;
			st->has_aligned_vcomp = true;
			st->can_comp_hold_s = 0.0f;
			st->compensated = true;
			st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_COMPENSATED;
		} else {
			st->has_aligned_vcomp = false;
			st->can_comp_hold_s = 0.0f;
			st->compensated = false;
			st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_UNCOMPENSATED;
		}
	} else if (!comp_active) {
		st->has_aligned_vcomp = false;
		st->can_comp_hold_s = 0.0f;
		st->compensated = false;
		st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_UNCOMPENSATED;
	} else {
		st->can_comp_hold_s += dt;
		if (st->has_aligned_vcomp && st->can_comp_hold_s <= BATT_ESR_CAN_COMP_HOLD_MAX_S) {
			v_comp = st->v_comp_aligned;
			st->compensated = true;
			st->status_flags = flags | BATT_ESR_STATUS_VALID | BATT_ESR_STATUS_COMPENSATED;
		} else {
			v_comp = v_in;
			st->has_aligned_vcomp = false;
			st->compensated = false;
			st->status_flags = flags | BATT_ESR_STATUS_VALID |
					BATT_ESR_STATUS_DEGRADED | BATT_ESR_STATUS_UNCOMPENSATED;
		}
	}

	st->v_comp = v_comp;
	return v_comp;
}

float batt_esr_step(batt_esr_state_t *st, float v_in, float i_batt, int cells, float dt) {
	return batt_esr_step_synced(st, v_in, i_batt, cells, dt, false, true, true, false);
}
