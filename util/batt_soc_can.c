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

#include "batt_soc_can.h"
#include <math.h>
#include <string.h>

bool batt_soc_can_peer_compatible(bool has_fresh_msg5, float v_peer, float v_local) {
	if (!isfinite(v_local) || v_local <= 5.0f) {
		return false;
	}
	if (!has_fresh_msg5) {
		// Standard VESC CAN status masks omit STATUS_5 unless explicitly enabled; admit
		// matching mc_interface_get_setup_values() until voltage telemetry says otherwise.
		return true;
	}
	if (!isfinite(v_peer)) {
		return false;
	}
	const float diff = fabsf(v_peer - v_local);
	const float tol = fmaxf(4.0f, 0.12f * v_local);
	return diff <= tol;
}

static batt_soc_can_slot_t *find_or_alloc_slot(batt_soc_can_state_t *st, int id,
		batt_soc_can_result_t *res) {
	batt_soc_can_slot_t *free_slot = NULL;
	batt_soc_can_slot_t *inactive_slot = NULL;

	for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
		if (st->slots[i].id == id) {
			return &st->slots[i];
		}
		if (st->slots[i].id < 0 && !free_slot) {
			free_slot = &st->slots[i];
		} else if (!st->slots[i].active && !inactive_slot) {
			inactive_slot = &st->slots[i];
		}
	}

	batt_soc_can_slot_t *chosen = free_slot ? free_slot : inactive_slot;
	if (chosen) {
		if (chosen->has_msg4 && res) {
			res->peer_set_changed = true;
		}
		chosen->id = id;
		chosen->active = false;
		chosen->has_msg4 = false;
		chosen->has_msg4_rx_time = false;
		chosen->msg4_updated = false;
		chosen->last_msg4_rx_time = 0U;
		chosen->last_msg4_age_s = 0.0f;
	}
	return chosen;
}

void batt_soc_can_init(batt_soc_can_state_t *st) {
	if (!st) {
		return;
	}
	for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
		st->slots[i].id = -1;
		st->slots[i].active = false;
		st->slots[i].has_msg4 = false;
		st->slots[i].has_msg4_rx_time = false;
		st->slots[i].msg4_updated = false;
		st->slots[i].last_msg4_rx_time = 0U;
		st->slots[i].last_msg4_age_s = 0.0f;
	}
	st->unaligned_s = 0.0f;
}

static bool peer_input_usable(const batt_soc_can_peer_input_t *p) {
	if (!p || p->id < 0 || p->id > BATT_SOC_CAN_MAX_ID ||
			!p->msg4_fresh || !isfinite(p->current_in)) {
		return false;
	}
	if (!isfinite(p->msg4_age_s) || p->msg4_age_s < 0.0f ||
			p->msg4_age_s > BATT_SOC_CAN_COMP_FRESH_S) {
		return false;
	}
	return true;
}

batt_soc_can_result_t batt_soc_can_step(batt_soc_can_state_t *st,
		const batt_soc_can_peer_input_t *peers, size_t peer_count, float dt) {
	batt_soc_can_result_t res = {
		0.0f,
		0,
		false,
		false,
		false,
	};
	if (!st) {
		return res;
	}

	// Clear active on slots absent from this tick's valid input set so a full
	// table can immediately admit a replacement peer without dropping a tick.
	for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
		if (st->slots[i].id < 0) {
			continue;
		}
		bool present = false;
		for (size_t j = 0; j < peer_count && peers != NULL; j++) {
			if (peers[j].id == st->slots[i].id && peer_input_usable(&peers[j])) {
				present = true;
				break;
			}
		}
		if (!present) {
			st->slots[i].active = false;
		}
	}

	bool seen_slot[BATT_SOC_CAN_MAX_PEERS] = {false};

	for (size_t i = 0; i < peer_count && peers != NULL; i++) {
		const batt_soc_can_peer_input_t *p = &peers[i];
		if (!peer_input_usable(p)) {
			continue;
		}

		batt_soc_can_slot_t *slot = find_or_alloc_slot(st, p->id, &res);
		if (!slot) {
			continue;
		}

		const size_t slot_idx = (size_t)(slot - st->slots);
		if (seen_slot[slot_idx]) {
			continue;
		}
		seen_slot[slot_idx] = true;
		slot->active = true;
		res.active_peers++;
		res.current_in_sum += p->current_in;

		if (!slot->has_msg4) {
			slot->has_msg4 = true;
			slot->has_msg4_rx_time = true;
			slot->last_msg4_rx_time = p->msg4_rx_time;
			slot->last_msg4_age_s = p->msg4_age_s;
			slot->msg4_updated = false;
			res.peer_set_changed = true;
		} else {
			slot->last_msg4_age_s = p->msg4_age_s;
			if (!slot->has_msg4_rx_time || p->msg4_rx_time != slot->last_msg4_rx_time) {
				slot->last_msg4_rx_time = p->msg4_rx_time;
				slot->has_msg4_rx_time = true;
				slot->msg4_updated = true;
			}
		}
	}

	for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
		if (!seen_slot[i]) {
			st->slots[i].active = false;
			st->slots[i].has_msg4_rx_time = false;
			st->slots[i].msg4_updated = false;
			st->slots[i].last_msg4_age_s = 0.0f;
			if (st->slots[i].has_msg4) {
				st->slots[i].has_msg4 = false;
				res.peer_set_changed = true;
			}
		}
	}

	if (res.peer_set_changed || res.active_peers == 0) {
		for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
			st->slots[i].msg4_updated = false;
		}
		st->unaligned_s = 0.0f;
	} else {
		bool all_ready = true;
		for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
			if (st->slots[i].active && st->slots[i].has_msg4) {
				const float age_s = st->slots[i].last_msg4_age_s;
				if (!st->slots[i].msg4_updated || !isfinite(age_s) ||
						age_s < 0.0f || age_s > BATT_SOC_CAN_ALIGN_AGE_S) {
					all_ready = false;
					break;
				}
			}
		}
		if (all_ready) {
			res.all_msg4_updated = true;
			st->unaligned_s = 0.0f;
			for (size_t i = 0; i < BATT_SOC_CAN_MAX_PEERS; i++) {
				st->slots[i].msg4_updated = false;
			}
		} else if (isfinite(dt) && dt > 0.0f) {
			st->unaligned_s += dt;
			if (st->unaligned_s >= BATT_SOC_CAN_STARVE_TIME_S) {
				st->unaligned_s = BATT_SOC_CAN_STARVE_TIME_S;
				res.learning_starved = true;
			}
		}
	}

	return res;
}
