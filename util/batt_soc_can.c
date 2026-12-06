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

void batt_soc_can_mask_clear(batt_soc_can_mask_t *mask) {
	if (mask) {
		memset(mask, 0, sizeof(*mask));
	}
}

bool batt_soc_can_mask_set(batt_soc_can_mask_t *mask, int id, bool enable) {
	if (!mask || id < 0 || id > BATT_SOC_CAN_MAX_ID) {
		return false;
	}
	const uint32_t word = (uint32_t)id >> 5;
	const uint32_t bit = 1U << ((uint32_t)id & 31U);
	if (enable) {
		mask->words[word] |= bit;
	} else {
		mask->words[word] &= ~bit;
	}
	return true;
}

bool batt_soc_can_mask_add_peer(batt_soc_can_mask_t *mask, int id, bool can_enabled) {
	if (!can_enabled || !mask || id < 0 || id > BATT_SOC_CAN_MAX_ID) {
		return false;
	}
	if (batt_soc_can_mask_has(mask, id)) {
		return true;
	}
	if (batt_soc_can_mask_count(mask) >= BATT_SOC_CAN_MAX_PEERS) {
		return false;
	}
	return batt_soc_can_mask_set(mask, id, true);
}

bool batt_soc_can_mask_has(const batt_soc_can_mask_t *mask, int id) {
	if (!mask || id < 0 || id > BATT_SOC_CAN_MAX_ID) {
		return false;
	}
	const uint32_t word = (uint32_t)id >> 5;
	const uint32_t bit = 1U << ((uint32_t)id & 31U);
	return (mask->words[word] & bit) != 0U;
}

int batt_soc_can_mask_count(const batt_soc_can_mask_t *mask) {
	if (!mask) {
		return 0;
	}
	int count = 0;
	for (size_t w = 0; w < 8; w++) {
		uint32_t v = mask->words[w];
		while (v != 0U) {
			v &= v - 1U;
			count++;
		}
	}
	return count;
}

bool batt_soc_can_peer_compatible(bool allowlisted, bool has_fresh_msg5, float v_peer, float v_local) {
	if (!allowlisted || !isfinite(v_local) || v_local <= 5.0f) {
		return false;
	}
	if (!has_fresh_msg5) {
		// Explicit allowlist admission stays active when STATUS_5 is absent or disabled mid-run.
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

static bool peer_input_usable(const batt_soc_can_mask_t *configured_mask,
		const batt_soc_can_peer_input_t *p) {
	if (!p || p->id < 0 || !p->msg4_fresh || !isfinite(p->current_in)) {
		return false;
	}
	if (!isfinite(p->msg4_age_s) || p->msg4_age_s < 0.0f ||
			p->msg4_age_s > BATT_SOC_CAN_COMP_FRESH_S) {
		return false;
	}
	if (configured_mask && !batt_soc_can_mask_has(configured_mask, p->id)) {
		return false;
	}
	return true;
}

batt_soc_can_result_t batt_soc_can_step(batt_soc_can_state_t *st,
		const batt_soc_can_mask_t *configured_mask,
		const batt_soc_can_peer_input_t *peers, size_t peer_count, float dt) {
	const int configured_peers = batt_soc_can_mask_count(configured_mask);
	batt_soc_can_result_t res = {
		0.0f,
		configured_peers,
		0,
		(configured_peers == 0),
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
			if (peers[j].id == st->slots[i].id && peer_input_usable(configured_mask, &peers[j])) {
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
		if (!peer_input_usable(configured_mask, p)) {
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

	res.pack_complete = (configured_peers == 0) || (res.active_peers == configured_peers);

	if (res.peer_set_changed || res.active_peers == 0 || !res.pack_complete) {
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
		} else if (configured_peers > 0 && isfinite(dt) && dt > 0.0f) {
			st->unaligned_s += dt;
			if (st->unaligned_s >= BATT_SOC_CAN_STARVE_TIME_S) {
				st->unaligned_s = BATT_SOC_CAN_STARVE_TIME_S;
				res.learning_starved = true;
			}
		}
	}

	return res;
}

#define BATT_CAN_AB_BANK_WORDS		10
#define BATT_CAN_AB_SEQ_OFF			8
#define BATT_CAN_AB_TAG_OFF			9
#define BATT_CAN_AB_TAG_MAGIC		0xB477CA95U

static uint32_t ab_snap_tag(const batt_soc_can_mask_t *mask, uint32_t seq) {
	uint32_t h = 2166136261U ^ BATT_CAN_AB_TAG_MAGIC;
	for (int k = 0; k < 8; k++) {
		h ^= mask->words[k];
		h *= 16777619U;
	}
	h ^= seq;
	h *= 16777619U;
	return h ? h : 1U;
}

static bool ab_read_bank(int bank, batt_soc_can_mask_t *out_mask, uint32_t *out_seq,
		batt_soc_can_ee_read_fn read_fn, void *ctx) {
	const int base = bank * BATT_CAN_AB_BANK_WORDS;
	batt_soc_can_mask_t tmp;
	uint32_t v = 0U;
	for (int k = 0; k < 8; k++) {
		if (!read_fn(ctx, base + k, &v)) {
			return false;
		}
		tmp.words[k] = v;
	}
	uint32_t seq = 0U;
	if (!read_fn(ctx, base + BATT_CAN_AB_SEQ_OFF, &seq) || seq == 0U) {
		return false;
	}
	uint32_t tag = 0U;
	if (!read_fn(ctx, base + BATT_CAN_AB_TAG_OFF, &tag) ||
			tag == 0U || tag != ab_snap_tag(&tmp, seq)) {
		return false;
	}
	if (batt_soc_can_mask_count(&tmp) > BATT_SOC_CAN_MAX_PEERS) {
		return false;
	}
	*out_mask = tmp;
	*out_seq = seq;
	return true;
}

static bool ab_find_latest(int *best_bank, uint32_t *best_seq, batt_soc_can_mask_t *best_mask,
		batt_soc_can_ee_read_fn read_fn, void *ctx) {
	bool found = false;
	uint32_t seq_best = 0U;
	int bank_best = 0;
	batt_soc_can_mask_t mask_best;
	batt_soc_can_mask_clear(&mask_best);

	for (int bank = 0; bank < 2; bank++) {
		batt_soc_can_mask_t tmp;
		uint32_t seq = 0U;
		if (ab_read_bank(bank, &tmp, &seq, read_fn, ctx)) {
			if (!found || (int32_t)(seq - seq_best) > 0) {
				found = true;
				bank_best = bank;
				seq_best = seq;
				mask_best = tmp;
			}
		}
	}
	*best_bank = bank_best;
	*best_seq = seq_best;
	*best_mask = mask_best;
	return found;
}

static bool ab_write_if_changed(batt_soc_can_ee_read_fn read_fn,
		batt_soc_can_ee_write_fn write_fn, void *ctx, int slot, uint32_t desired) {
	uint32_t cur = 0U;
	if (read_fn(ctx, slot, &cur) && cur == desired) {
		return true;
	}
	return write_fn(ctx, slot, desired);
}

bool batt_soc_can_sync_effective_mask(batt_soc_can_mask_t *prev_eff,
		const batt_soc_can_mask_t *stored, int local_id_1, int local_id_2,
		batt_soc_can_mask_t *out_eff) {
	batt_soc_can_mask_t eff;
	if (stored) {
		eff = *stored;
	} else {
		batt_soc_can_mask_clear(&eff);
	}
	if (local_id_1 >= 0 && local_id_1 <= BATT_SOC_CAN_MAX_ID) {
		batt_soc_can_mask_set(&eff, local_id_1, false);
	}
	if (local_id_2 >= 0 && local_id_2 <= BATT_SOC_CAN_MAX_ID) {
		batt_soc_can_mask_set(&eff, local_id_2, false);
	}
	if (out_eff) {
		*out_eff = eff;
	}
	if (prev_eff && memcmp(&eff, prev_eff, sizeof(eff)) != 0) {
		*prev_eff = eff;
		return true;
	}
	return false;
}

void batt_soc_can_ab_load(batt_soc_can_mask_t *out_mask,
		batt_soc_can_ee_read_fn read_fn, void *ctx) {
	if (!out_mask) {
		return;
	}
	if (!read_fn) {
		batt_soc_can_mask_clear(out_mask);
		return;
	}
	int best_bank = 0;
	uint32_t best_seq = 0U;
	if (!ab_find_latest(&best_bank, &best_seq, out_mask, read_fn, ctx)) {
		batt_soc_can_mask_clear(out_mask);
	}
}

bool batt_soc_can_ab_save(const batt_soc_can_mask_t *mask,
		batt_soc_can_ee_read_fn read_fn, batt_soc_can_ee_write_fn write_fn, void *ctx) {
	if (!mask || !read_fn || !write_fn) {
		return false;
	}
	int best_bank = 0;
	uint32_t best_seq = 0U;
	batt_soc_can_mask_t best_mask;
	bool have_valid = ab_find_latest(&best_bank, &best_seq, &best_mask, read_fn, ctx);
	bool is_empty = (batt_soc_can_mask_count(mask) == 0);
	if ((!have_valid && is_empty) ||
			(have_valid && memcmp(&best_mask, mask, sizeof(*mask)) == 0)) {
		return true;
	}

	int target_bank = have_valid ? (1 - best_bank) : 0;
	uint32_t new_seq = have_valid ? (best_seq + 1U) : 1U;
	if (new_seq == 0U) {
		new_seq = 1U;
	}
	int base = target_bank * BATT_CAN_AB_BANK_WORDS;

	// Invalidate target bank tag first so interrupted halfword/word saves recover the alternate bank.
	if (!ab_write_if_changed(read_fn, write_fn, ctx, base + BATT_CAN_AB_TAG_OFF, 0U)) {
		return false;
	}
	for (int k = 0; k < 8; k++) {
		if (!ab_write_if_changed(read_fn, write_fn, ctx, base + k, mask->words[k])) {
			return false;
		}
	}
	if (!ab_write_if_changed(read_fn, write_fn, ctx, base + BATT_CAN_AB_SEQ_OFF, new_seq)) {
		return false;
	}
	return ab_write_if_changed(read_fn, write_fn, ctx, base + BATT_CAN_AB_TAG_OFF,
			ab_snap_tag(mask, new_seq));
}
