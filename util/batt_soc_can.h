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

#ifndef BATT_SOC_CAN_H_
#define BATT_SOC_CAN_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BATT_SOC_CAN_MAX_PEERS		10
#define BATT_SOC_CAN_MAX_ID			255
// Maximum allowed age (s) for remote current inclusion in compensation.
#define BATT_SOC_CAN_COMP_FRESH_S	1.000f
// Maximum allowed age (s) across active STATUS_4 peers for time-aligned ESR learning.
#define BATT_SOC_CAN_ALIGN_AGE_S	0.030f
// Duration (s) with a complete pack but no aligned update before reporting learning starvation.
#define BATT_SOC_CAN_STARVE_TIME_S	0.500f

typedef struct {
	uint32_t words[8];
} batt_soc_can_mask_t;

typedef struct {
	int id;
	bool msg4_fresh;
	float current_in;
	uint32_t msg4_rx_time;
	float msg4_age_s;
} batt_soc_can_peer_input_t;

typedef struct {
	int id;
	bool active;
	bool has_msg4;
	bool has_msg4_rx_time;
	bool msg4_updated;
	uint32_t last_msg4_rx_time;
	float last_msg4_age_s;
} batt_soc_can_slot_t;

typedef struct {
	batt_soc_can_slot_t slots[BATT_SOC_CAN_MAX_PEERS];
	float unaligned_s;
} batt_soc_can_state_t;

typedef struct {
	float current_in_sum;
	int configured_peers;
	int active_peers;
	bool pack_complete;
	bool peer_set_changed;
	bool all_msg4_updated;
	bool learning_starved;
} batt_soc_can_result_t;

void batt_soc_can_mask_clear(batt_soc_can_mask_t *mask);
bool batt_soc_can_mask_set(batt_soc_can_mask_t *mask, int id, bool enable);
bool batt_soc_can_mask_add_peer(batt_soc_can_mask_t *mask, int id, bool can_enabled);
bool batt_soc_can_mask_has(const batt_soc_can_mask_t *mask, int id);
int batt_soc_can_mask_count(const batt_soc_can_mask_t *mask);
bool batt_soc_can_peer_compatible(bool allowlisted, bool has_fresh_msg5, float v_peer, float v_local);

#define BATT_SOC_CAN_AB_SLOTS		20

typedef bool (*batt_soc_can_ee_read_fn)(void *ctx, int slot, uint32_t *out);
typedef bool (*batt_soc_can_ee_write_fn)(void *ctx, int slot, uint32_t val);

void batt_soc_can_init(batt_soc_can_state_t *st);
batt_soc_can_result_t batt_soc_can_step(batt_soc_can_state_t *st,
		const batt_soc_can_mask_t *configured_mask,
		const batt_soc_can_peer_input_t *peers, size_t peer_count, float dt);

bool batt_soc_can_sync_effective_mask(batt_soc_can_mask_t *prev_eff,
		const batt_soc_can_mask_t *stored, int local_id_1, int local_id_2,
		batt_soc_can_mask_t *out_eff);
void batt_soc_can_ab_load(batt_soc_can_mask_t *out_mask,
		batt_soc_can_ee_read_fn read_fn, void *ctx);
bool batt_soc_can_ab_save(const batt_soc_can_mask_t *mask,
		batt_soc_can_ee_read_fn read_fn, batt_soc_can_ee_write_fn write_fn, void *ctx);

#endif /* BATT_SOC_CAN_H_ */
