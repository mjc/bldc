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
// Duration (s) with active CAN peers but no aligned update before reporting learning starvation.
#define BATT_SOC_CAN_STARVE_TIME_S	0.500f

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
	int active_peers;
	bool peer_set_changed;
	bool all_msg4_updated;
	bool learning_starved;
} batt_soc_can_result_t;

bool batt_soc_can_peer_compatible(bool has_fresh_msg5, float v_peer, float v_local);
void batt_soc_can_init(batt_soc_can_state_t *st);
batt_soc_can_result_t batt_soc_can_step(batt_soc_can_state_t *st,
		const batt_soc_can_peer_input_t *peers, size_t peer_count, float dt);

#endif /* BATT_SOC_CAN_H_ */
