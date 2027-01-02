// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef BATTERY_H_
#define BATTERY_H_

#include "datatypes.h"

#define BATTERY_STATES		(BATTERY_BANDS + 2)

typedef enum {
	BATT_SOURCE_NONE,
	BATT_SOURCE_LOCAL,
	BATT_SOURCE_CAN,
} batt_source_t;

typedef struct {
	float v_fast;
	float v_slow;
	float i_fast;
	float i_slow;
	float x2_env;
	float s_ii;
	float s_iv;
	float s_vv;
	float w_ex;
	bool filter_valid;
	bool est_valid;
	bool poor_fit;
	batt_source_t source;
	float r_ohm;
} batt_esr_state_t;

typedef struct {
	// The settings that this belongs to
	BATTERY_TYPE type;
	int cells;
	float ah;
	// The filter, see battery.c
	float x[BATTERY_STATES];
	float p[BATTERY_STATES];
	float slow; // Current behind the slow part of the voltage drop
	float full; // Voltage at rest that is shown as full
	float loss; // Average voltage drop over the resistance while charge is taken
	float start; // Voltage at rest from which the charge is counted
	float taken; // and the charge that was taken since
	float rest; // Time at rest, s
	bool learned; // Something is known of the battery that is worth keeping
	bool missing; // Last sample lacked complete pack current
	bool idle_sample; // Current averaging window included an idle or missing sample
	uint8_t starts; // Startup windows left before the charge can be kept
	// One-second averaging window
	float seconds;
	float volt_seconds;
	float amp_seconds;
	// Resistance estimator from band-pass voltage/current steps
	batt_esr_state_t esr;
	// The result
	float level; // 0 to 1
	float last_v; // Predicted voltage per cell at the last charge update
	float wh_left;
} battery_t;

void battery_init(battery_t *b, BATTERY_TYPE type, int cells, float ah, float v, float current, const backup_battery_t *kept);
void battery_update(battery_t *b, float v, float current, float v_empty, float dt);
bool battery_sample(battery_t *b, float v, float current, float v_empty, float dt, bool can);
void battery_keep(const battery_t *b, backup_battery_t *kept);
bool battery_step(battery_t *b, const volatile mc_configuration *conf, float v, float current, float dt, bool can,
		const volatile backup_battery_t *stored, backup_battery_t *out);

#endif /* BATTERY_H_ */
