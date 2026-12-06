#include "batt_esr.h"
#include "batt_soc.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define ASSERT_TRUE(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		g_failures++; \
	} \
} while (0)

#define ASSERT_NEAR(actual, expected, tol) do { \
	float _a = (actual); \
	float _e = (expected); \
	if (isnan(_a) || fabsf(_a - _e) > (tol)) { \
		fprintf(stderr, "FAIL %s:%d: got %.6f, expected %.6f (tol %.6f)\n", \
				__FILE__, __LINE__, (double)_a, (double)_e, (double)(tol)); \
		g_failures++; \
	} \
} while (0)

static void test_liion_ocv_curve_and_bounds(void) {
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, 2.5f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, 3.2f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, 4.2f), 1.0f, 1e-3f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, 4.5f), 1.0f, 1e-3f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, NAN), 0.0f, 1e-5f);

	float prev = -1.0f;
	for (int mv = 3100; mv <= 4300; mv += 25) {
		float soc = batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, (float)mv * 0.001f);
		ASSERT_TRUE(soc >= 0.0f && soc <= 1.0f);
		ASSERT_TRUE(soc >= prev - 1e-6f);
		prev = soc;
	}
}

static void test_lifepo4_ocv_curve_and_plateau(void) {
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 2.2f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 2.6f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 3.10f), 0.10f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 3.30f), 0.50f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 3.40f), 0.95f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 3.60f), 1.00f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, 4.00f), 1.00f, 1e-5f);

	float prev = -1.0f;
	for (int mv = 2500; mv <= 3700; mv += 10) {
		float soc = batt_soc_ocv_to_soc(BATTERY_TYPE_LIIRON_2_6__3_6, (float)mv * 0.001f);
		ASSERT_TRUE(soc >= 0.0f && soc <= 1.0f);
		ASSERT_TRUE(soc >= prev - 1e-6f);
		prev = soc;
	}
}

static void test_lead_acid_ocv_clamping(void) {
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LEAD_ACID, 1.8f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LEAD_ACID, 2.1f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LEAD_ACID, 2.23f), 0.5f, 1e-4f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LEAD_ACID, 2.36f), 1.0f, 1e-5f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LEAD_ACID, 2.60f), 1.0f, 1e-5f);
}

static void test_capacity_and_voltage_level(void) {
	float wh = -1.0f;
	float lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 12, 10.0f, 50.4f, &wh);
	ASSERT_NEAR(lvl, 1.0f, 1e-3f);
	ASSERT_NEAR(wh, lvl * 8.5f * 44.4f, 0.1f);

	// Wh-weighted level matches upstream average-remaining-voltage formula at rest (15S 6 Ah).
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, 6.0f, 15.0f * 3.4f, &wh);
	ASSERT_NEAR(lvl, 0.0981f, 0.002f);
	ASSERT_NEAR(wh, 27.8f, 0.6f);
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, 6.0f, 15.0f * 3.7f, &wh);
	ASSERT_NEAR(lvl, 0.3632f, 0.002f);
	ASSERT_NEAR(wh, 102.8f, 0.6f);
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, 6.0f, 15.0f * 4.0f, &wh);
	ASSERT_NEAR(lvl, 0.783f, 0.003f);
	ASSERT_NEAR(wh, 221.7f, 1.0f);

	// Over-voltage clamps Wh weighting so reported level never exceeds 100%.
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, 6.0f, 15.0f * 4.35f, &wh);
	ASSERT_TRUE(lvl <= 1.0f && lvl > 0.99f);

	// Zero capacity still yields valid percentage and zero remaining Wh (no NaN).
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 12, 0.0f, 44.4f, &wh);
	ASSERT_TRUE(isfinite(lvl) && lvl > 0.3f && lvl < 0.7f);
	ASSERT_NEAR(wh, 0.0f, 1e-5f);

	// Edge cases: NULL wh_left, invalid/negative cells, non-finite inputs, unknown type.
	ASSERT_NEAR(batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, 6.0f, 63.0f, NULL), 1.0f, 1e-3f);
	wh = 123.4f;
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 0, 10.0f, 44.4f, &wh);
	ASSERT_NEAR(lvl, 0.0f, 1e-5f);
	ASSERT_NEAR(wh, 0.0f, 1e-5f);
	wh = 123.4f;
	ASSERT_NEAR(batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, -5, 6.0f, 50.0f, &wh), 0.0f, 1e-6f);
	ASSERT_NEAR(wh, 0.0f, 1e-6f);
	wh = 123.4f;
	ASSERT_NEAR(batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, 6.0f, NAN, &wh), 0.0f, 1e-6f);
	ASSERT_NEAR(wh, 0.0f, 1e-6f);
	wh = 123.4f;
	ASSERT_NEAR(batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, NAN, 63.0f, &wh), 1.0f, 1e-3f);
	ASSERT_NEAR(wh, 0.0f, 1e-6f);
	ASSERT_NEAR(batt_soc_ocv_to_soc(BATTERY_TYPE_LEAD_ACID, FLT_MAX), 1.0f, 1e-6f);
	lvl = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, 15, FLT_MAX, 63.0f, &wh);
	ASSERT_NEAR(lvl, 1.0f, 1e-3f);
	ASSERT_TRUE(isfinite(wh) && wh > 0.0f);
	wh = 123.4f;
	ASSERT_NEAR(batt_soc_voltage_level((BATTERY_TYPE)99, 15, 6.0f, 54.0f, &wh), 0.0f, 1e-6f);
	ASSERT_NEAR(wh, 0.0f, 1e-6f);
}

static void test_esr_step_convergence_and_sag_removal(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);

	const int cells = 12;
	const float r_true = 0.08f; // 80 mOhm pack (2.4 V sag at 30 A, within 0.25 V/cell clamp)
	const float dt = 0.01f;     // 100 Hz
	float v_ocv = 48.0f;

	// Initial rest sample seeds filters with zero transient; zero ESR reports uncompensated (not degraded).
	float v_comp = batt_esr_step(&st, v_ocv, 0.0f, cells, dt);
	ASSERT_NEAR(v_comp, v_ocv, 1e-5f);
	ASSERT_TRUE(st.update_count == 0);
	ASSERT_TRUE(st.meas_valid && !st.compensated);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_VALID) != 0U);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_UNCOMPENSATED) != 0U);
	ASSERT_TRUE((st.status_flags & (BATT_ESR_STATUS_COMPENSATED | BATT_ESR_STATUS_DEGRADED)) == 0U);

	// 6 load/coast cycles (0 A <-> 30 A), 2 s each.
	for (int cycle = 0; cycle < 6; cycle++) {
		for (int i = 0; i < 200; i++) {
			float i_batt = 30.0f;
			float v_in = v_ocv - i_batt * r_true;
			v_comp = batt_esr_step(&st, v_in, i_batt, cells, dt);
		}
		for (int i = 0; i < 200; i++) {
			float i_batt = 0.0f;
			float v_in = v_ocv;
			v_comp = batt_esr_step(&st, v_in, i_batt, cells, dt);
		}
	}

	ASSERT_TRUE(st.update_count > 0);
	ASSERT_NEAR(batt_esr_get_resistance(&st), r_true, 0.01f);
	ASSERT_TRUE(batt_esr_get_confidence(&st) > 0.9f);

	// Under 30 A load (2.4 V sag), v_comp recovers v_ocv accurately.
	v_comp = batt_esr_step(&st, v_ocv - 30.0f * r_true, 30.0f, cells, dt);
	ASSERT_NEAR(v_comp, v_ocv, 0.30f);
	ASSERT_TRUE(st.compensated && (st.status_flags & BATT_ESR_STATUS_COMPENSATED) != 0U);

	// Under -20 A regen (+1.6 V spike), v_comp cancels the spike too.
	v_comp = batt_esr_step(&st, v_ocv + 20.0f * r_true, -20.0f, cells, dt);
	ASSERT_NEAR(v_comp, v_ocv, 0.25f);

	// At rest, v_comp equals v_in exactly.
	v_comp = batt_esr_step(&st, v_ocv, 0.0f, cells, dt);
	ASSERT_NEAR(v_comp, v_ocv, 1e-5f);
}

static void test_esr_continuous_boat_load_no_drift(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);

	const int cells = 12;
	const float r_true = 0.10f;
	const float dt = 0.01f;
	float v_ocv = 50.0f;

	// Seed and learn ESR from two initial throttle transitions.
	batt_esr_step(&st, v_ocv, 0.0f, cells, dt);
	for (int c = 0; c < 4; c++) {
		for (int i = 0; i < 150; i++) {
			batt_esr_step(&st, v_ocv - 35.0f * r_true, 35.0f, cells, dt);
		}
		for (int i = 0; i < 150; i++) {
			batt_esr_step(&st, v_ocv, 0.0f, cells, dt);
		}
	}

	// Now hold 35 A continuously for 600 s while OCV steadily declines by 6 V.
	float v_comp = 0.0f;
	for (int i = 0; i < 60000; i++) {
		v_ocv -= 6.0f / 60000.0f;
		float v_in = v_ocv - 35.0f * r_true;
		v_comp = batt_esr_step(&st, v_in, 35.0f, cells, dt);
	}

	ASSERT_NEAR(batt_esr_get_resistance(&st), r_true, 0.015f);
	ASSERT_NEAR(v_comp, v_ocv, 0.5f);
}

static void test_esr_subthreshold_noise_override_and_bounds(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);

	const int cells = 10;
	const float dt = 0.01f;

	// Small current ripples below threshold must not trigger ESR updates.
	for (int i = 0; i < 500; i++) {
		float i_batt = (i % 40 < 20) ? 2.0f : -2.0f;
		float v_in = 40.0f - i_batt * 0.2f;
		batt_esr_step(&st, v_in, i_batt, cells, dt);
	}
	ASSERT_TRUE(st.update_count == 0);
	ASSERT_NEAR(batt_esr_get_resistance(&st), 0.0f, 1e-6f);

	// Manual override takes effect and respects compensation voltage clamp.
	batt_esr_set_override(&st, true, 0.20f);
	ASSERT_NEAR(batt_esr_get_resistance(&st), 0.20f, 1e-6f);
	float v_comp = batt_esr_step(&st, 38.0f, 10.0f, cells, dt);
	ASSERT_NEAR(v_comp, 40.0f, 1e-4f);

	// Extreme current spike is clamped to BATT_ESR_MAX_COMP_V_PER_CELL * cells (2.5 V on 10S).
	v_comp = batt_esr_step(&st, 30.0f, 200.0f, cells, dt);
	ASSERT_NEAR(v_comp, 32.5f, 1e-4f);

	// Non-finite voltage marks invalid instead of freezing old v_comp; non-finite current
	// falls back continuously to valid uncompensated v_in.
	float v_nan = batt_esr_step(&st, NAN, 10.0f, cells, dt);
	ASSERT_NEAR(v_nan, 0.0f, 1e-6f);
	ASSERT_TRUE(!st.meas_valid);
	ASSERT_NEAR(batt_esr_step(&st, 38.0f, NAN, cells, dt), 38.0f, 1e-6f);
	ASSERT_TRUE(st.meas_valid && !st.compensated);

	// Reset clears learned ESR and disables initialized state.
	batt_esr_set_override(&st, false, 0.0f);
	batt_esr_reset(&st);
	ASSERT_NEAR(batt_esr_get_resistance(&st), 0.0f, 1e-6f);
	ASSERT_NEAR(batt_esr_get_confidence(&st), 0.0f, 1e-6f);
	ASSERT_TRUE(!st.initialized);

	// Edge cases: NULL state, invalid dt/inputs, cells <= 0 fallback, large dt,
	// negative/NaN override, regen floor at 0 V, reset preserving override vs pack invalidation.
	ASSERT_NEAR(batt_esr_step(NULL, 50.0f, 10.0f, 15, 0.01f), 50.0f, 1e-6f);
	ASSERT_NEAR(batt_esr_step(NULL, NAN, 10.0f, 15, 0.01f), 0.0f, 1e-6f);
	ASSERT_NEAR(batt_esr_max_ohm(0), 1.0f, 1e-6f);
	ASSERT_NEAR(batt_esr_max_ohm(15), 0.75f, 1e-6f);

	batt_esr_state_t esr;
	batt_esr_init(&esr);
	ASSERT_NEAR(batt_esr_step(&esr, 50.0f, 10.0f, 15, 0.0f), 50.0f, 1e-6f);
	ASSERT_TRUE(!esr.initialized);
	ASSERT_NEAR(batt_esr_step(&esr, 50.0f, NAN, 15, 0.01f), 50.0f, 1e-6f);
	ASSERT_NEAR(batt_esr_step(&esr, 50.0f, 10.0f, 15, NAN), 50.0f, 1e-6f);

	float v = batt_esr_step(&esr, 50.0f, 0.0f, 0, 0.01f);
	ASSERT_NEAR(v, 50.0f, 1e-5f);
	v = batt_esr_step(&esr, 45.0f, 20.0f, 0, 5.0f);
	ASSERT_TRUE(isfinite(v) && isfinite(esr.r_esr_ohm));

	batt_esr_set_override(&esr, true, -1.0f);
	ASSERT_NEAR(batt_esr_get_resistance(&esr), 0.0f, 1e-6f);
	batt_esr_set_override(&esr, true, NAN);
	ASSERT_NEAR(batt_esr_get_resistance(&esr), 0.0f, 1e-6f);
	batt_esr_set_override(&esr, true, -0.0f);
	ASSERT_TRUE(!signbit(batt_esr_get_resistance(&esr)));
	batt_esr_set_override(&esr, true, 0.5f);
	v = batt_esr_step(&esr, 2.0f, -50.0f, 15, 0.01f);
	ASSERT_NEAR(v, 0.0f, 1e-6f);
	ASSERT_NEAR(batt_esr_compute_vcomp(&esr, FLT_MAX, 50.0f, 15), FLT_MAX, 1.0f);
	ASSERT_NEAR(batt_esr_compute_vcomp(&esr, 50.0f, 20.0f, 15), 53.75f, 1e-4f);
	batt_esr_reset(&esr);
	ASSERT_TRUE(esr.override_enabled);
	ASSERT_NEAR(batt_esr_get_resistance(&esr), 0.5f, 1e-6f);
	batt_esr_invalidate_pack(&esr);
	ASSERT_TRUE(!esr.override_enabled);
	ASSERT_NEAR(batt_esr_get_resistance(&esr), 0.0f, 1e-6f);
}

static void test_esr_confidence_invalidation_and_fallback(void) {
	batt_esr_state_t esr;
	batt_esr_init(&esr);

	const int cells = 12;
	const float dt = 0.01f;
	const float v_ocv = 48.0f;
	batt_esr_step(&esr, v_ocv, 0.0f, cells, dt);

	// 1) Correlated excitation builds high confidence and full compensation.
	for (int c = 0; c < 4; c++) {
		for (int i = 0; i < 120; i++) {
			batt_esr_step(&esr, v_ocv - 30.0f * 0.08f, 30.0f, cells, dt);
		}
		for (int i = 0; i < 120; i++) {
			batt_esr_step(&esr, v_ocv, 0.0f, cells, dt);
		}
	}
	float conf_good = batt_esr_get_confidence(&esr);
	ASSERT_TRUE(conf_good > 0.85f);

	// 2) Contradictory excitation (voltage rises under load step) decays confidence in time-normalized fashion.
	for (int i = 0; i < 60; i++) {
		batt_esr_step(&esr, v_ocv + 2.0f, 40.0f, cells, dt);
	}
	ASSERT_TRUE(batt_esr_get_confidence(&esr) < 0.35f);

	// 3) Invalid voltage / current / incomplete-pack gaps rebase filters on recovery without
	// corrupting learned ESR from a pre-gap to post-gap OCV jump.
	batt_esr_init(&esr);
	batt_esr_step(&esr, v_ocv, 0.0f, cells, dt);
	for (int c = 0; c < 4; c++) {
		for (int i = 0; i < 120; i++) {
			batt_esr_step(&esr, v_ocv - 30.0f * 0.08f, 30.0f, cells, dt);
		}
		for (int i = 0; i < 120; i++) {
			batt_esr_step(&esr, v_ocv, 0.0f, cells, dt);
		}
	}
	float r_before_gap = batt_esr_get_resistance(&esr);
	uint32_t updates_before_gap = esr.update_count;
	float conf_before_gap = batt_esr_get_confidence(&esr);
	ASSERT_TRUE(conf_before_gap > 0.85f);

	// Sustained invalid voltage/current gap during which OCV shifts by -4 V:
	ASSERT_NEAR(batt_esr_step(&esr, NAN, 10.0f, cells, dt), 0.0f, 1e-6f);
	ASSERT_TRUE(!esr.meas_valid && !esr.compensated && esr.rebase_pending);
	float v_inv_i = batt_esr_step(&esr, 44.0f, NAN, cells, dt);
	ASSERT_NEAR(v_inv_i, 44.0f, 1e-5f);
	ASSERT_TRUE(esr.meas_valid && !esr.compensated && esr.rebase_pending);

	// Recovery step at shifted OCV (44 V @ 0 A) reseeds filters without triggering an update.
	float v_recover = batt_esr_step(&esr, 44.0f, 0.0f, cells, dt);
	ASSERT_NEAR(v_recover, 44.0f, 1e-5f);
	ASSERT_TRUE(!esr.rebase_pending);
	ASSERT_TRUE(esr.update_count == updates_before_gap);
	ASSERT_NEAR(batt_esr_get_resistance(&esr), r_before_gap, 1e-6f);
	// Normal load resumes compensating cleanly immediately after rebase:
	float v_post_gap_load = batt_esr_step(&esr, 44.0f - 25.0f * r_before_gap, 25.0f, cells, dt);
	ASSERT_NEAR(v_post_gap_load, 44.0f, 0.25f);

	// 4) Idle confidence expiry after prolonged inactivity (grace 600 s + 1800 s tau):
	for (int s = 0; s < 500; s++) {
		batt_esr_step(&esr, 44.0f, 0.0f, cells, 1.0f);
	}
	ASSERT_TRUE(batt_esr_get_confidence(&esr) >= conf_before_gap * 0.99f);
	for (int s = 0; s < 2000; s++) {
		batt_esr_step(&esr, 44.0f, 0.0f, cells, 1.0f);
	}
	ASSERT_TRUE(batt_esr_get_confidence(&esr) < conf_before_gap * 0.5f);

	// 5) Rate independence: 100 Hz vs 5 Hz yield consistent confidence over equal wall time.
	batt_esr_state_t esr_fast, esr_slow;
	batt_esr_init(&esr_fast);
	batt_esr_init(&esr_slow);
	batt_esr_step(&esr_fast, v_ocv, 0.0f, cells, 0.01f);
	batt_esr_step_synced(&esr_slow, v_ocv, 0.0f, cells, 0.20f, false, true, true, false);
	for (int i = 0; i < 120; i++) {
		batt_esr_step(&esr_fast, v_ocv - 2.4f, 30.0f, cells, 0.01f);
	}
	for (int i = 0; i < 6; i++) {
		batt_esr_step_synced(&esr_slow, v_ocv - 2.4f, 30.0f, cells, 0.20f, false, true, true, false);
	}
	ASSERT_NEAR(batt_esr_get_confidence(&esr_fast), batt_esr_get_confidence(&esr_slow), 0.20f);
}

static void test_esr_thevenin_rc_polarization(void) {
	batt_esr_state_t esr;
	batt_esr_init(&esr);

	const int cells = 12;
	const float dt = 0.01f;
	const float r0 = 0.06f;
	const float r1 = 0.04f;
	const float tau_rc = 2.0f;
	const float v_ocv = 46.8f; // 3.90 V/cell
	float v_rc = 0.0f;

	batt_esr_step(&esr, v_ocv, 0.0f, cells, dt);
	for (int c = 0; c < 6; c++) {
		for (int i = 0; i < 200; i++) {
			float ib = (i < 100) ? 35.0f : 0.0f;
			v_rc += (dt / tau_rc) * (ib * r1 - v_rc);
			float v_in = v_ocv - ib * r0 - v_rc;
			batt_esr_step(&esr, v_in, ib, cells, dt);
		}
	}

	// Estimator tracks R0 + fraction of fast RC without runaway and maintains solid confidence.
	float r_est = batt_esr_get_resistance(&esr);
	ASSERT_TRUE(r_est >= r0 - 0.005f && r_est <= r0 + r1 + 0.005f);
	ASSERT_TRUE(batt_esr_get_confidence(&esr) > 0.60f);

	// Compare SoC error under 35 A polarized load: compensated error stays well below raw sag error.
	v_rc += (dt / tau_rc) * (35.0f * r1 - v_rc);
	float v_in_sag = v_ocv - 35.0f * r0 - v_rc;
	float v_comp = batt_esr_step(&esr, v_in_sag, 35.0f, cells, dt);
	float soc_true = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, cells, 10.0f, v_ocv, NULL);
	float soc_raw = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, cells, 10.0f, v_in_sag, NULL);
	float soc_comp = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2, cells, 10.0f, v_comp, NULL);
	ASSERT_TRUE(fabsf(soc_comp - soc_true) < fabsf(soc_raw - soc_true) * 0.50f);
}

static void test_esr_discontinuity_holdoff_preserves_resistance(void) {
	batt_esr_state_t esr;
	batt_esr_init(&esr);
	esr.r_esr_ohm = 0.12f;
	esr.confidence = 1.0f;
	esr.initialized = true;
	esr.v_fast = 54.0f;
	esr.v_slow = 54.0f;
	esr.i_fast = 30.0f;
	esr.i_slow = 30.0f;

	// CAN peer disappears (i_batt jumps 30 A -> 0 A without V_in change): holdoff
	// suppresses adaptation even across a large current excursion, then resumes afterward.
	batt_esr_notify_discontinuity(&esr, 54.0f, 0.0f);
	for (int i = 0; i < 45; i++) {
		// Uncompensated 30 A excursion during holdoff must not move r_esr_ohm.
		batt_esr_step(&esr, 54.0f, 30.0f, 15, 0.01f);
	}
	ASSERT_NEAR(esr.r_esr_ohm, 0.12f, 1e-6f);
	ASSERT_TRUE(esr.update_count == 0);

	// Advance past remaining holdoff and drive qualifying steps -> learning resumes cleanly.
	for (int i = 0; i < 10; i++) {
		batt_esr_step(&esr, 54.0f, 0.0f, 15, 0.01f);
	}
	for (int i = 0; i < 60; i++) {
		batt_esr_step(&esr, 54.0f - 30.0f * 0.12f, 30.0f, 15, 0.01f);
	}
	ASSERT_TRUE(esr.update_count > 0);
	ASSERT_NEAR(esr.r_esr_ohm, 0.12f, 0.01f);

	// Discontinuity armed before first step still holds off for 0.5 s.
	batt_esr_init(&esr);
	esr.r_esr_ohm = 0.10f;
	batt_esr_notify_discontinuity(&esr, 50.0f, 0.0f);
	for (int i = 0; i < 45; i++) {
		batt_esr_step(&esr, 50.0f, 25.0f, 12, 0.01f);
	}
	ASSERT_NEAR(esr.r_esr_ohm, 0.10f, 1e-6f);
	ASSERT_TRUE(esr.update_count == 0);
}

static void test_esr_per_cell_dv_floor_scaling(void) {
	const int cell_counts[] = { 4, 20 };
	for (size_t c = 0; c < 2; c++) {
		const int cells = cell_counts[c];
		const float r_true = 0.006f * (float)cells;
		const float v_ocv = 3.80f * (float)cells;
		batt_esr_state_t esr;
		batt_esr_init(&esr);
		batt_esr_step(&esr, v_ocv, 0.0f, cells, 0.01f);
		for (int cyc = 0; cyc < 15; cyc++) {
			for (int k = 0; k < 25; k++) {
				batt_esr_step(&esr, v_ocv - 25.0f * r_true, 25.0f, cells, 0.01f);
			}
			for (int k = 0; k < 25; k++) {
				batt_esr_step(&esr, v_ocv, 0.0f, cells, 0.01f);
			}
		}
		ASSERT_NEAR(batt_esr_get_resistance(&esr), r_true, 0.003f * (float)cells);
		ASSERT_TRUE(batt_esr_get_confidence(&esr) > 0.85f);
	}
}

static void test_esr_zero_voltage_and_can_outage_decay(void) {
	// v_in == 0.0f is treated as invalid (never seeds v_fast = 0), and prolonged CAN
	// peer outage decays stale ESR confidence instead of freezing idle_s forever.
	batt_esr_state_t esr;
	batt_esr_init(&esr);
	ASSERT_NEAR(batt_esr_step(&esr, 0.0f, 0.0f, 12, 0.01f), 0.0f, 1e-6f);
	ASSERT_TRUE(!esr.meas_valid);
	ASSERT_TRUE((esr.status_flags & BATT_ESR_STATUS_INVALID_VOLTAGE) != 0U);
	ASSERT_TRUE(!esr.initialized);

	// Converge ESR, then drop CAN pack_complete for 2 hours: confidence must decay.
	const float r_true = 0.08f;
	const float v_ocv = 45.6f;
	batt_esr_step(&esr, v_ocv, 0.0f, 12, 0.01f);
	for (int cyc = 0; cyc < 15; cyc++) {
		for (int k = 0; k < 25; k++) {
			batt_esr_step(&esr, v_ocv - 25.0f * r_true, 25.0f, 12, 0.01f);
		}
		for (int k = 0; k < 25; k++) {
			batt_esr_step(&esr, v_ocv, 0.0f, 12, 0.01f);
		}
	}
	const float conf_before = batt_esr_get_confidence(&esr);
	const float r_before_outage = batt_esr_get_resistance(&esr);
	const uint32_t updates_before_outage = esr.update_count;
	ASSERT_TRUE(conf_before > 0.85f);
	for (int s = 0; s < 7200; s++) {
		batt_esr_step_synced(&esr, v_ocv, 0.0f, 12, 1.0f, true, false, false, false);
		if (s == 500) {
			// Grace period retains high confidence and learned resistance without resetting.
			ASSERT_TRUE(batt_esr_get_confidence(&esr) > 0.85f);
		}
		ASSERT_NEAR(batt_esr_get_resistance(&esr), r_before_outage, 1e-6f);
		ASSERT_TRUE(esr.update_count == updates_before_outage);
	}
	ASSERT_TRUE(batt_esr_get_confidence(&esr) < 0.15f);

	// Prolonged invalid voltage / NaN current also ages idle confidence while preserving resistance.
	batt_esr_state_t esr_inv = esr;
	esr_inv.confidence = conf_before;
	esr_inv.good_time_s = BATT_ESR_CONF_TIME_S;
	esr_inv.idle_s = 0.0f;
	for (int s = 0; s < 3600; s++) {
		batt_esr_step_synced(&esr_inv, 0.0f, 0.0f, 12, 1.0f, false, true, true, false);
		batt_esr_step_synced(&esr_inv, v_ocv, NAN, 12, 1.0f, false, true, true, false);
	}
	ASSERT_TRUE(batt_esr_get_confidence(&esr_inv) < 0.15f);
	ASSERT_NEAR(batt_esr_get_resistance(&esr_inv), r_before_outage, 1e-6f);

	// Waiting for an aligned CAN sample while rebase_pending also ages idle confidence.
	batt_esr_state_t esr_reb = esr;
	esr_reb.confidence = conf_before;
	esr_reb.good_time_s = BATT_ESR_CONF_TIME_S;
	esr_reb.idle_s = 0.0f;
	esr_reb.holdoff_s = 0.0f;
	esr_reb.rebase_pending = true;
	for (int s = 0; s < 7200; s++) {
		batt_esr_step_synced(&esr_reb, v_ocv, 0.0f, 12, 1.0f, true, true, false, false);
	}
	ASSERT_TRUE(batt_esr_get_confidence(&esr_reb) < 0.15f);
	ASSERT_TRUE(esr_reb.rebase_pending);
	ASSERT_NEAR(batt_esr_get_resistance(&esr_reb), r_before_outage, 1e-6f);

	// Slow (~1.01 s) aligned CAN samples keep fast & slow alphas distinct so steps adapt.
	batt_esr_state_t esr_slow;
	batt_esr_init(&esr_slow);
	batt_esr_step_synced(&esr_slow, v_ocv, 0.0f, 12, 0.01f, true, true, true, false);
	for (int cyc = 0; cyc < 10; cyc++) {
		for (int k = 0; k < 100; k++) {
			batt_esr_step_synced(&esr_slow, v_ocv - 40.0f * r_true, 40.0f, 12, 0.01f,
					true, true, false, false);
		}
		batt_esr_step_synced(&esr_slow, v_ocv - 40.0f * r_true, 40.0f, 12, 0.01f,
				true, true, true, false);
		for (int k = 0; k < 100; k++) {
			batt_esr_step_synced(&esr_slow, v_ocv, 0.0f, 12, 0.01f,
					true, true, false, false);
		}
		batt_esr_step_synced(&esr_slow, v_ocv, 0.0f, 12, 0.01f,
				true, true, true, false);
	}
	ASSERT_TRUE(esr_slow.update_count > 0);
	ASSERT_TRUE(batt_esr_get_resistance(&esr_slow) > 0.02f);
}

int main(void) {
	test_liion_ocv_curve_and_bounds();
	test_lifepo4_ocv_curve_and_plateau();
	test_lead_acid_ocv_clamping();
	test_capacity_and_voltage_level();
	test_esr_step_convergence_and_sag_removal();
	test_esr_continuous_boat_load_no_drift();
	test_esr_subthreshold_noise_override_and_bounds();
	test_esr_confidence_invalidation_and_fallback();
	test_esr_thevenin_rc_polarization();
	test_esr_discontinuity_holdoff_preserves_resistance();
	test_esr_per_cell_dv_floor_scaling();
	test_esr_zero_voltage_and_can_outage_decay();
	if (g_failures > 0) {
		fprintf(stderr, "batt_soc tests FAILED (%d failures)\n", g_failures);
		return 1;
	}
	printf("batt_soc tests PASSED\n");
	return 0;
}
