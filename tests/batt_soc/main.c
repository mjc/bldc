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

int main(void) {
	test_liion_ocv_curve_and_bounds();
	test_lifepo4_ocv_curve_and_plateau();
	test_lead_acid_ocv_clamping();
	test_capacity_and_voltage_level();
	if (g_failures > 0) {
		fprintf(stderr, "batt_soc tests FAILED (%d failures)\n", g_failures);
		return 1;
	}
	printf("batt_soc tests PASSED\n");
	return 0;
}
