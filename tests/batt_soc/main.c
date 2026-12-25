#include "batt_esr.h"
#include "batt_ocv.h"
#include "batt_soc.h"
#include "crc.h"
#include "utils_math.h"
#include <float.h>
#include <math.h>
#include <stdint.h>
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

static uint32_t g_rng = 0x13579BDFU;

static float rand_u(void) {
	g_rng = g_rng * 1664525U + 1013904223U;
	return (float)(g_rng >> 8) * (1.0f / 16777216.0f);
}

static float rand_gauss(void) {
	float u1 = rand_u();
	float u2 = rand_u();
	if (u1 < 1e-6f) {
		u1 = 1e-6f;
	}
	return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

static float rc_alpha(float tau_s, float dt) {
	float x = dt / tau_s;
	return (x > 10.0f) ? 1.0f : -expm1f(-x);
}

static void test_instantaneous_resistive_sag_and_regen(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);

	const float r_true = 0.08f; // 80 mOhm pack
	const float dt = 0.01f;
	const float v_ocv = 48.0f;

	// Conservative startup before sufficient information is acquired.
	float v_comp = batt_esr_step(&st, v_ocv, 0.0f, dt);
	ASSERT_NEAR(v_comp, v_ocv, 1e-5f);
	ASSERT_TRUE(st.meas_valid && !st.est_valid && !st.compensated);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_MEAS_VALID) != 0U);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_LOW_EXCITATION) != 0U);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_EST_VALID) == 0U);

	// Step pulses alternating discharge and regenerative charging.
	for (int cyc = 0; cyc < 4; cyc++) {
		for (int i = 0; i < 150; i++) {
			float ib = 40.0f;
			batt_esr_step(&st, v_ocv - ib * r_true, ib, dt);
		}
		for (int i = 0; i < 150; i++) {
			float ib = -30.0f;
			batt_esr_step(&st, v_ocv - ib * r_true, ib, dt);
		}
	}

	ASSERT_TRUE(st.est_valid && st.update_count > 0U);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_true, 0.003f);
	ASSERT_NEAR(batt_esr_get_override_resistance(&st), 0.0f, 1e-6f);
	ASSERT_TRUE(batt_esr_get_r_squared(&st) > 0.99f);
	ASSERT_TRUE(batt_esr_get_uncertainty(&st) < 0.002f);

	v_comp = batt_esr_step(&st, v_ocv - 40.0f * r_true, 40.0f, dt);
	ASSERT_NEAR(v_comp, v_ocv, 0.15f);
	ASSERT_TRUE(st.compensated && !st.comp_clamped &&
			(st.status_flags & BATT_ESR_STATUS_COMPENSATED) != 0U &&
			(st.status_flags & BATT_ESR_STATUS_COMP_CLAMPED) == 0U);

	v_comp = batt_esr_step(&st, v_ocv + 30.0f * r_true, -30.0f, dt);
	ASSERT_NEAR(v_comp, v_ocv, 0.12f);

	v_comp = batt_esr_step(&st, v_ocv, 0.0f, dt);
	ASSERT_NEAR(v_comp, v_ocv, 1e-5f);
	ASSERT_TRUE(!st.compensated && (st.status_flags & BATT_ESR_STATUS_COMPENSATED) == 0U);
}

static void test_thevenin_first_and_second_order_polarization(void) {
	// Compare both 1-RC and 2-RC polarization dynamics: estimator identifies effective
	// resistance over [tau_fast, tau_slow], retains realistic SE uncertainty, and cuts OCV RMSE.
	const float dt = 0.01f;
	const float v_ocv = 46.8f;

	// 1-RC plant
	batt_esr_state_t st1;
	batt_esr_init(&st1);
	const float r0 = 0.06f, r1 = 0.04f, tau1 = 2.0f;
	float vp1 = 0.0f;
	double sse_raw1 = 0.0, sse_comp1 = 0.0;
	int n1 = 0;

	for (int k = 0; k < 4000; k++) {
		int p = (k / 200) % 4;
		float ib = (p == 1) ? 35.0f : (p == 2) ? 15.0f : (p == 3) ? -20.0f : 0.0f;
		vp1 += rc_alpha(tau1, dt) * (ib * r1 - vp1);
		float v_in = v_ocv - ib * r0 - vp1;
		float v_comp = batt_esr_step(&st1, v_in, ib, dt);
		if (k >= 1000) {
			sse_raw1 += (double)(v_in - v_ocv) * (v_in - v_ocv);
			sse_comp1 += (double)(v_comp - v_ocv) * (v_comp - v_ocv);
			n1++;
		}
	}
	float r_eff1 = batt_esr_get_learned_resistance(&st1);
	ASSERT_TRUE(st1.est_valid);
	ASSERT_TRUE(r_eff1 >= r0 - 0.005f && r_eff1 <= r0 + r1 + 0.005f);
	ASSERT_TRUE(batt_esr_get_uncertainty(&st1) > 0.0002f);
	ASSERT_TRUE(sqrt(sse_comp1 / n1) < sqrt(sse_raw1 / n1) * 0.35);

	// 2-RC plant (fast SEI + slow diffusion)
	batt_esr_state_t st2;
	batt_esr_init(&st2);
	const float r0_2 = 0.05f, r1_2 = 0.03f, tau1_2 = 1.5f, r2_2 = 0.04f, tau2_2 = 30.0f;
	vp1 = 0.0f;
	float vp2 = 0.0f;
	double sse_raw2 = 0.0, sse_comp2 = 0.0;
	int n2 = 0;

	for (int k = 0; k < 6000; k++) {
		int p = (k / 200) % 5;
		float ib = (p == 1) ? 35.0f : (p == 2) ? (15.0f + 10.0f * sinf(2.0f * k * dt)) : (p == 3) ? -20.0f : 0.0f;
		vp1 += rc_alpha(tau1_2, dt) * (ib * r1_2 - vp1);
		vp2 += rc_alpha(tau2_2, dt) * (ib * r2_2 - vp2);
		float v_in = v_ocv - ib * r0_2 - vp1 - vp2;
		float v_comp = batt_esr_step(&st2, v_in, ib, dt);
		if (k >= 2000) {
			sse_raw2 += (double)(v_in - v_ocv) * (v_in - v_ocv);
			sse_comp2 += (double)(v_comp - v_ocv) * (v_comp - v_ocv);
			n2++;
		}
	}
	float r_eff2 = batt_esr_get_learned_resistance(&st2);
	ASSERT_TRUE(st2.est_valid);
	ASSERT_TRUE(r_eff2 >= r0_2 && r_eff2 <= r0_2 + r1_2 + r2_2);
	ASSERT_TRUE(sqrt(sse_comp2 / n2) < sqrt(sse_raw2 / n2) * 0.45);
}

static void test_noise_quantization_and_vi_lag(void) {
	// 1) Heavy white current noise (2.0 A RMS) with small (6 A) excitation: matched band-pass
	// attenuates sensor noise cleanly without fragile denominator subtraction.
	g_rng = 0xCAFE1234U;
	batt_esr_state_t st;
	batt_esr_init(&st);
	const float dt = 0.01f;
	const float r_true = 0.06f;
	const float v_ocv = 46.8f;

	for (int k = 0; k < 6000; k++) {
		float ib = ((k / 200) % 2 == 0) ? 6.0f : 0.0f;
		float v_m = (v_ocv - ib * r_true) + 0.02f * rand_gauss();
		float i_m = ib + 2.0f * rand_gauss();
		batt_esr_step(&st, v_m, i_m, dt);
	}
	ASSERT_TRUE(st.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_true, 0.008f);

	// 2) Simulated 45 Hz synchronous LPF on V and I (colored post-filter input) + quantization + 20 ms skew.
	batt_esr_state_t st_lag;
	batt_esr_init(&st_lag);
	float i_buf[4] = { 0 };
	float v_lpf = v_ocv, i_lpf = 0.0f;
	const float a_lpf = rc_alpha(1.0f / (6.2831853f * 45.0f), dt);
	for (int k = 0; k < 4000; k++) {
		int p = (k / 150) % 4;
		float ib = (p == 1) ? 30.0f : (p == 2) ? (10.0f + 10.0f * sinf(1.5f * k * dt)) : (p == 3) ? -20.0f : 0.0f;
		float v_m = roundf(((v_ocv - ib * r_true) + 0.02f * rand_gauss()) * 10.0f) / 10.0f;
		i_buf[k % 4] = roundf((ib + 0.5f * rand_gauss()) * 4.0f) / 4.0f;
		float i_m = i_buf[(k + 2) % 4];
		v_lpf += a_lpf * (v_m - v_lpf);
		i_lpf += a_lpf * (i_m - i_lpf);
		batt_esr_step(&st_lag, v_lpf, i_lpf, dt);
	}
	ASSERT_TRUE(st_lag.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_lag), r_true, 0.01f);
}

static void test_irregular_dt_and_missing_discontinuities(void) {
	// 1) Irregular sampling intervals (5 ms to 50 ms jitter) preserve accuracy.
	g_rng = 0x55AA3311U;
	batt_esr_state_t st;
	batt_esr_init(&st);
	const float r_true = 0.08f;
	float t = 0.0f;
	float v_ocv = 48.0f;

	for (int k = 0; k < 2500; k++) {
		float dt = 0.005f + 0.045f * rand_u();
		t += dt;
		float ib = (fmodf(t, 4.0f) < 2.0f) ? 30.0f : 0.0f;
		batt_esr_step(&st, v_ocv - ib * r_true + 0.01f * rand_gauss(),
				ib + 0.2f * rand_gauss(), dt);
	}
	ASSERT_TRUE(st.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_true, 0.008f);

	// 2) Telemetry gap > BATT_ESR_DT_MAX_S (dt = 4.0 s) during -4 V OCV shift must be rejected as
	// discontinuity without fabricating elapsed time or corrupting learned R.
	const float r_before = batt_esr_get_learned_resistance(&st);
	const uint32_t upd_before = st.update_count;
	v_ocv = 44.0f;
	float v_gap = batt_esr_step(&st, v_ocv - 25.0f * r_true, 25.0f, 4.0f);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_DISCONTINUITY) != 0U);
	ASSERT_TRUE(st.update_count == upd_before);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_before, 1e-6f);
	ASSERT_NEAR(v_gap, v_ocv, 0.25f);
	ASSERT_TRUE(batt_esr_get_time_since_fit_s(&st) >= 3.9f);

	// 3) Invalid voltage/current recovery rebases band-pass filters cleanly.
	ASSERT_NEAR(batt_esr_step(&st, NAN, 10.0f, 0.01f), 0.0f, 1e-6f);
	ASSERT_TRUE(!st.meas_valid && !st.compensated);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_INVALID_VOLTAGE) != 0U);
	ASSERT_NEAR(batt_esr_step(&st, 42.0f, NAN, 0.01f), 42.0f, 1e-5f);
	ASSERT_TRUE(st.v_valid && !st.i_valid && !st.meas_valid && !st.compensated);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_INVALID_CURRENT) != 0U);
	ASSERT_NEAR(batt_esr_step(&st, 42.0f, 0.0f, 0.01f), 42.0f, 1e-5f);
	ASSERT_TRUE(st.filter_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_before, 1e-6f);

	// Explicit discontinuity notification rebases filters without forgetting learned ESR, and
	// still advances time_since_fit_s on both immediate and large-gap reseed steps.
	batt_esr_notify_discontinuity(&st);
	ASSERT_TRUE(!st.filter_valid && st.est_valid);
	const float age_pre_reseed = batt_esr_get_time_since_fit_s(&st);
	ASSERT_NEAR(batt_esr_step(&st, 42.0f, 0.0f, 0.01f), 42.0f, 1e-5f);
	ASSERT_TRUE(st.filter_valid && batt_esr_get_time_since_fit_s(&st) > age_pre_reseed + 0.005f);

	batt_esr_notify_discontinuity(&st);
	const float age_pre_gap = batt_esr_get_time_since_fit_s(&st);
	ASSERT_NEAR(batt_esr_step(&st, 42.0f, 0.0f, 4.0f), 42.0f, 1e-5f);
	ASSERT_TRUE(st.filter_valid);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_DISCONTINUITY) != 0U);
	ASSERT_NEAR(batt_esr_get_time_since_fit_s(&st), age_pre_gap + 4.0f, 1e-4f);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_before, 1e-6f);

	batt_esr_state_t fast, slow;
	batt_esr_init(&fast);
	batt_esr_init(&slow);
	for (int k = 0; k < 2000; k++) {
		float ib = ((k / 150) % 2 == 0) ? 25.0f : 0.0f;
		batt_esr_step(&fast, 48.0f - ib * r_true, ib, 0.01f);
	}
	for (int k = 0; k < 200; k++) {
		float ib = ((k / 15) % 2 == 0) ? 25.0f : 0.0f;
		batt_esr_step(&slow, 48.0f - ib * r_true, ib, 0.10f);
	}
	ASSERT_TRUE(fast.est_valid && slow.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&fast), batt_esr_get_learned_resistance(&slow), 0.005f);
}

static void test_zero_excitation_and_constant_load(void) {
	// 1a) Sub-floor quiet ripple (0.1 A) triggers LOW_EXCITATION and keeps stats frozen.
	batt_esr_state_t st_quiet;
	batt_esr_init(&st_quiet);
	for (int k = 0; k < 2000; k++) {
		float ib = 0.10f * sinf(0.05f * (float)k);
		batt_esr_step(&st_quiet, 48.0f - ib * 0.08f, ib, 0.01f);
	}
	ASSERT_TRUE(!st_quiet.est_valid && st_quiet.update_count == 0U);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_quiet), 0.0f, 1e-6f);
	ASSERT_TRUE((st_quiet.status_flags & BATT_ESR_STATUS_LOW_EXCITATION) != 0U);

	// 1b) Uncorrelated high-amplitude noise (0 A mean, 3 A RMS) fails linear fit -> POOR_FIT.
	g_rng = 0x77778888U;
	batt_esr_state_t st_noise;
	batt_esr_init(&st_noise);
	for (int k = 0; k < 6000; k++) {
		batt_esr_step(&st_noise, 48.0f + 0.03f * rand_gauss(), 3.0f * rand_gauss(), 0.01f);
	}
	ASSERT_TRUE(!st_noise.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_noise), 0.0f, 1e-6f);
	ASSERT_TRUE((st_noise.status_flags & BATT_ESR_STATUS_POOR_FIT) != 0U);

	// 2) Prolonged constant 25 A load with 6 V OCV decline freezes stats cleanly with no decay.
	batt_esr_state_t st;
	batt_esr_init(&st);
	const float r_true = 0.10f;
	float v_ocv = 50.0f;
	for (int cyc = 0; cyc < 4; cyc++) {
		for (int i = 0; i < 150; i++) {
			batt_esr_step(&st, v_ocv - 25.0f * r_true, 25.0f, 0.01f);
		}
		for (int i = 0; i < 150; i++) {
			batt_esr_step(&st, v_ocv, 0.0f, 0.01f);
		}
	}
	ASSERT_TRUE(st.est_valid);
	const float r_learned = batt_esr_get_learned_resistance(&st);
	ASSERT_NEAR(r_learned, r_true, 0.005f);

	float v_comp = 0.0f;
	for (int k = 0; k < 60000; k++) {
		v_ocv -= 6.0f / 60000.0f;
		v_comp = batt_esr_step(&st, v_ocv - 25.0f * r_true, 25.0f, 0.01f);
	}
	ASSERT_TRUE(st.est_valid && st.compensated);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_learned, 0.005f);
	ASSERT_NEAR(v_comp, v_ocv, 0.15f);
	ASSERT_TRUE(batt_esr_get_time_since_fit_s(&st) > 590.0f);

	// Millisecond age remains precise past the float32 ULP stall at 72.8 hours.
	for (int k = 0; k < 800; k++) {
		batt_esr_step(&st, v_ocv, 0.0f, 0.01f);
	}
	st.time_since_fit_ms = 270000000U;
	for (int k = 0; k < 100; k++) {
		batt_esr_step(&st, v_ocv, 0.0f, 0.01f);
	}
	ASSERT_TRUE(batt_esr_get_time_since_fit_s(&st) > 270000.9f && !st.compensated);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_LOW_EXCITATION) != 0U);
}

static void test_thermal_and_soc_resistance_drift(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);
	const float dt = 0.01f;
	const float seg_r[3] = { 0.12f, 0.06f, 0.14f };

	for (int s = 0; s < 3; s++) {
		float r_seg = seg_r[s];
		for (int k = 0; k < 6000; k++) { // 60 s per thermal/SoC regime
			int p = (k / 150) % 4;
			float ib = (p == 0) ? 35.0f : (p == 2) ? -20.0f : 5.0f;
			batt_esr_step(&st, 48.0f - ib * r_seg, ib, dt);
		}
		ASSERT_TRUE(st.est_valid);
		ASSERT_NEAR(batt_esr_get_learned_resistance(&st), r_seg, 0.02f);
	}
}

static void test_pack_diversity_and_config_independence(void) {
	struct { float v, i, r, tol; } packs[] = {
		{ 14.8f,   3.0f, 0.200f, 0.010f }, // Small 4S 3 A scooter
		{ 46.8f,  35.0f, 0.080f, 0.005f }, // Medium 12S board
		{ 48.0f,  20.0f, 0.600f, 0.025f }, // Cold/aged 12S high-ESR pack (sags 12 V to 36 V!)
		{ 74.0f, 100.0f, 0.025f, 0.003f }, // High-voltage 20S race pack
	};

	for (size_t p = 0; p < sizeof(packs) / sizeof(packs[0]); p++) {
		batt_esr_state_t st;
		batt_esr_init(&st);
		for (int k = 0; k < 3000; k++) {
			float ib = ((k / 120) % 2 == 0) ? packs[p].i : 0.0f;
			batt_esr_step(&st, packs[p].v - ib * packs[p].r, ib, 0.01f);
		}
		ASSERT_TRUE(st.est_valid);
		ASSERT_NEAR(batt_esr_get_learned_resistance(&st), packs[p].r, packs[p].tol);
		if (p == 2) {
			// 20 A * 0.600 Ohm = 12 V sag from 48 V -> 36 V; BATT_ESR_MAX_COMP_FRAC caps delta at +9 V.
			float v_clamped = batt_esr_step(&st, 36.0f, 20.0f, 0.01f);
			ASSERT_NEAR(v_clamped, 45.0f, 0.1f);
			ASSERT_TRUE(st.comp_clamped && (st.status_flags & BATT_ESR_STATUS_COMP_CLAMPED) != 0U);
		}
	}

	// Single-step event + prolonged idle must not lose accuracy or shrink resistance toward 0.
	batt_esr_state_t single;
	batt_esr_init(&single);
	for (int k = 0; k < 200; k++) {
		batt_esr_step(&single, 48.0f, 0.0f, 0.01f);
	}
	for (int k = 0; k < 350; k++) {
		batt_esr_step(&single, 48.0f - 25.0f * 0.08f, 25.0f, 0.01f);
	}
	ASSERT_TRUE(single.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&single), 0.080f, 0.005f);
	for (int k = 0; k < 1000; k++) {
		batt_esr_step(&single, 48.0f - 25.0f * 0.08f, 25.0f, 0.01f);
	}
	ASSERT_NEAR(batt_esr_get_learned_resistance(&single), 0.080f, 0.005f);
	ASSERT_TRUE(batt_esr_get_time_since_fit_s(&single) > 8.0f);
}

static void test_startup_reset_override_poor_fit_and_edges(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);

	// Bad scalar calls never crash or turn non-finite.
	ASSERT_NEAR(batt_esr_step(NULL, 48.0f, 10.0f, 0.01f), 48.0f, 1e-5f);
	ASSERT_NEAR(batt_esr_step(NULL, NAN, 10.0f, 0.01f), 0.0f, 1e-5f);
	ASSERT_NEAR(batt_esr_step(&st, 0.0f, 10.0f, 0.01f), 0.0f, 1e-5f);
	ASSERT_TRUE(!st.meas_valid && !st.est_valid);
	// Invalid dt omits MEAS_VALID rather than contradicting meas_valid = false.
	ASSERT_NEAR(batt_esr_step(&st, 48.0f, 10.0f, 0.0f), 48.0f, 1e-5f);
	ASSERT_TRUE(!st.meas_valid && (st.status_flags & BATT_ESR_STATUS_MEAS_VALID) == 0U &&
			(st.status_flags & BATT_ESR_STATUS_DISCONTINUITY) != 0U);
	ASSERT_NEAR(batt_esr_step(&st, 48.0f, 10.0f, NAN), 48.0f, 1e-5f);

	// Contradictory physics (voltage rises as load increases): flags poor fit and withholds comp.
	for (int k = 0; k < 2000; k++) {
		float ib = ((k / 100) % 2 == 0) ? 35.0f : 0.0f;
		batt_esr_step(&st, 48.0f + ib * 0.05f, ib, 0.01f);
	}
	ASSERT_TRUE(!st.est_valid && !st.compensated);
	ASSERT_TRUE((st.status_flags & BATT_ESR_STATUS_POOR_FIT) != 0U);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st), 0.0f, 1e-6f);

	// Poor fit in the hysteresis band [CONTRA_R2, MIN_R2) keeps prior est_valid, flags
	// POOR_FIT, and persists across subsequent low-excitation idle until a good fit clears it.
	batt_esr_state_t st_hyst;
	batt_esr_init(&st_hyst);
	for (int k = 0; k < 800; k++) {
		float ib = ((k / 100) % 2 == 0) ? 30.0f : 0.0f;
		batt_esr_step(&st_hyst, 48.0f - ib * 0.08f, ib, 0.01f);
	}
	ASSERT_TRUE(st_hyst.est_valid);
	st_hyst.s_ii = 100.0f;
	st_hyst.s_iv = 10.0f;
	st_hyst.s_vv = 4.0f; // R^2 = 100 / 400 = 0.25 in [CONTRA_R2=0.15, MIN_R2=0.50)
	st_hyst.x2_env = 1.0f;
	batt_esr_step(&st_hyst, 48.0f - 0.1f, 1.0f, 0.01f);
	ASSERT_TRUE(st_hyst.est_valid && st_hyst.poor_fit);
	ASSERT_TRUE((st_hyst.status_flags & BATT_ESR_STATUS_POOR_FIT) != 0U);
	for (int k = 0; k < 500; k++) {
		batt_esr_step(&st_hyst, 48.0f, 0.0f, 0.01f);
	}
	ASSERT_TRUE(st_hyst.poor_fit && st_hyst.low_excitation);
	ASSERT_TRUE((st_hyst.status_flags & (BATT_ESR_STATUS_POOR_FIT | BATT_ESR_STATUS_LOW_EXCITATION)) ==
			(BATT_ESR_STATUS_POOR_FIT | BATT_ESR_STATUS_LOW_EXCITATION));
	for (int k = 0; k < 4000; k++) {
		float ib = ((k / 100) % 2 == 0) ? 30.0f : 0.0f;
		batt_esr_step(&st_hyst, 48.0f - ib * 0.08f, ib, 0.01f);
	}
	ASSERT_TRUE(st_hyst.est_valid && !st_hyst.poor_fit);
	ASSERT_TRUE((st_hyst.status_flags & BATT_ESR_STATUS_POOR_FIT) == 0U);

	// Override policy sanitization, clamping (25% of V_in), 0 V floor, FLT_MAX, and reset.
	batt_esr_set_override(&st, true, -1.0f);
	ASSERT_NEAR(batt_esr_get_override_resistance(&st), 0.0f, 1e-6f);
	batt_esr_set_override(&st, true, NAN);
	ASSERT_NEAR(batt_esr_get_override_resistance(&st), 0.0f, 1e-6f);
	batt_esr_set_override(&st, true, -0.0f);
	ASSERT_TRUE(!signbit(batt_esr_get_override_resistance(&st)));
	batt_esr_set_override(&st, true, 0.5f);
	ASSERT_NEAR(batt_esr_compensate(&st, 40.0f, 100.0f), 50.0f, 1e-4f);  // +25% clamp
	ASSERT_NEAR(batt_esr_compensate(&st, 40.0f, -100.0f), 30.0f, 1e-4f); // -25% clamp
	ASSERT_NEAR(batt_esr_compensate(&st, FLT_MAX, 50.0f), FLT_MAX, 1.0f);
	ASSERT_NEAR(batt_esr_compensate(&st, FLT_MAX, FLT_MAX), FLT_MAX, 1.0f);
	batt_esr_set_override(&st, true, 1.2f);
	ASSERT_NEAR(batt_esr_get_override_resistance(&st), 1.2f, 1e-6f);
	ASSERT_NEAR(batt_esr_get_usable_resistance(&st, 12.0f), 0.5f, 1e-6f);
	ASSERT_NEAR(batt_esr_get_usable_resistance(&st, 48.0f), 1.2f, 1e-6f);

	// Clamping observability when override exceeds r_max(v_in).
	batt_esr_state_t st_clamp;
	batt_esr_init(&st_clamp);
	batt_esr_set_override(&st_clamp, true, 3.0f);
	batt_esr_step(&st_clamp, 48.0f, 1.0f, 0.01f);
	ASSERT_TRUE(st_clamp.comp_clamped && (st_clamp.status_flags & BATT_ESR_STATUS_COMP_CLAMPED) != 0U);

	// Sustained discharge keeps an unsagged reference for the plausibility ceiling (15 V, 5 A, 560 mOhm).
	batt_esr_state_t st_sustained;
	batt_esr_init(&st_sustained);
	batt_esr_set_override(&st_sustained, true, 0.56f);
	float v_sust_comp = 0.0f;
	for (int k = 0; k < 1000; k++) {
		v_sust_comp = batt_esr_step(&st_sustained, 12.2f, 5.0f, 0.01f);
	}
	ASSERT_NEAR(v_sust_comp, 15.0f, 0.05f);
	ASSERT_TRUE(!st_sustained.comp_clamped);

	// Physically implausible fitted slope (> r_max) is rejected instead of claiming confident clamped ESR.
	batt_esr_state_t st_implaus;
	batt_esr_init(&st_implaus);
	for (int k = 0; k < 2000; k++) {
		float ib = ((k / 100) % 2 == 0) ? 2.0f : 0.0f;
		batt_esr_step(&st_implaus, 48.0f - ib * 3.0f, ib, 0.01f);
	}
	ASSERT_TRUE(!st_implaus.est_valid && !st_implaus.compensated);
	ASSERT_TRUE((st_implaus.status_flags & BATT_ESR_STATUS_POOR_FIT) != 0U);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_implaus), 0.0f, 1e-6f);

	batt_esr_reset(&st);
	ASSERT_TRUE(st.override_enabled);
	ASSERT_NEAR(batt_esr_get_override_resistance(&st), 1.2f, 1e-6f);
	ASSERT_NEAR(batt_esr_get_usable_resistance(&st, 48.0f), 1.2f, 1e-6f);
	batt_esr_set_override(&st, false, 0.0f);
	ASSERT_NEAR(batt_esr_get_override_resistance(&st), 0.0f, 1e-6f);
}

static void test_display_voltage_selection(void) {
	batt_esr_state_t st;
	batt_esr_init(&st);
	batt_esr_step(&st, 42.0f, 20.0f, 0.01f);
	float display = batt_esr_display_voltage_step(&st, 0.0f, 0.25f);
	ASSERT_NEAR(display, 42.0f, 1e-5f);

	// Enabling compensation and losing current both feed the same display filter.
	batt_esr_set_override(&st, true, 0.3f);
	batt_esr_step(&st, 42.0f, 20.0f, 0.01f);
	display = batt_esr_display_voltage_step(&st, display, 0.25f);
	ASSERT_NEAR(display, 43.5f, 1e-5f);
	batt_esr_step(&st, 41.5f, NAN, 0.01f);
	ASSERT_TRUE(st.v_valid && !st.i_valid && !st.meas_valid && !st.compensated);
	display = batt_esr_display_voltage_step(&st, display, 0.25f);
	ASSERT_NEAR(display, 43.0f, 1e-5f);
	for (int k = 0; k < 100; k++) {
		batt_esr_step(&st, 40.0f, NAN, 0.01f);
		display = batt_esr_display_voltage_step(&st, display, 0.25f);
	}
	ASSERT_NEAR(display, 40.0f, 1e-4f);
	batt_esr_step(&st, 40.0f, 20.0f, 0.01f);
	display = batt_esr_display_voltage_step(&st, display, 0.25f);
	ASSERT_NEAR(display, 41.5f, 1e-4f);

	// Let the CAN discontinuity holdoff expire so the outlier reaches EWLS.
	for (int k = 0; k < 100; k++) {
		batt_esr_step(&st, 40.0f, 20.0f, 0.01f);
	}
	ASSERT_TRUE(st.holdoff_s == 0.0f);
	// A rejected finite pair must hold even though v_comp contains terminal voltage.
	batt_esr_step(&st, 50.0f, 1.0e22f, 0.01f);
	ASSERT_TRUE(st.v_valid && st.i_valid && !st.meas_valid);
	ASSERT_NEAR(batt_esr_display_voltage_step(&st, display, 0.25f), display, 1e-6f);
	batt_esr_step(&st, NAN, 20.0f, 0.01f);
	ASSERT_NEAR(batt_esr_display_voltage_step(&st, display, 0.25f), display, 1e-6f);

	// A new pack can seed from voltage alone, including with compensation disabled.
	batt_esr_init(&st);
	ASSERT_NEAR(batt_esr_display_voltage_step(&st, 0.0f, 0.25f), 0.0f, 1e-6f);
	batt_esr_set_override(&st, true, 0.0f);
	batt_esr_step(&st, 51.0f, NAN, 0.01f);
	ASSERT_NEAR(batt_esr_display_voltage_step(&st, 0.0f, 0.25f), 51.0f, 1e-6f);
}

static void test_overflow_asymmetric_excitation_and_gain_error(void) {
	// 1) Finite outlier large enough to overflow sufficient statistics resets regression state
	// AND rejects the offending outlier sample from compensation / meas_valid.
	batt_esr_state_t st_ovf;
	batt_esr_init(&st_ovf);
	for (int k = 0; k < 800; k++) {
		float ib = ((k / 100) % 2 == 0) ? 25.0f : 0.0f;
		batt_esr_step(&st_ovf, 48.0f - ib * 0.08f, ib, 0.01f);
	}
	ASSERT_TRUE(st_ovf.est_valid);
	const float v_ovf_out = batt_esr_step(&st_ovf, 48.0f, 1.0e22f, 0.01f);
	ASSERT_NEAR(v_ovf_out, 48.0f, 1e-5f);
	ASSERT_TRUE(!st_ovf.meas_valid && !st_ovf.compensated && !st_ovf.filter_valid && st_ovf.poor_fit &&
			(st_ovf.status_flags & BATT_ESR_STATUS_MEAS_VALID) == 0U &&
			(st_ovf.status_flags & BATT_ESR_STATUS_DISCONTINUITY) != 0U);
	ASSERT_TRUE(isfinite(st_ovf.s_ii) && isfinite(st_ovf.s_iv) && isfinite(st_ovf.s_vv));
	for (int k = 0; k < 2000; k++) {
		float ib = ((k / 120) % 2 == 0) ? 30.0f : 0.0f;
		batt_esr_step(&st_ovf, 48.0f - ib * 0.08f, ib, 0.01f);
	}
	ASSERT_TRUE(st_ovf.est_valid && !st_ovf.poor_fit);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_ovf), 0.08f, 0.005f);

	// 2) Asymmetric high-to-low excitation: 40 A cold pulses (120 mOhm) followed by 5 A warm pulses (60 mOhm).
	// High historical I^2 weight slows adaptation well past 30 s (~125 s equal-weight crossover).
	batt_esr_state_t st_asym;
	batt_esr_init(&st_asym);
	for (int k = 0; k < 6000; k++) {
		float ib = ((k / 120) % 2 == 0) ? 40.0f : 0.0f;
		batt_esr_step(&st_asym, 48.0f - ib * 0.12f, ib, 0.01f);
	}
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_asym), 0.12f, 0.005f);
	for (int k = 0; k < 3000; k++) { // 30 s at 5 A is still heavily weighted toward old 120 mOhm
		float ib = ((k / 120) % 2 == 0) ? 5.0f : 0.0f;
		batt_esr_step(&st_asym, 48.0f - ib * 0.06f, ib, 0.01f);
	}
	ASSERT_TRUE(batt_esr_get_learned_resistance(&st_asym) > 0.105f);
	for (int k = 0; k < 21000; k++) { // 240 s total at 5 A allows new excitation to dominate
		float ib = ((k / 120) % 2 == 0) ? 5.0f : 0.0f;
		batt_esr_step(&st_asym, 48.0f - ib * 0.06f, ib, 0.01f);
	}
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_asym), 0.06f, 0.005f);

	// 3) Identifiability limit under systematic current gain scaling (I_meas = 0.8 * I_true):
	// EWLS learns R_true / 0.8 with R^2 > 0.99 while sag compensation cancels gain error.
	batt_esr_state_t st_gain;
	batt_esr_init(&st_gain);
	const float r_true = 0.08f;
	const float k_gain = 0.8f;
	float v_comp = 0.0f;
	for (int k = 0; k < 2000; k++) {
		float i_true = ((k / 120) % 2 == 0) ? 30.0f : 0.0f;
		v_comp = batt_esr_step(&st_gain, 48.0f - i_true * r_true, i_true * k_gain, 0.01f);
	}
	ASSERT_TRUE(st_gain.est_valid && batt_esr_get_r_squared(&st_gain) > 0.99f);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&st_gain), r_true / k_gain, 0.004f);
	ASSERT_NEAR(batt_esr_step(&st_gain, 48.0f - 30.0f * r_true, 30.0f * k_gain, 0.01f), 48.0f, 0.1f);
	(void)v_comp;
}

static void test_esr_can_mode_and_discontinuity_holdoff(void) {
	batt_esr_state_t esr;
	batt_esr_init(&esr);
	esr.r_ohm = 0.12f;
	esr.est_valid = true;
	esr.filter_valid = true;
	esr.v_fast = 54.0f;
	esr.v_slow = 54.0f;
	esr.i_fast = 30.0f;
	esr.i_slow = 30.0f;

	// CAN peer disappears (i_batt jumps 30 A -> 0 A without V_in change): holdoff
	// suppresses adaptation even across a large current excursion, then resumes afterward.
	batt_esr_notify_discontinuity(&esr);
	for (int i = 0; i < 45; i++) {
		batt_esr_step_can(&esr, 54.0f, 30.0f, 0.01f, true);
	}
	ASSERT_NEAR(esr.r_ohm, 0.12f, 1e-6f);
	ASSERT_TRUE(esr.update_count == 0U);

	for (int i = 0; i < 15; i++) {
		batt_esr_step_can(&esr, 54.0f, 0.0f, 0.01f, true);
	}
	for (int cyc = 0; cyc < 3; cyc++) {
		for (int i = 0; i < 150; i++) {
			batt_esr_step_can(&esr, 54.0f - 30.0f * 0.12f, 30.0f, 0.01f, true);
		}
		for (int i = 0; i < 150; i++) {
			batt_esr_step_can(&esr, 54.0f, 0.0f, 0.01f, true);
		}
	}
	ASSERT_TRUE(esr.update_count > 0U && esr.est_valid);
	ASSERT_NEAR(esr.r_ohm, 0.12f, 0.02f);

	// Dual-rate CAN mode learns cleanly from 100 Hz steps.
	batt_esr_state_t esr_can;
	batt_esr_init(&esr_can);
	const float r_true = 0.08f;
	const float v_ocv = 48.0f;
	for (int cyc = 0; cyc < 10; cyc++) {
		for (int k = 0; k < 150; k++) {
			batt_esr_step_can(&esr_can, v_ocv - 30.0f * r_true, 30.0f, 0.01f, true);
		}
		for (int k = 0; k < 150; k++) {
			batt_esr_step_can(&esr_can, v_ocv, 0.0f, 0.01f, true);
		}
	}
	ASSERT_TRUE(esr_can.est_valid);
	ASSERT_NEAR(batt_esr_get_learned_resistance(&esr_can), r_true, 0.01f);
}

static void test_coulomb_integration_rest_and_charger(void) {
	batt_soc_state_t st;
	batt_soc_init(&st);
	const float dt = 0.01f;
	const int cells = 12;
	const float ah_cfg = 50.0f;

	for (int k = 0; k < 300; k++) {
		batt_soc_step(&st, BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
				cells * 4.00f, 0.0f, 0.0f, dt);
	}
	ASSERT_TRUE(st.initialized);
	const float ah_start = st.ah_left;

	// 1 hour at 0.5 A on a 50 Ah pack verifies Kahan compensated Ah integration at 100 Hz.
	const float dah = (0.5f * dt) / 3600.0f;
	for (int k = 0; k < 360000; k++) {
		batt_soc_step(&st, BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
				cells * 3.95f, 0.5f, dah, dt);
	}
	ASSERT_NEAR(ah_start - st.ah_left, 0.500f, 0.005f);

	// Rest OCV correction pulls drifted Li-ion SoC toward relaxed OCV.
	batt_soc_set_soc(&st, 0.30f);
	for (int k = 0; k < 12000; k++) {
		batt_soc_step(&st, BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
				cells * 4.05f, 0.0f, 0.0f, dt);
	}
	ASSERT_TRUE(st.soc > 0.70f);

	// LiFePO4 holds flat plateau at rest without drifting toward voltage noise.
	batt_soc_state_t lfp;
	batt_soc_init(&lfp);
	for (int k = 0; k < 300; k++) {
		batt_soc_step(&lfp, BATTERY_TYPE_LIIRON_2_6__3_6, cells, 20.0f,
				cells * 3.30f, 0.0f, 0.0f, dt);
	}
	batt_soc_set_soc(&lfp, 0.45f);
	for (int k = 0; k < 6000; k++) {
		batt_soc_step(&lfp, BATTERY_TYPE_LIIRON_2_6__3_6, cells, 20.0f,
				cells * 3.32f, 0.0f, 0.0f, dt);
	}
	ASSERT_NEAR(lfp.soc, 0.45f, 0.02f);

	// External charger ramp while controller sees 0 A recovers SoC upward.
	batt_soc_state_t chg;
	batt_soc_init(&chg);
	float v_cell = 3.70f;
	for (int k = 0; k < 300; k++) {
		batt_soc_step(&chg, BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
				cells * v_cell, 0.0f, 0.0f, dt);
	}
	batt_soc_set_soc(&chg, 0.25f);
	for (int k = 0; k < 6000; k++) {
		v_cell += 0.005f * dt;
		batt_soc_step(&chg, BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
				cells * v_cell, 0.0f, 0.0f, dt);
	}
	ASSERT_TRUE(chg.soc > 0.60f);
}

static void test_ocv_rest_drift_direction(float direction) {
	const int cells = 15;
	batt_ocv_state_t lrn;
	batt_ocv_collect_t col;
	ASSERT_TRUE(batt_ocv_init(&lrn, BATTERY_TYPE_LIION_3_0__4_2, cells, 6.0f));
	batt_ocv_collect_reset(&col);
	for (int k = 0; k < 200; k++) {
		batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, false, 0.0f, 0.0f, 0.5f, true, false);
	}
	ASSERT_TRUE(col.rest_qualified);

	float v_cell = 3.80f;
	bool drift_reset = false;
	for (int k = 0; k < 100 && !drift_reset; k++) {
		v_cell += direction * 0.0005f;
		batt_ocv_collect_step(&col, &lrn, cells * v_cell, cells * v_cell, false, 0.0f, 0.0f, 0.5f, true, false);
		drift_reset = col.rest_time_s == 0.0f && !col.rest_qualified;
	}
	ASSERT_TRUE(drift_reset);
	ASSERT_NEAR(col.rest_time_s, 0.0f, 0.0f);
	ASSERT_TRUE(!col.rest_qualified);

	int stable_steps = 0;
	bool requalified = false;
	for (int k = 0; k < 400 && !requalified; k++) {
		batt_ocv_collect_step(&col, &lrn, cells * v_cell, cells * v_cell, false, 0.0f, 0.0f, 0.5f, true, false);
		if (col.rest_time_s == 0.0f) {
			stable_steps = 0;
		} else {
			stable_steps++;
	}
		if (col.rest_qualified) {
			ASSERT_TRUE(stable_steps >= (int)(BATT_OCV_REST_DWELL_S / 0.5f));
			requalified = true;
		}
	}
	ASSERT_TRUE(requalified);
}

static void test_ocv_learning_collector_and_eeprom(void) {
	const int cells = 15;
	const float ah_cfg = 6.0f;
	batt_ocv_state_t lrn;
	batt_ocv_collect_t col;
	ASSERT_TRUE(batt_ocv_init(&lrn, BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg));
	batt_ocv_collect_reset(&col);

	// Rest at 4.10 V/cell, discharge, and rest at 3.80 V/cell emits a learned update.
	for (int k = 0; k < 200; k++) {
		batt_ocv_collect_step(&col, &lrn, cells * 4.10f, cells * 4.10f, false, 0.0f, 0.0f, 0.5f, true, false);
	}
	ASSERT_TRUE(col.rest_qualified && col.has_anchor);
	for (int k = 0; k < 720; k++) {
		batt_ocv_collect_step(&col, &lrn, cells * 3.70f, cells * 3.70f, false, 18.0f,
				(18.0f * 0.5f) / 3600.0f, 0.5f, true, false);
	}
	for (int k = 0; k < 260; k++) {
		batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, false, 0.0f, 0.0f, 0.5f, true, false);
	}
	ASSERT_TRUE(lrn.update_count == 1U);
	test_ocv_rest_drift_direction(1.0f);
	test_ocv_rest_drift_direction(-1.0f);

	// Observe intervals across the pack span to activate a curve with useful coverage.
	ASSERT_TRUE(batt_ocv_observe(&lrn, 4.14f, 4.00f, 0.8f));
	ASSERT_TRUE(batt_ocv_observe(&lrn, 4.00f, 3.84f, 0.9f));
	ASSERT_TRUE(batt_ocv_observe(&lrn, 3.84f, 3.68f, 1.0f));
	ASSERT_TRUE(batt_ocv_observe(&lrn, 3.68f, 3.50f, 1.0f));
	ASSERT_TRUE(batt_ocv_observe(&lrn, 3.50f, 3.30f, 0.7f));
	ASSERT_TRUE(batt_ocv_observe(&lrn, 3.45f, 3.22f, 0.55f));
	ASSERT_TRUE(!batt_ocv_observe(&lrn, 3.45f, 3.22f, 5.0f));
	ASSERT_TRUE(batt_ocv_observe(&lrn, 4.22f, 4.02f, 1.0f));
	batt_ocv_curve_t curve;
	const float cov = batt_ocv_export(&lrn, true, &curve);
	ASSERT_TRUE(curve.valid && cov >= BATT_OCV_ACTIVE_MIN_COV);
	ASSERT_TRUE(curve.q_cum[BATT_OCV_BINS - 1] == 65535U);
	ASSERT_TRUE(curve.wh_cum[BATT_OCV_BINS - 1] == 65535U);

	float soc = 0.0f, wl = 0.0f, wr = 0.0f;
	ASSERT_TRUE(batt_ocv_eval_v(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			3.20f, &soc, &wl, &wr));
	ASSERT_NEAR(soc, 0.0f, 1e-6f);
	ASSERT_NEAR(wl, 0.0f, 1e-6f);
	ASSERT_NEAR(wr, 0.0f, 1e-6f);
	ASSERT_TRUE(batt_ocv_eval_v(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			4.20f, &soc, &wl, &wr));
	ASSERT_NEAR(soc, 1.0f, 1e-6f);
	ASSERT_NEAR(wl, 1.0f, 1e-6f);
	ASSERT_NEAR(wr, batt_ocv_curve_wh_total(&curve), 0.01f);
	ASSERT_TRUE(batt_ocv_eval_soc(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			0.0f, 0.0f, &wl, &wr));
	ASSERT_NEAR(wl, 0.0f, 1e-6f);
	ASSERT_NEAR(wr, 0.0f, 1e-6f);
	ASSERT_TRUE(batt_ocv_eval_soc(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			1.0f, batt_ocv_curve_q_total(&curve), &wl, &wr));
	ASSERT_NEAR(wl, 1.0f, 1e-6f);
	ASSERT_NEAR(wr, batt_ocv_curve_wh_total(&curve), 0.01f);
	for (int boundary = 2; boundary < BATT_OCV_BINS - 1; boundary += 4) {
		const float q_scaled = (float)curve.q_cum[boundary] + 0.25f;
		const float point_soc = q_scaled * (1.0f / 65535.0f);
		int expected_i = 0;
		const uint32_t q_ceil = (uint32_t)q_scaled + 1U;
		while (expected_i < BATT_OCV_BINS - 1 &&
				(uint32_t)curve.q_cum[expected_i] < q_ceil) expected_i++;
		const uint16_t q_lo = expected_i > 0 ? curve.q_cum[expected_i - 1] : 0U;
		const uint16_t wh_lo = expected_i > 0 ? curve.wh_cum[expected_i - 1] : 0U;
		const uint16_t dq = curve.q_cum[expected_i] > q_lo ?
				(uint16_t)(curve.q_cum[expected_i] - q_lo) : 0U;
		const float frac = dq > 0U ? (q_scaled - (float)q_lo) / (float)dq : 0.0f;
		float expected_wh = ((float)wh_lo + frac * (float)(curve.wh_cum[expected_i] - wh_lo)) /
				65535.0f;
		utils_truncate_number(&expected_wh, 0.0f, 1.0f);
		ASSERT_TRUE(batt_ocv_eval_soc(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
				point_soc, -1.0f, &wl, NULL));
		ASSERT_NEAR(wl, expected_wh, 1e-6f);
	}

	// Invalid total energy rejects both evaluators without changing any output.
	batt_ocv_curve_t invalid_curve = curve;
	invalid_curve.wh_cum[BATT_OCV_BINS - 1] = 0U;
	float out_a = 11.0f, out_l = 22.0f, out_r = 33.0f;
	ASSERT_TRUE(!batt_ocv_eval_v(&invalid_curve, BATTERY_TYPE_LIION_3_0__4_2,
			cells, 3.80f, &out_a, &out_l, &out_r));
	ASSERT_NEAR(out_a, 11.0f, 0.0f);
	ASSERT_NEAR(out_l, 22.0f, 0.0f);
	ASSERT_NEAR(out_r, 33.0f, 0.0f);
	invalid_curve = curve;
	invalid_curve.wh_total = 0.0f;
	ASSERT_TRUE(!batt_ocv_eval_v(&invalid_curve, BATTERY_TYPE_LIION_3_0__4_2,
			cells, 3.80f, NULL, NULL, NULL));
	ASSERT_TRUE(!batt_ocv_eval_soc(&invalid_curve, BATTERY_TYPE_LIION_3_0__4_2,
			cells, 0.5f, 1.0f, &out_l, &out_r));
	ASSERT_NEAR(out_l, 22.0f, 0.0f);
	ASSERT_NEAR(out_r, 33.0f, 0.0f);

	ASSERT_TRUE(batt_ocv_eval_v(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			3.85f, &soc, &wl, &wr));
	float il = 0.0f, iw = 0.0f;
	ASSERT_TRUE(batt_ocv_eval_soc(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			soc, soc * batt_ocv_curve_q_total(&curve), &il, &iw));
	ASSERT_NEAR(il, wl, 0.01f);
	ASSERT_NEAR(iw, wr, 1.0f);
	float full_wh = 0.0f;
	ASSERT_TRUE(batt_ocv_eval_v(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			4.20f, NULL, NULL, &full_wh));
	float big_l = 0.0f, big_w = 0.0f;
	ASSERT_TRUE(batt_ocv_eval_soc(&curve, BATTERY_TYPE_LIION_3_0__4_2, cells,
			0.5f, 100.0f, &big_l, &big_w));
	ASSERT_NEAR(big_l, 1.0f, 1e-4f);
	ASSERT_NEAR(big_w, full_wh, 1.0f);

	// A learned curve seeds and corrects the Coulomb estimate and level.
	batt_ocv_curve_t shifted = curve;
	float q_cum = 0.0f, wh_cum = 0.0f;
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		const float q_eff = (i < 10) ? 0.1f : 0.6f;
		const float b0 = BATT_OCV_LIION_VMIN + (float)i *
				((BATT_OCV_LIION_VMAX - BATT_OCV_LIION_VMIN) / (float)BATT_OCV_BINS);
		const float v_mid = (b0 + 0.5f *
				((BATT_OCV_LIION_VMAX - BATT_OCV_LIION_VMIN) / (float)BATT_OCV_BINS)) *
				(float)cells;
		q_cum += q_eff;
		wh_cum += q_eff * v_mid;
		shifted.q_cum[i] = (uint16_t)lroundf((q_cum / 7.0f) * 65535.0f);
		shifted.wh_cum[i] = (uint16_t)lroundf((wh_cum / (7.0f * cells * 3.7f)) * 65535.0f);
	}
	shifted.q_total = 7.0f;
	shifted.wh_total = 7.0f * cells * 3.7f;
	shifted.q_cum[BATT_OCV_BINS - 1] = 65535U;
	shifted.wh_cum[BATT_OCV_BINS - 1] = 65535U;
	const float v_test_cell = 3.70f;
	float shift_soc = 0.0f, shift_vl = 0.0f, shift_vw = 0.0f;
	ASSERT_TRUE(batt_ocv_eval_v(&shifted, BATTERY_TYPE_LIION_3_0__4_2, cells,
			v_test_cell, &shift_soc, &shift_vl, &shift_vw));
	const float stock_soc = batt_soc_ocv_to_soc(BATTERY_TYPE_LIION_3_0__4_2, v_test_cell);
	ASSERT_TRUE(fabsf(shift_soc - stock_soc) > 0.15f);
	batt_soc_state_t cs;
	batt_soc_init(&cs);
	for (int k = 0; k < 40; k++) {
		batt_soc_step_curve(&cs, &shifted, BATTERY_TYPE_LIION_3_0__4_2,
				cells, ah_cfg, cells * v_test_cell, 0.0f, 0.0f, 0.1f);
	}
	ASSERT_TRUE(cs.initialized);
	ASSERT_NEAR(cs.soc, shift_soc, 0.01f);
	batt_soc_set_soc(&cs, stock_soc);
	for (int k = 0; k < 2000; k++) {
		batt_soc_step_curve(&cs, &shifted, BATTERY_TYPE_LIION_3_0__4_2,
				cells, ah_cfg, cells * v_test_cell, 0.0f, 0.0f, 0.1f);
	}
	ASSERT_NEAR(cs.soc, shift_soc, 0.02f);
	float c_wh = 0.0f, v_wh = 0.0f;
	const float c_lvl = batt_soc_get_level_curve(&shifted, &cs,
			BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg, cells * v_test_cell, &c_wh);
	const float v_lvl = batt_soc_voltage_level_curve(&shifted,
			BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg, cells * v_test_cell, &v_wh);
	ASSERT_NEAR(c_lvl, v_lvl, 0.03f);
	ASSERT_NEAR(c_wh, v_wh, 8.0f);

	// Mismatched curve and state arguments select the legacy voltage paths.
	batt_ocv_curve_t mismatched = shifted;
	mismatched.cells = (int16_t)(cells - 1);
	batt_soc_state_t stock_state, mismatch_state;
	batt_soc_init(&stock_state);
	batt_soc_init(&mismatch_state);
	for (int k = 0; k < 40; k++) {
		batt_soc_step(&stock_state, BATTERY_TYPE_LIION_3_0__4_2, cells,
				ah_cfg, cells * v_test_cell, 0.0f, 0.0f, 0.1f);
		batt_soc_step_curve(&mismatch_state, &mismatched,
				BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
				cells * v_test_cell, 0.0f, 0.0f, 0.1f);
	}
	ASSERT_NEAR(mismatch_state.soc, stock_state.soc, 1e-6f);
	ASSERT_NEAR(mismatch_state.ah_left, stock_state.ah_left, 1e-6f);
	float stock_v_wh = 0.0f, mismatch_v_wh = 0.0f;
	const float stock_v_level = batt_soc_voltage_level(BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, cells * v_test_cell, &stock_v_wh);
	const float mismatch_v_level = batt_soc_voltage_level_curve(&mismatched,
			BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
			cells * v_test_cell, &mismatch_v_wh);
	ASSERT_NEAR(mismatch_v_level, stock_v_level, 1e-6f);
	ASSERT_NEAR(mismatch_v_wh, stock_v_wh, 1e-4f);
	batt_soc_state_t wrong_pack_state = cs;
	wrong_pack_state.cells = (int16_t)(cells + 1);
	float legacy_wh = 0.0f, mismatch_state_wh = 0.0f;
	const float legacy_level = batt_soc_get_level(&wrong_pack_state,
			BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg, cells * v_test_cell, &legacy_wh);
	const float mismatch_state_level = batt_soc_get_level_curve(NULL, &wrong_pack_state,
			BATTERY_TYPE_LIION_3_0__4_2, cells, ah_cfg,
			cells * v_test_cell, &mismatch_state_wh);
	ASSERT_NEAR(mismatch_state_level, legacy_level, 1e-6f);
	ASSERT_NEAR(mismatch_state_wh, legacy_wh, 1e-4f);

	// Pure CRC32 encode/decode, enabled toggles, malformed records, and pack mismatches.
	uint16_t words[BATT_OCV_EE_SLOTS];
	ASSERT_TRUE(batt_ocv_encode(&lrn, true, words));
	batt_ocv_state_t dst;
	bool enabled = false;
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_OK);
	ASSERT_TRUE(enabled && dst.update_count == lrn.update_count);
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		ASSERT_NEAR(dst.q[i], lrn.q[i], 0.5f * lrn.q_usable / 1023.0f + 1e-6f);
		ASSERT_NEAR((float)dst.p[i] / 65535.0f, (float)lrn.p[i] / 65535.0f,
				(1.0f - BATT_OCV_PMIN) / 63.0f + 1e-6f);
	}
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIIRON_2_6__3_6,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_MISMATCH);
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			12, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_MISMATCH);
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg + 0.5f, &dst, &enabled) == BATT_OCV_EE_LOAD_MISMATCH);

	batt_ocv_set_encoded_enabled(words, false);
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_OK);
	ASSERT_TRUE(!enabled && dst.update_count == lrn.update_count);
	batt_ocv_set_encoded_enabled(words, true);
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_OK);
	ASSERT_TRUE(enabled && dst.update_count == lrn.update_count);

	words[0] ^= 0x0002U;
	words[25] = (uint16_t)(crc32_with_init((const uint8_t *)words, 25U * sizeof(words[0]), 0U) & 0xFFFFU);
	words[26] = (uint16_t)(crc32_with_init((const uint8_t *)words, 25U * sizeof(words[0]), 0U) >> 16);
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_EMPTY);
	ASSERT_TRUE(batt_ocv_encode(&lrn, true, words));
	words[5] ^= 0x0001U;
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_EMPTY);
	ASSERT_TRUE(batt_ocv_encode(&lrn, true, words));
	words[0] &= (uint16_t)~1U;
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_EMPTY);
	words[0] = 0U;
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_EMPTY);

	ASSERT_TRUE(batt_ocv_encode_prior(BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, true, words));
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_OK);
	ASSERT_TRUE(enabled && dst.update_count == 0U);
	words[1] = (uint16_t)(((uint16_t)BATTERY_TYPE_LIIRON_2_6__3_6 << 8) | (uint16_t)cells);
	const uint32_t crc = crc32_with_init((const uint8_t *)words, 25U * sizeof(words[0]), 0U);
	words[25] = (uint16_t)crc;
	words[26] = (uint16_t)(crc >> 16);
	ASSERT_TRUE(batt_ocv_decode(words, BATTERY_TYPE_LIION_3_0__4_2,
			cells, ah_cfg, &dst, &enabled) == BATT_OCV_EE_LOAD_EMPTY);
	ASSERT_TRUE(!batt_ocv_encode_prior(BATTERY_TYPE_LIIRON_2_6__3_6,
			cells, ah_cfg, true, words));
	ASSERT_TRUE(!batt_ocv_pack_supported(BATTERY_TYPE_LIION_3_0__4_2, 256, ah_cfg));
}

static void test_ocv_steady_load_weighting_and_standby(void) {
	const BATTERY_TYPE type = BATTERY_TYPE_LIION_3_0__4_2;
	const int cells = 12;
	batt_ocv_state_t full, low;
	ASSERT_TRUE(batt_ocv_init(&full, type, cells, 20.0f));
	ASSERT_TRUE(batt_ocv_init(&low, type, cells, 20.0f));
	float initial[BATT_OCV_BINS];
	memcpy(initial, full.q, sizeof(initial));
	const float segment_ah = 0.30f * full.q_usable;
	ASSERT_TRUE(batt_ocv_observe(&full, 4.10f, 3.80f, segment_ah));
	ASSERT_TRUE(batt_ocv_observe_weighted(&low, 4.10f, 3.80f, segment_ah, 0.20f));
	float full_change = 0.0f, low_change = 0.0f;
	for (int i = 0; i < BATT_OCV_BINS; i++) {
		full_change += fabsf(full.q[i] - initial[i]);
		low_change += fabsf(low.q[i] - initial[i]);
	}
	ASSERT_TRUE(low_change < 0.25f * full_change);
	ASSERT_TRUE(!batt_ocv_observe_weighted(&low, 4.10f, 3.80f, segment_ah, 0.0f));
	ASSERT_TRUE(!batt_ocv_observe_weighted(&low, 4.10f, 3.80f, segment_ah, -0.1f));
	ASSERT_TRUE(!batt_ocv_observe_weighted(&low, 4.10f, 3.80f, segment_ah, 1.01f));
	ASSERT_TRUE(!batt_ocv_observe_weighted(&low, 4.10f, 3.80f, segment_ah, NAN));

	batt_ocv_collect_t col;
	batt_ocv_state_t lrn;
	ASSERT_TRUE(batt_ocv_init(&lrn, type, cells, 20.0f));
	batt_ocv_collect_reset(&col);
	for (int i = 0; i < 100; i++) {
		batt_ocv_collect_step(&col, &lrn, cells * 4.10f, cells * 4.10f, false,
				0.0f, 0.0f, 1.0f, true, false);
	}
	ASSERT_TRUE(col.has_anchor);
	float discharged_ah = 0.0f;
	bool emitted = false;
	for (int i = 0; i < 1400 && !emitted; i++) {
		const float dah = 5.0f / 3600.0f;
		discharged_ah += dah;
		const float vcomp = cells * (4.10f - 0.08f * discharged_ah);
		emitted = batt_ocv_collect_step(&col, &lrn, vcomp - 0.5f, vcomp, true,
				5.0f, dah, 1.0f, true, false);
	}
	ASSERT_TRUE(emitted && lrn.update_count == 1U);
	ASSERT_NEAR(col.load_ah, 0.0f, 1e-6f);
	ASSERT_NEAR(col.trip_ah, 0.0f, 1e-6f);
	ASSERT_NEAR(col.trip_weight, BATT_OCV_LOAD_REST_WEIGHT, 1e-6f);
	for (int i = 0; i < 100; i++) {
		batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, false,
				0.0f, 0.0f, 1.0f, true, false);
	}
	ASSERT_TRUE(lrn.update_count == 1U);

	// Invalid compensation and current reversals must not train from the load path.
	batt_ocv_collect_reset(&col);
	col.load_anchor_valid = true;
	for (int i = 0; i < 100; i++) {
		ASSERT_TRUE(!batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, false,
				5.0f, 5.0f / 3600.0f, 1.0f, true, false));
	}
	ASSERT_TRUE(lrn.update_count == 1U);
	col.load_anchor_valid = true;
	ASSERT_TRUE(!batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, true,
			0.0f, -0.001f, 1.0f, true, false));
	ASSERT_TRUE(!col.load_anchor_valid);
	col.load_anchor_valid = true;
	ASSERT_TRUE(!batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, true,
			-1.0f, 0.0f, 1.0f, true, false));
	ASSERT_TRUE(!col.load_anchor_valid);

	// Oscillating current resets the stability dwell on every sample.
	batt_ocv_collect_reset(&col);
	col.load_anchor_valid = true;
	for (int i = 0; i < 400; i++) {
		const float amps = (i & 1) ? 7.0f : 3.0f;
		ASSERT_TRUE(!batt_ocv_collect_step(&col, &lrn, cells * 3.80f, cells * 3.80f, true,
				amps, amps / 3600.0f, 1.0f, true, false));
	}
	ASSERT_TRUE(col.load_stable_s < BATT_OCV_LOAD_SETTLE_S && lrn.update_count == 1U);

	batt_ocv_state_t standby_lrn;
	const int standby_cells = 15;
	const float standby_ah = 6.0f;
	ASSERT_TRUE(batt_ocv_init(&standby_lrn, type, standby_cells, standby_ah));
	ASSERT_TRUE(batt_ocv_observe(&standby_lrn, 4.14f, 4.00f, 0.8f));
	ASSERT_TRUE(batt_ocv_observe(&standby_lrn, 4.00f, 3.84f, 0.9f));
	ASSERT_TRUE(batt_ocv_observe(&standby_lrn, 3.84f, 3.68f, 1.0f));
	ASSERT_TRUE(batt_ocv_observe(&standby_lrn, 3.68f, 3.50f, 1.0f));
	ASSERT_TRUE(batt_ocv_observe(&standby_lrn, 3.50f, 3.30f, 0.7f));
	ASSERT_TRUE(batt_ocv_observe(&standby_lrn, 3.45f, 3.22f, 0.55f));
	batt_ocv_curve_t curve;
	ASSERT_TRUE(batt_ocv_export(&standby_lrn, true, &curve) >= BATT_OCV_ACTIVE_MIN_COV);
	batt_soc_state_t soc;
	batt_soc_init(&soc);
	soc.initialized = true;
	soc.type = type;
	soc.cells = standby_cells;
	soc.ah_usable = standby_lrn.q_usable;
	batt_soc_set_soc(&soc, 0.85f);
	soc.v_filt_valid = true;
	soc.v_cell_filt = 3.85f;
	const float ah_before = soc.ah_left;
	float ocv_soc = 0.0f;
	ASSERT_TRUE(batt_ocv_eval_v(&curve, type, standby_cells, 3.68f, &ocv_soc, NULL, NULL));
	for (int i = 0; i < 6000; i++) {
		batt_soc_step_curve(&soc, &curve, type, standby_cells, standby_ah, standby_cells * 3.68f,
				0.0f, 0.0f, 0.1f);
	}
	ASSERT_TRUE(soc.ah_left < ah_before);
	ASSERT_NEAR(soc.soc, ocv_soc, 0.08f);
	ASSERT_NEAR(soc.ah_comp, 0.0f, 1e-6f);
}

int main(void) {
	test_instantaneous_resistive_sag_and_regen();
	test_thevenin_first_and_second_order_polarization();
	test_noise_quantization_and_vi_lag();
	test_irregular_dt_and_missing_discontinuities();
	test_zero_excitation_and_constant_load();
	test_thermal_and_soc_resistance_drift();
	test_display_voltage_selection();
	test_pack_diversity_and_config_independence();
	test_startup_reset_override_poor_fit_and_edges();
	test_overflow_asymmetric_excitation_and_gain_error();
	test_esr_can_mode_and_discontinuity_holdoff();
	test_coulomb_integration_rest_and_charger();
	// Simulated CAN peer-set change: batt_esr_reset clears learned stats but preserves override.
	{
		batt_esr_state_t st_peer;
		batt_esr_init(&st_peer);
		for (int k = 0; k < 2000; k++) {
			float ib = ((k / 100) % 2 == 0) ? 20.0f : 0.0f;
			batt_esr_step_can(&st_peer, 48.0f - ib * 0.10f, ib, 0.01f, false);
		}
		ASSERT_TRUE(st_peer.est_valid && batt_esr_get_learned_resistance(&st_peer) > 0.05f);
		batt_esr_set_override(&st_peer, true, 0.08f);
		batt_esr_reset(&st_peer);
		ASSERT_TRUE(!st_peer.est_valid && batt_esr_get_learned_resistance(&st_peer) == 0.0f);
		ASSERT_TRUE(st_peer.override_enabled && fabsf(st_peer.r_override_ohm - 0.08f) < 1e-6f);
		ASSERT_TRUE(st_peer.s_ii == 0.0f && st_peer.s_iv == 0.0f && st_peer.s_vv == 0.0f);
	}

	// Booting under load must not seed sagged SoC; it waits until calm rest.
	{
		batt_soc_state_t boot_load;
		batt_soc_init(&boot_load);
		for (int k = 0; k < 500; k++) {
			batt_soc_step(&boot_load, BATTERY_TYPE_LIION_3_0__4_2, 12, 20.0f,
					12 * 3.45f, 30.0f, 0.0f, 0.01f);
		}
		ASSERT_TRUE(!boot_load.initialized);
		for (int k = 0; k < 200; k++) {
			batt_soc_step(&boot_load, BATTERY_TYPE_LIION_3_0__4_2, 12, 20.0f,
					12 * 3.95f, 0.0f, 0.0f, 0.01f);
		}
		ASSERT_TRUE(boot_load.initialized && boot_load.soc > 0.65f);
	}

	// Realistic noisy external-charge ramp (+0.0002 V/cell/s) recovers SoC upward.
	{
		batt_soc_state_t chg_noisy;
		batt_soc_init(&chg_noisy);
		float vc = 3.65f;
		for (int k = 0; k < 300; k++) {
			batt_soc_step(&chg_noisy, BATTERY_TYPE_LIION_3_0__4_2, 12, 20.0f,
					12 * vc, 0.0f, 0.0f, 0.01f);
		}
		batt_soc_set_soc(&chg_noisy, 0.20f);
		for (int k = 0; k < 150000; k++) {
			vc += 0.0002f * 0.01f;
			const float noise = ((k & 1) ? 0.002f : -0.002f);
			batt_soc_step(&chg_noisy, BATTERY_TYPE_LIION_3_0__4_2, 12, 20.0f,
					12 * (vc + noise), 0.0f, 0.0f, 0.01f);
		}
		ASSERT_TRUE(chg_noisy.soc > 0.45f);
	}

	test_ocv_learning_collector_and_eeprom();
	test_ocv_steady_load_weighting_and_standby();
	// BLDC-204: reject >1.35x prior capacity and abort charge-contaminated trips; verify A/B seq+CRC.
	{
		batt_ocv_state_t ocv;
		ASSERT_TRUE(batt_ocv_init(&ocv, BATTERY_TYPE_LIION_3_0__4_2, 12, 20.0f));
		// Full-range discharge with 2.0x usable Ah must be rejected.
		ASSERT_TRUE(!batt_ocv_observe(&ocv, 4.10f, 3.30f, 2.0f * ocv.q_usable));

		// Charge-contaminated trip (voltage rises > 0.05 V/cell above anchor) aborts trip.
		batt_ocv_collect_t col;
		batt_ocv_collect_reset(&col);
		// Qualify anchor at 3.60 V/cell rest.
		for (int k = 0; k < 12000; k++) {
			batt_ocv_collect_step(&col, &ocv, 12 * 3.60f, 12 * 3.60f, true, 0.0f, 0.0f, 0.01f, true, false);
		}
		ASSERT_TRUE(col.has_anchor);
		// Start trip with brief load, then voltage rises +0.10 V/cell (unseen charge).
		batt_ocv_collect_step(&col, &ocv, 12 * 3.60f, 12 * 3.60f, true, 2.0f, (2.0f * 0.01f) / 3600.0f, 0.01f, true, false);
		ASSERT_TRUE(col.in_trip);
		for (int k = 0; k < 2000; k++) {
			batt_ocv_collect_step(&col, &ocv, 12 * 3.72f, 12 * 3.72f, true, 0.0f, 0.0f, 0.01f, true, false);
		}
		ASSERT_TRUE(!col.in_trip);

		// A/B sequence + CRC validation catches torn records.
		uint16_t rec[BATT_OCV_EE_SLOTS];
		ASSERT_TRUE(batt_ocv_encode(&ocv, true, rec));
		batt_ocv_set_encoded_seq(rec, 7U);
		ASSERT_TRUE(batt_ocv_validate_encoded(rec));
		ASSERT_TRUE(batt_ocv_get_encoded_seq(rec) == 7U);
		rec[10] ^= 1U;
		ASSERT_TRUE(!batt_ocv_validate_encoded(rec));
	}

	if (g_failures > 0) {
		fprintf(stderr, "batt_soc tests FAILED (%d failures)\n", g_failures);
		return 1;
	}
	printf("batt_soc tests PASSED\n");
	return 0;
}
