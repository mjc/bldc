#include "test_harness.h"
#include "imu.h"
#include "hw.h"
#include "digital_filter.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

// Linker-wrapped digital_filter functions to verify thread ownership and coefficient
// consistency during concurrent updates without modifying production code.
extern void __real_biquad_config(Biquad *biquad, BiquadType type, float Fc);
extern float __real_biquad_process(Biquad *biquad, float in);

static int g_biquad_config_calls = 0;
static int g_in_biquad_config = 0;
static bool g_enforce_thread_check = false;
static pthread_mutex_t g_bq_obs_mtx = PTHREAD_MUTEX_INITIALIZER;
static Biquad *g_first_biquad_ptr = NULL;
static Biquad g_last_processed_biquad;

void __wrap_biquad_config(Biquad *biquad, BiquadType type, float Fc) {
	__atomic_add_fetch(&g_in_biquad_config, 1, __ATOMIC_SEQ_CST);
	__atomic_add_fetch(&g_biquad_config_calls, 1, __ATOMIC_RELAXED);

	if (__atomic_load_n(&g_enforce_thread_check, __ATOMIC_ACQUIRE) &&
			__atomic_load_n(&g_test.imu_thread_running, __ATOMIC_ACQUIRE)) {
		assert(pthread_equal(pthread_self(), g_test.imu_pthread));
	}

	__real_biquad_config(biquad, type, Fc);
	__atomic_sub_fetch(&g_in_biquad_config, 1, __ATOMIC_SEQ_CST);
}

float __wrap_biquad_process(Biquad *biquad, float in) {
	assert(__atomic_load_n(&g_in_biquad_config, __ATOMIC_SEQ_CST) == 0);
	if (__atomic_load_n(&g_test.imu_thread_running, __ATOMIC_ACQUIRE)) {
		assert(pthread_equal(pthread_self(), g_test.imu_pthread));
	}

	// Every processed lowpass biquad must be configured and internally consistent:
	// a0 > 0, a1 == 2*a0, a2 == a0, and DC gain (a0+a1+a2) == (1+b1+b2).
	assert(biquad->a0 > 0.0f);
	assert(fabsf(biquad->a1 - 2.0f * biquad->a0) < 1e-6f);
	assert(fabsf(biquad->a2 - biquad->a0) < 1e-6f);
	float num = biquad->a0 + biquad->a1 + biquad->a2;
	float den = 1.0f + biquad->b1 + biquad->b2;
	assert(fabsf(num - den) < 1e-5f);

	pthread_mutex_lock(&g_bq_obs_mtx);
	if (!g_first_biquad_ptr) {
		g_first_biquad_ptr = biquad;
	}
	if (biquad == g_first_biquad_ptr) {
		g_last_processed_biquad = *biquad;
	}
	pthread_mutex_unlock(&g_bq_obs_mtx);

	float out = __real_biquad_process(biquad, in);
	assert(isfinite(out));
	return out;
}

static imu_config make_default_cfg(IMU_TYPE type, int sample_rate_hz) {
	imu_config cfg;
	memset(&cfg, 0, sizeof(cfg));
	cfg.type = type;
	cfg.mode = AHRS_MODE_MADGWICK;
	cfg.filter = IMU_FILTER_LOW;
	cfg.sample_rate_hz = sample_rate_hz;
	cfg.accel_confidence_decay = 1.0f;
	cfg.mahony_kp = 10.0f;
	cfg.mahony_ki = 0.0f;
	cfg.madgwick_beta = 2.0f;
	return cfg;
}

static void assert_no_active_imu(void) {
	assert(g_test.cmd_imu_status != NULL);
	assert(g_test.cmd_imu_read_reg != NULL);

	test_harness_clear_cmd_log();
	const char *argv_status[] = { "imu_status" };
	g_test.cmd_imu_status(1, argv_status);
	assert(strstr(g_test.cmd_log, "No active IMU.") != NULL);

	test_harness_clear_cmd_log();
	const char *argv_read[] = { "imu_read_reg", "0x0f" };
	g_test.cmd_imu_read_reg(2, argv_read);
	assert(strstr(g_test.cmd_log, "No active IMU.") != NULL);
}

static void wait_for_samples(uint32_t min_delta) {
	uint32_t start = __atomic_load_n(&g_test.samples_read, __ATOMIC_RELAXED);
	for (int i = 0; i < 2000; i++) {
		if (__atomic_load_n(&g_test.samples_read, __ATOMIC_RELAXED) - start >= min_delta) {
			return;
		}
		usleep(100);
	}
	assert(!"Timed out waiting for IMU samples");
}

static void test_imu_init_failure_cleanup(void) {
	printf("Running test_imu_init_failure_cleanup...\n");
	test_harness_reset();
	g_test.fail_on_spi_hw = true;
	g_test.fail_on_i2c_bb = true;
	__atomic_store_n(&g_biquad_config_calls, 0, __ATOMIC_RELAXED);

	imu_config cfg = make_default_cfg(IMU_TYPE_INTERNAL, 1000);
	cfg.accel_lowpass_filter_x = 50.0f;
	imu_init(&cfg);

	// Primary SPI was started and stopped, fallback tried and failed, and teardown cleaned up.
	assert(g_test.cfg_call_count == 2);
	assert(strcmp(g_test.cfg_calls[0].transport_name, "spi-hw") == 0);
	assert(strcmp(g_test.cfg_calls[1].transport_name, "i2c-bb") == 0);
	assert(g_test.spi_start_count == 1);
	assert(g_test.spi_stop_count == 1);
	assert(g_test.spi_active == 0);
	assert(g_test.drdy_active == 0);
	assert(!g_test.imu_thread_running);
	assert(imu_get_i2c() == NULL);
	assert_no_active_imu();

	// Re-calling with !imu_changed after failed init must not touch biquads (rate == 0).
	int bq_before = __atomic_load_n(&g_biquad_config_calls, __ATOMIC_RELAXED);
	cfg.accel_lowpass_filter_x = 80.0f;
	imu_init(&cfg);
	assert(__atomic_load_n(&g_biquad_config_calls, __ATOMIC_RELAXED) == bq_before);
	assert(g_test.spi_active == 0);
	assert(imu_get_i2c() == NULL);
}

static void test_external_imu_no_fallback(void) {
	printf("Running test_external_imu_no_fallback...\n");
	test_harness_reset();
	g_test.fail_on_ext_i2c = true;
	// Even if fallback bus would succeed, external IMU must never try IMU_FALLBACK_COM.
	g_test.fail_on_i2c_bb = false;

	imu_config cfg = make_default_cfg(IMU_TYPE_EXTERNAL_LSM6DS3, 500);
	imu_init(&cfg);

	assert(g_test.cfg_call_count == 1);
	assert(strcmp(g_test.cfg_calls[0].transport_name, "i2c-bb") == 0);
	assert(g_test.cfg_calls[0].i2c_sda_gpio == HW_I2C_SDA_PORT);
	assert(g_test.cfg_calls[0].i2c_sda_pin == HW_I2C_SDA_PIN);
	assert(!g_test.cfg_calls[0].succeeded);
	assert(g_test.i2c_init_count == 1);
	assert(g_test.last_i2c_sda_gpio == HW_I2C_SDA_PORT);
	assert(imu_get_i2c() == NULL);
	assert(!g_test.imu_thread_running);
	assert_no_active_imu();
}

static void test_internal_fallback_clears_drdy(void) {
	printf("Running test_internal_fallback_clears_drdy...\n");
	test_harness_reset();
	g_test.fail_on_spi_hw = true;
	g_test.fail_on_i2c_bb = false;

	imu_config cfg = make_default_cfg(IMU_TYPE_INTERNAL, 800);
	imu_init(&cfg);

	assert(g_test.cfg_call_count == 2);
	assert(strcmp(g_test.cfg_calls[0].transport_name, "spi-hw") == 0);
	assert(g_test.cfg_calls[0].use_drdy == true);
	assert(strcmp(g_test.cfg_calls[1].transport_name, "i2c-bb") == 0);
	assert(g_test.cfg_calls[1].use_drdy == false);
	assert(g_test.cfg_calls[1].i2c_sda_gpio == IMU_FALLBACK_I2C_SDA_GPIO);
	assert(g_test.cfg_calls[1].i2c_sda_pin == IMU_FALLBACK_I2C_SDA_PIN);

	// SPI was stopped before fallback, DRDY was never armed, thread started at NORMALPRIO.
	assert(g_test.spi_start_count == 1);
	assert(g_test.spi_stop_count == 1);
	assert(g_test.spi_active == 0);
	assert(g_test.drdy_init_count == 0);
	assert(g_test.drdy_active == 0);
	assert(g_test.last_thread_prio == NORMALPRIO);
	assert(g_test.imu_thread_running);

	// Active transport is fallback i2c-bb, so imu_get_i2c() must return its state.
	i2c_bb_state *i2c = imu_get_i2c();
	assert(i2c != NULL);
	assert(i2c->sda_gpio == IMU_FALLBACK_I2C_SDA_GPIO);
	assert(i2c->sda_pin == IMU_FALLBACK_I2C_SDA_PIN);

	wait_for_samples(3);

	imu_config off = make_default_cfg(IMU_TYPE_OFF, 0);
	imu_init(&off);
	assert(!g_test.imu_thread_running);
	assert(imu_get_i2c() == NULL);
	assert_no_active_imu();
}

static void test_imu_get_i2c_union_safety(void) {
	printf("Running test_imu_get_i2c_union_safety...\n");
	test_harness_reset();

	// Uninitialized
	assert(imu_get_i2c() == NULL);

	// Active internal SPI-HW IMU: union holds spi_hw, so imu_get_i2c() must return NULL.
	imu_config spi_cfg = make_default_cfg(IMU_TYPE_INTERNAL, 1000);
	imu_init(&spi_cfg);
	assert(g_test.imu_thread_running);
	assert(g_test.last_thread_prio == NORMALPRIO + 2);
	assert(imu_get_i2c() == NULL);

	// Switch to active external I2C-BB IMU: imu_get_i2c() returns initialized COMM I2C state.
	imu_config ext_cfg = make_default_cfg(IMU_TYPE_EXTERNAL_LSM6DS3, 400);
	imu_init(&ext_cfg);
	assert(g_test.spi_active == 0);
	assert(g_test.imu_thread_running);
	i2c_bb_state *i2c = imu_get_i2c();
	assert(i2c != NULL);
	assert(i2c->sda_gpio == HW_I2C_SDA_PORT);
	assert(i2c->sda_pin == HW_I2C_SDA_PIN);
	uint8_t rx = 0;
	assert(i2c_bb_tx_rx(i2c, 0x55, NULL, 0, &rx, 1));

	// Switch off: imu_get_i2c() must return NULL again.
	imu_config off_cfg = make_default_cfg(IMU_TYPE_OFF, 0);
	imu_init(&off_cfg);
	assert(imu_get_i2c() == NULL);

	// Switch back to SPI-HW and then fail external I2C init: imu_get_i2c() must stay NULL.
	imu_init(&spi_cfg);
	assert(imu_get_i2c() == NULL);
	g_test.fail_on_ext_i2c = true;
	imu_init(&ext_cfg);
	assert(imu_get_i2c() == NULL);
}

static volatile bool g_stopping_in_reinit = false;

static void check_settings_read_cb(float *acc, float *gyro, float *mag, float dt) {
	(void)acc;
	(void)gyro;
	(void)mag;
	(void)dt;
	// During imu_changed stop, m_settings must remain the old configuration until
	// imu_thread_stop() finishes.
	if (__atomic_load_n(&g_stopping_in_reinit, __ATOMIC_ACQUIRE)) {
		assert(fabsf(acc[0]) < 5.0f);
	}
}

static void test_concurrent_biquad_update(void) {
	printf("Running test_concurrent_biquad_update...\n");
	test_harness_reset();
	g_first_biquad_ptr = NULL;

	imu_config cfg = make_default_cfg(IMU_TYPE_INTERNAL, 1000);
	cfg.accel_lowpass_filter_x = 0.0f;
	cfg.accel_lowpass_filter_y = 25.0f;
	cfg.accel_lowpass_filter_z = 25.0f;
	cfg.gyro_lowpass_filter = 50.0f;

	__atomic_store_n(&g_enforce_thread_check, true, __ATOMIC_RELEASE);
	imu_init(&cfg);
	assert(g_test.last_thread_prio == NORMALPRIO + 2);
	wait_for_samples(5);

	// Hammer !imu_changed updates from main thread while imu_thread runs concurrently.
	// Includes 0 -> >0 transitions on accel_lowpass_filter_x and varying cutoffs.
	const float cutoffs[] = { 0.0f, 15.0f, 200.0f, 5.0f, 120.0f, 0.0f, 60.0f };
	for (int i = 0; i < 4000; i++) {
		float c = cutoffs[i % (sizeof(cutoffs) / sizeof(cutoffs[0]))];
		cfg.accel_lowpass_filter_x = c;
		cfg.accel_lowpass_filter_y = (c > 0.0f) ? c : 30.0f;
		cfg.accel_lowpass_filter_z = (c > 0.0f) ? c : 30.0f;
		cfg.gyro_lowpass_filter = 20.0f + (float)(i % 180);
		cfg.rot_roll = (float)(i % 10);
		imu_init(&cfg);
		if ((i & 63) == 0) {
			usleep(50);
		}
	}

	// Set a known final cutoff and verify imu_thread applies it.
	pthread_mutex_lock(&g_bq_obs_mtx);
	g_first_biquad_ptr = NULL;
	pthread_mutex_unlock(&g_bq_obs_mtx);
	cfg.accel_lowpass_filter_x = 75.0f;
	cfg.accel_lowpass_filter_y = 0.0f;
	cfg.accel_lowpass_filter_z = 0.0f;
	cfg.gyro_lowpass_filter = 0.0f;
	imu_init(&cfg);
	wait_for_samples(5);

	Biquad expected;
	__real_biquad_config(&expected, BQ_LOWPASS, 75.0f / 1000.0f);
	pthread_mutex_lock(&g_bq_obs_mtx);
	Biquad observed = g_last_processed_biquad;
	pthread_mutex_unlock(&g_bq_obs_mtx);
	assert(fabsf(observed.a0 - expected.a0) < 1e-6f);
	assert(fabsf(observed.b1 - expected.b1) < 1e-6f);
	assert(fabsf(observed.b2 - expected.b2) < 1e-6f);

	// Also verify imu_changed re-init stops imu_thread cleanly before mutating m_settings.
	imu_set_read_callback(check_settings_read_cb);
	__atomic_store_n(&g_stopping_in_reinit, true, __ATOMIC_RELEASE);
	imu_config cfg2 = make_default_cfg(IMU_TYPE_INTERNAL, 500);
	cfg2.accel_offsets[0] = 100.0f;
	imu_init(&cfg2);
	__atomic_store_n(&g_stopping_in_reinit, false, __ATOMIC_RELEASE);
	wait_for_samples(3);

	imu_set_read_callback(NULL);
	imu_config off = make_default_cfg(IMU_TYPE_OFF, 0);
	imu_init(&off);
	__atomic_store_n(&g_enforce_thread_check, false, __ATOMIC_RELEASE);
	assert(g_test.spi_active == 0);
}

int main(void) {
	test_imu_init_failure_cleanup();
	test_external_imu_no_fallback();
	test_internal_fallback_clears_drdy();
	test_imu_get_i2c_union_safety();
	test_concurrent_biquad_update();
	printf("All imu_lifecycle tests passed.\n");
	return 0;
}
