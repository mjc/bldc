#include "imu.h"
#include "ahrs.h"
#include "Fusion.h"
#include "digital_filter.h"
#include "test_stubs.h"

#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static imu_config base_imu_config(void) {
	imu_config cfg;
	memset(&cfg, 0, sizeof(cfg));
	cfg.type = IMU_TYPE_EXTERNAL_LSM6DS3;
	cfg.mode = AHRS_MODE_MAHONY;
	cfg.filter = IMU_FILTER_MEDIUM;
	cfg.sample_rate_hz = 1000;
	cfg.accel_confidence_decay = 1.0f;
	cfg.mahony_kp = 0.2f;
	cfg.mahony_ki = 0.0f;
	cfg.madgwick_beta = 0.1f;
	return cfg;
}

static void imu_off(void) {
	imu_config off;
	memset(&off, 0, sizeof(off));
	off.type = IMU_TYPE_OFF;
	off.sample_rate_hz = 0;
	imu_init(&off);
}

static float quat_norm(const float q[4]) {
	return sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
}

static void test_fusion_ahrs_accmagp_init(void) {
	// Zero-fill first to mirror static zero-initialized BSS state.
	FusionAhrs ahrs;
	memset(&ahrs, 0, sizeof(ahrs));

	FusionAhrsInitialise(&ahrs, 10.0f, 1.0f);
	assert(fabsf(ahrs.accMagP - 1.0f) < 1e-6f);

	// Tilted stationary 1g measurement: if accMagP started at 0.0f, sample 1
	// confidence would be suppressed (~0.025); with accMagP == 1.0f it is 1.0f.
	const FusionVector3 gyro = { .array = {0.0f, 0.0f, 0.0f} };
	const FusionVector3 accel_1g_tilted = { .array = {0.5f, 0.0f, sqrtf(0.75f)} };
	const float dt = 0.001f;

	FusionAhrsUpdateWithoutMagnetometer(&ahrs, gyro, accel_1g_tilted, dt);
	assert(fabsf(ahrs.accMagP - 1.0f) < 1e-5f);
	// Expected feedback step on q.y: 0.5 * gain * 1.0 * (-0.5) * dt = -0.0025.
	// With suppressed accMagP = 0.0f this would be ~-0.00006.
	assert(fabsf(ahrs.quaternion.element.y) > 0.0020f);

	// Drive accMagP away from 1.0f with high-g input, then verify Reinitialise resets it.
	const FusionVector3 accel_3g = { .array = {0.0f, 0.0f, 3.0f} };
	for (int i = 0; i < 50; i++) {
		FusionAhrsUpdateWithoutMagnetometer(&ahrs, gyro, accel_3g, dt);
	}
	assert(ahrs.accMagP > 1.5f);

	FusionAhrsReinitialise(&ahrs);
	assert(fabsf(ahrs.accMagP - 1.0f) < 1e-6f);
	assert(fabsf(ahrs.quaternion.element.w - 1.0f) < 1e-6f);
	assert(fabsf(ahrs.quaternion.element.x) < 1e-6f);
	assert(fabsf(ahrs.quaternion.element.y) < 1e-6f);
	assert(fabsf(ahrs.quaternion.element.z) < 1e-6f);

	FusionAhrsUpdateWithoutMagnetometer(&ahrs, gyro, accel_1g_tilted, dt);
	assert(fabsf(ahrs.accMagP - 1.0f) < 1e-5f);
	assert(fabsf(ahrs.quaternion.element.y) > 0.0020f);
}

static void test_biquad_nyquist_guard_and_reinit_reset(void) {
	test_stubs_reset();
	imu_off();

	// Driver quantizes ODR to 416 Hz while configured cutoffs meet/exceed Nyquist (208 Hz).
	test_set_configured_rate_hz(416);
	imu_config cfg = base_imu_config();
	cfg.sample_rate_hz = 1000;
	cfg.accel_lowpass_filter_x = 208.0f; // exact Nyquist (Fc = 0.5)
	cfg.accel_lowpass_filter_y = 400.0f; // above Nyquist (Fc > 0.5)
	cfg.accel_lowpass_filter_z = 500.0f; // well above Nyquist
	cfg.gyro_lowpass_filter = 300.0f;    // above Nyquist
	imu_init(&cfg);

	imu_cb_t cb = test_get_read_callback();
	assert(cb != NULL);

	const float dt = 1.0f / 416.0f;
	for (int i = 0; i < 200; i++) {
		float acc[3] = {0.0f, 0.0f, 1.0f};
		float gyro[3] = {10.0f, -20.0f, 30.0f};
		float mag[3] = {0.0f, 0.0f, 0.0f};
		cb(acc, gyro, mag, dt);

		float out_acc[3], out_gyro[3], out_q[4], out_rpy[3];
		imu_get_accel(out_acc);
		imu_get_gyro(out_gyro);
		imu_get_quaternions(out_q);
		imu_get_rpy(out_rpy);

		for (int j = 0; j < 3; j++) {
			assert(isfinite(out_acc[j]));
			assert(isfinite(out_gyro[j]));
			assert(isfinite(out_rpy[j]));
		}
		for (int j = 0; j < 4; j++) {
			assert(isfinite(out_q[j]));
		}
		assert(fabsf(quat_norm(out_q) - 1.0f) < 1e-4f);
	}

	float steady_acc[3], steady_gyro[3];
	imu_get_accel(steady_acc);
	imu_get_gyro(steady_gyro);
	assert(fabsf(steady_acc[2] - 1.0f) < 1e-3f);
	assert(fabsf(steady_gyro[0] - 10.0f) < 1e-2f);
	assert(fabsf(steady_gyro[1] + 20.0f) < 1e-2f);
	assert(fabsf(steady_gyro[2] - 30.0f) < 1e-2f);

	// Charge gyro biquads with large rates, then re-init and verify reset on sample 1.
	for (int i = 0; i < 50; i++) {
		float acc[3] = {0.0f, 0.0f, 1.0f};
		float gyro[3] = {1000.0f, -1000.0f, 500.0f};
		float mag[3] = {0.0f, 0.0f, 0.0f};
		cb(acc, gyro, mag, dt);
	}

	// Change filter so imu_init() triggers full re-init (imu_changed == true).
	cfg.filter = IMU_FILTER_HIGH;
	cfg.gyro_lowpass_filter = 10.0f;
	imu_init(&cfg);

	// Snapshot should be reset to identity and zeros before any new sample arrives.
	float q_reset[4], acc_reset[3], gyro_reset[3];
	imu_get_quaternions(q_reset);
	imu_get_accel(acc_reset);
	imu_get_gyro(gyro_reset);
	assert(fabsf(q_reset[0] - 1.0f) < 1e-6f);
	for (int j = 1; j < 4; j++) {
		assert(fabsf(q_reset[j]) < 1e-6f);
	}
	for (int j = 0; j < 3; j++) {
		assert(fabsf(acc_reset[j]) < 1e-6f);
		assert(fabsf(gyro_reset[j]) < 1e-6f);
	}

	cb = test_get_read_callback();
	assert(cb != NULL);
	float acc_zero[3] = {0.0f, 0.0f, 1.0f};
	float gyro_zero[3] = {0.0f, 0.0f, 0.0f};
	float mag_zero[3] = {0.0f, 0.0f, 0.0f};
	cb(acc_zero, gyro_zero, mag_zero, dt);

	float gyro_after[3];
	imu_get_gyro(gyro_after);
	for (int j = 0; j < 3; j++) {
		assert(fabsf(gyro_after[j]) < 1e-6f);
	}

	imu_off();
}

static void test_mahony_local_normalization(void) {
	ATTITUDE_INFO att;
	ahrs_init_attitude_info(&att);
	ahrs_update_all_parameters(&att, 1.0f, 1.0f, 0.1f, 1.0f);

	const float gyro_rad[3] = {8.7266f, -8.7266f, 8.7266f}; // ~500 deg/s per axis
	const float accel[3] = {0.2f, -0.3f, 0.9f};
	ahrs_update_mahony_imu(gyro_rad, accel, 0.02f, &att);

	float q[4] = {att.q0, att.q1, att.q2, att.q3};
	assert(fabsf(quat_norm(q) - 1.0f) < 1e-5f);
}

typedef struct {
	volatile bool stop;
	uint32_t samples_written;
	bool write_mag;
} writer_ctx_t;

typedef struct {
	writer_ctx_t *writer;
	uint64_t reads_done;
} reader_ctx_t;

static volatile uint32_t g_preempt_reads = 0;
static volatile uint32_t g_preempt_fail_mask = 0;

static uint32_t check_consistent_snapshot(bool check_mag, bool allow_zero_fallback) {
	uint32_t fail = 0;

	float q[4];
	imu_get_quaternions(q);
	for (int i = 0; i < 4; i++) {
		if (!isfinite(q[i])) {
			fail |= 1U << 0;
		}
	}
	float qn = quat_norm(q);
	if (!(fabsf(qn - 1.0f) < 1e-3f)) {
		fail |= 1U << 1;
	}

	float rpy[3];
	imu_get_rpy(rpy);
	for (int i = 0; i < 3; i++) {
		if (!isfinite(rpy[i])) {
			fail |= 1U << 2;
		}
	}

	float acc[3];
	imu_get_accel(acc);
	for (int i = 0; i < 3; i++) {
		if (!isfinite(acc[i]) || !(fabsf(acc[i]) < 5.0f)) {
			fail |= 1U << 3;
		}
	}
	if (!(acc[0] == acc[1] && acc[1] == acc[2])) {
		fail |= 1U << 4;
	}

	float gyro[3];
	imu_get_gyro(gyro);
	for (int i = 0; i < 3; i++) {
		if (!isfinite(gyro[i]) || !(fabsf(gyro[i]) < 1500.0f)) {
			fail |= 1U << 5;
		}
	}
	if (!(gyro[0] == gyro[1] && gyro[1] == gyro[2])) {
		fail |= 1U << 6;
	}

	if (check_mag) {
		float mag[3];
		imu_get_mag(mag);
		for (int i = 0; i < 3; i++) {
			if (!isfinite(mag[i])) {
				fail |= 1U << 7;
			}
		}
		bool valid_mag = (fabsf(mag[0]) == 1.0f && mag[0] == -mag[1] && mag[0] == mag[2]);
		bool zero_mag = allow_zero_fallback &&
			(mag[0] == 0.0f && mag[1] == 0.0f && mag[2] == 0.0f);
		if (!valid_mag && !zero_mag) {
			fail |= 1U << 8;
		}
	}

	float acc_d[3];
	imu_get_accel_derotated(acc_d);
	for (int i = 0; i < 3; i++) {
		if (!isfinite(acc_d[i]) || !(fabsf(acc_d[i]) < 10.0f)) {
			fail |= 1U << 9;
		}
	}

	float gyro_d[3];
	imu_get_gyro_derotated(gyro_d);
	for (int i = 0; i < 3; i++) {
		if (!isfinite(gyro_d[i]) || !(fabsf(gyro_d[i]) < 3000.0f)) {
			fail |= 1U << 10;
		}
	}

	return fail;
}

static void preempt_sigusr1_handler(int sig) {
	(void)sig;
	uint32_t fail = check_consistent_snapshot(true, false);
	if (fail != 0U) {
		__atomic_fetch_or(&g_preempt_fail_mask, fail, __ATOMIC_RELAXED);
	}
	__atomic_fetch_add(&g_preempt_reads, 1U, __ATOMIC_RELAXED);
}

static void *writer_thread_fn(void *arg) {
	writer_ctx_t *ctx = (writer_ctx_t *)arg;
	imu_cb_t cb = test_get_read_callback();
	assert(cb != NULL);

	const float dt = 0.01f;
	uint32_t k = 0;
	while (!__atomic_load_n(&ctx->stop, __ATOMIC_ACQUIRE)) {
		float sign = (k & 1U) ? 1.0f : -1.0f;
		// Offsets are 10000.0f on all axes; pre-biquad signal alternates +/-50.0f.
		// With a 5 Hz lowpass at 416 Hz sample rate, filtered outputs stay bounded
		// within [-2.0f, 2.0f] and remain equal across x/y/z on every sample.
		float acc_val = 10000.0f + sign * 50.0f;
		float gyro_val = 10000.0f + 1000.0f + sign * 50.0f;
		float acc[3] = {acc_val, acc_val, acc_val};
		float gyro[3] = {gyro_val, gyro_val, gyro_val};
		float mag[3] = {
			ctx->write_mag ? sign : 0.0f,
			ctx->write_mag ? -sign : 0.0f,
			ctx->write_mag ? sign : 0.0f,
		};
		cb(acc, gyro, mag, dt);
		k++;
		__atomic_store_n(&ctx->samples_written, k, __ATOMIC_RELEASE);
	}
	return NULL;
}

static void *reader_thread_fn(void *arg) {
	reader_ctx_t *ctx = (reader_ctx_t *)arg;
	uint64_t reads = 0;

	while (!__atomic_load_n(&ctx->writer->stop, __ATOMIC_ACQUIRE)) {
		uint32_t fail = check_consistent_snapshot(ctx->writer->write_mag, true);
		if (fail != 0U) {
			fprintf(stderr, "reader_thread_fn fail=0x%x write_mag=%d\n",
					fail, (int)ctx->writer->write_mag);
			assert(fail == 0U);
		}
		reads++;
	}

	ctx->reads_done = reads;
	return NULL;
}

static void setup_concurrent_imu(AHRS_MODE mode, bool write_mag) {
	test_stubs_reset();
	imu_off();

	test_set_configured_rate_hz(416);
	imu_config cfg = base_imu_config();
	cfg.mode = mode;
	cfg.sample_rate_hz = 416;
	cfg.accel_lowpass_filter_x = 5.0f;
	cfg.accel_lowpass_filter_y = 5.0f;
	cfg.accel_lowpass_filter_z = 5.0f;
	cfg.gyro_lowpass_filter = 5.0f;
	for (int i = 0; i < 3; i++) {
		cfg.accel_offsets[i] = 10000.0f;
		cfg.gyro_offsets[i] = 10000.0f;
	}
	imu_init(&cfg);

	imu_cb_t cb = test_get_read_callback();
	assert(cb != NULL);

	// Seed attitude and advance past the 200 ms startup window before stressing.
	const float seed_g = 1.0f / sqrtf(3.0f);
	float seed_acc[3] = {10000.0f + seed_g, 10000.0f + seed_g, 10000.0f + seed_g};
	float seed_gyro[3] = {10000.0f, 10000.0f, 10000.0f};
	float seed_mag[3] = {
		write_mag ? 1.0f : 0.0f,
		write_mag ? -1.0f : 0.0f,
		write_mag ? 1.0f : 0.0f,
	};
	cb(seed_acc, seed_gyro, seed_mag, 1.0f / 416.0f);
	test_set_systime_ms(300);

	// Prime biquad state around 0 on all three axes before concurrent readers start.
	for (int i = 0; i < 20; i++) {
		float sign = (i & 1) ? 1.0f : -1.0f;
		float p_acc[3] = {10000.0f + sign * 50.0f, 10000.0f + sign * 50.0f, 10000.0f + sign * 50.0f};
		float p_gyro[3] = {11000.0f + sign * 50.0f, 11000.0f + sign * 50.0f, 11000.0f + sign * 50.0f};
		float p_mag[3] = {
			write_mag ? sign : 0.0f,
			write_mag ? -sign : 0.0f,
			write_mag ? sign : 0.0f,
		};
		cb(p_acc, p_gyro, p_mag, 1.0f / 416.0f);
	}
	assert(imu_startup_done());
}

static void run_concurrent_mode(AHRS_MODE mode) {
	setup_concurrent_imu(mode, false);

	writer_ctx_t writer = { .stop = false, .samples_written = 0, .write_mag = false };
	reader_ctx_t readers[3];
	pthread_t writer_tid;
	pthread_t reader_tids[ARRAY_LEN(readers)];

	assert(pthread_create(&writer_tid, NULL, writer_thread_fn, &writer) == 0);
	for (size_t i = 0; i < ARRAY_LEN(readers); i++) {
		readers[i].writer = &writer;
		readers[i].reads_done = 0;
		assert(pthread_create(&reader_tids[i], NULL, reader_thread_fn, &readers[i]) == 0);
	}

	struct timespec ts = { .tv_sec = 0, .tv_nsec = 80 * 1000 * 1000L };
	nanosleep(&ts, NULL);

	__atomic_store_n(&writer.stop, true, __ATOMIC_RELEASE);
	assert(pthread_join(writer_tid, NULL) == 0);
	uint64_t total_reads = 0;
	for (size_t i = 0; i < ARRAY_LEN(readers); i++) {
		assert(pthread_join(reader_tids[i], NULL) == 0);
		total_reads += readers[i].reads_done;
	}

	assert(writer.samples_written > 1000);
	assert(total_reads > 1000);
	imu_off();
}

static void test_concurrent_snapshot_no_tearing(void) {
	run_concurrent_mode(AHRS_MODE_MAHONY);
	run_concurrent_mode(AHRS_MODE_MADGWICK);
	run_concurrent_mode(AHRS_MODE_MADGWICK_FUSION);
}

// Simulate a high-priority ISR reader preempting the IMU writer thread directly
// across 2-slot ping-pong writes. With a single-buffer seqlock, preempting an
// active write spins forever; with ping-pong slots, the reader always finds a
// complete slot or bounded fallback without livelock or tearing.
static void test_reader_preempts_ping_pong_writer(void) {
	setup_concurrent_imu(AHRS_MODE_MAHONY, true);

	// Warm up reader paths before installing the signal handler.
	assert(check_consistent_snapshot(true, false) == 0U);

	__atomic_store_n(&g_preempt_reads, 0U, __ATOMIC_RELEASE);
	__atomic_store_n(&g_preempt_fail_mask, 0U, __ATOMIC_RELEASE);

	struct sigaction sa, old_sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = preempt_sigusr1_handler;
	sigemptyset(&sa.sa_mask);
	assert(sigaction(SIGUSR1, &sa, &old_sa) == 0);

	writer_ctx_t writer = { .stop = false, .samples_written = 0, .write_mag = true };
	reader_ctx_t readers[2];
	pthread_t writer_tid;
	pthread_t reader_tids[ARRAY_LEN(readers)];

	assert(pthread_create(&writer_tid, NULL, writer_thread_fn, &writer) == 0);
	for (size_t i = 0; i < ARRAY_LEN(readers); i++) {
		readers[i].writer = &writer;
		readers[i].reads_done = 0;
		assert(pthread_create(&reader_tids[i], NULL, reader_thread_fn, &readers[i]) == 0);
	}

	while (__atomic_load_n(&writer.samples_written, __ATOMIC_ACQUIRE) < 100U) {
		sched_yield();
	}

	uint32_t last_written = 0;
	for (int i = 0; i < 2000; i++) {
		assert(pthread_kill(writer_tid, SIGUSR1) == 0);
		// Let the writer advance at least one sample between preemptions so
		// signals land across consecutive ping-pong slot flips.
		uint32_t cur = __atomic_load_n(&writer.samples_written, __ATOMIC_ACQUIRE);
		if (cur == last_written) {
			struct timespec ts = { .tv_sec = 0, .tv_nsec = 2000L };
			nanosleep(&ts, NULL);
		}
		last_written = cur;
	}

	__atomic_store_n(&writer.stop, true, __ATOMIC_RELEASE);
	assert(pthread_join(writer_tid, NULL) == 0);
	uint64_t total_reads = 0;
	for (size_t i = 0; i < ARRAY_LEN(readers); i++) {
		assert(pthread_join(reader_tids[i], NULL) == 0);
		total_reads += readers[i].reads_done;
	}

	assert(sigaction(SIGUSR1, &old_sa, NULL) == 0);
	assert(__atomic_load_n(&g_preempt_fail_mask, __ATOMIC_ACQUIRE) == 0U);
	assert(__atomic_load_n(&g_preempt_reads, __ATOMIC_ACQUIRE) >= 200U);
	assert(writer.samples_written > 1000U);
	assert(total_reads > 1000U);
	imu_off();
}

int main(void) {
	test_fusion_ahrs_accmagp_init();
	test_biquad_nyquist_guard_and_reinit_reset();
	test_mahony_local_normalization();
	test_concurrent_snapshot_no_tearing();
	test_reader_preempts_ping_pong_writer();
	printf("All imu_snapshot tests passed.\n");
	return 0;
}
