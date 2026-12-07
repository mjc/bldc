#include "imu_thread.h"
#include "ch.h"
#include "commands.h"
#include "drdy.h"
#include "terminal.h"
#include "timer.h"
#include "utils_math.h"

#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define TIMER_HZ 14000000ULL
#define MAX_CB_SAMPLES 256

// ---- Simulated clock & ChibiOS RTOS primitives ----

static pthread_mutex_t g_sim_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_sim_cond = PTHREAD_COND_INITIALIZER;
static pthread_mutex_t g_drdy_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_drdy_cond = PTHREAD_COND_INITIALIZER;
static volatile bool g_drdy_signalled = false;
static volatile bool g_drdy_armed = false;
static volatile bool g_drdy_deinited = false;

static uint64_t g_sim_us = 0;
static bool g_sim_yield_nanosleep = false;

static __thread thread_t *g_tls_self = NULL;

static void advance_time_us(uint64_t us) {
	pthread_mutex_lock(&g_sim_mtx);
	g_sim_us += us;
	pthread_mutex_unlock(&g_sim_mtx);
}

static uint64_t read_time_us(void) {
	pthread_mutex_lock(&g_sim_mtx);
	uint64_t us = g_sim_us;
	pthread_mutex_unlock(&g_sim_mtx);
	return us;
}

void chMtxLock(mutex_t *mp) {
	int rc = pthread_mutex_lock(mp);
	assert(rc == 0);
}

void chMtxUnlock(mutex_t *mp) {
	int rc = pthread_mutex_unlock(mp);
	assert(rc == 0);
}

static void *thd_trampoline(void *arg) {
	thread_t *tp = (thread_t *)arg;
	g_tls_self = tp;
	tp->fn(tp->arg);
	return NULL;
}

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio, void (*pf)(void *), void *arg) {
	(void)wsp;
	(void)size;
	(void)prio;
	thread_t *tp = calloc(1, sizeof(*tp));
	assert(tp != NULL);
	tp->fn = pf;
	tp->arg = arg;
	tp->terminate = false;
	int rc = pthread_create(&tp->tid, NULL, thd_trampoline, tp);
	assert(rc == 0);
	return tp;
}

void chThdTerminate(thread_t *tp) {
	__atomic_store_n(&tp->terminate, true, __ATOMIC_RELEASE);
}

void chThdWait(thread_t *tp) {
	int rc = pthread_join(tp->tid, NULL);
	assert(rc == 0);
	free(tp);
}

bool chThdShouldTerminateX(void) {
	return __atomic_load_n(&g_tls_self->terminate, __ATOMIC_ACQUIRE);
}

void chRegSetThreadName(const char *name) {
	(void)name;
}

systime_t chVTGetSystemTimeX(void) {
	return (systime_t)((read_time_us() * CH_CFG_ST_FREQUENCY) / 1000000ULL);
}

void chThdSleep(systime_t ticks) {
	advance_time_us(((uint64_t)ticks * 1000000ULL) / CH_CFG_ST_FREQUENCY);
	if (g_sim_yield_nanosleep) {
		struct timespec ts = { .tv_sec = 0, .tv_nsec = 5000 };
		nanosleep(&ts, NULL);
	} else {
		sched_yield();
	}
}

uint32_t timer_time_now(void) {
	return (uint32_t)((read_time_us() * TIMER_HZ) / 1000000ULL);
}

float timer_calc_diff(uint32_t start, uint32_t time) {
	uint32_t diff = time - start;
	return (float)diff * (1.0f / (float)TIMER_HZ);
}

void utils_byte_to_binary(int x, char *b) {
	b[0] = '\0';
	for (int z = 128; z > 0; z >>= 1) {
		strcat(b, ((x & z) == z) ? "1" : "0");
	}
}

// ---- Terminal and commands capture ----

typedef void (*cmd_cb_t)(int argc, const char **argv);
static cmd_cb_t g_cmd_read_reg = NULL;
static cmd_cb_t g_cmd_status = NULL;

static pthread_mutex_t g_print_mtx = PTHREAD_MUTEX_INITIALIZER;
static char g_last_print[512];
static bool g_capture_prints = false;
static char g_print_log[4096];

void terminal_register_command_callback(
		const char *command,
		const char *help,
		const char *arg_names,
		void (*cbf)(int argc, const char **argv)) {
	(void)help;
	(void)arg_names;
	if (strcmp(command, "imu_read_reg") == 0) {
		g_cmd_read_reg = cbf;
	} else if (strcmp(command, "imu_status") == 0) {
		g_cmd_status = cbf;
	}
}

int commands_printf(const char *format, ...) {
	char buf[512];
	va_list ap;
	va_start(ap, format);
	int len = vsnprintf(buf, sizeof(buf), format, ap);
	va_end(ap);

	pthread_mutex_lock(&g_print_mtx);
	snprintf(g_last_print, sizeof(g_last_print), "%s", buf);
	if (g_capture_prints) {
		size_t cur = strlen(g_print_log);
		if (cur + strlen(buf) + 2 < sizeof(g_print_log)) {
			strcat(g_print_log, buf);
			strcat(g_print_log, "\n");
		}
	}
	pthread_mutex_unlock(&g_print_mtx);
	return len;
}

static void reset_print_capture(bool enable) {
	pthread_mutex_lock(&g_print_mtx);
	g_capture_prints = enable;
	g_print_log[0] = '\0';
	g_last_print[0] = '\0';
	pthread_mutex_unlock(&g_print_mtx);
}

// ---- Mock DRDY ----

typedef enum {
	DRDY_MODE_EDGE = 0,
	DRDY_MODE_TIMEOUT,
	DRDY_MODE_BLOCK_OR_TICK,
} drdy_sim_mode_t;

static drdy_sim_mode_t g_drdy_mode = DRDY_MODE_EDGE;
static uint64_t g_drdy_step_us = 1000;

void drdy_init(drdy_t *drdy) {
	pthread_mutex_lock(&g_drdy_mtx);
	assert(drdy != NULL);
	g_drdy_signalled = false;
	g_drdy_armed = true;
	g_drdy_deinited = false;
	drdy->timestamp = 0;
	drdy->int_count = 0;
	drdy->timeout_count = 0;
	pthread_mutex_unlock(&g_drdy_mtx);
}

void drdy_deinit(drdy_t *drdy) {
	pthread_mutex_lock(&g_drdy_mtx);
	assert(drdy != NULL);
	g_drdy_armed = false;
	g_drdy_deinited = true;
	pthread_mutex_unlock(&g_drdy_mtx);
}

bool drdy_wait(drdy_t *drdy, systime_t timeout) {
	pthread_mutex_lock(&g_drdy_mtx);
	assert(!g_drdy_deinited);
	if (g_drdy_signalled) {
		g_drdy_signalled = false;
		pthread_mutex_unlock(&g_drdy_mtx);
		return false;
	}

	if (g_drdy_mode == DRDY_MODE_EDGE) {
		pthread_mutex_unlock(&g_drdy_mtx);
		advance_time_us(g_drdy_step_us);
		drdy->timestamp = timer_time_now();
		drdy->int_count++;
		return true;
	} else if (g_drdy_mode == DRDY_MODE_TIMEOUT) {
		pthread_mutex_unlock(&g_drdy_mtx);
		advance_time_us(((uint64_t)timeout * 1000000ULL) / CH_CFG_ST_FREQUENCY);
		drdy->timeout_count++;
		return false;
	} else {
		pthread_mutex_unlock(&g_drdy_mtx);
		struct timespec ts = { .tv_sec = 0, .tv_nsec = 20000 };
		nanosleep(&ts, NULL);
		advance_time_us(g_drdy_step_us);
		drdy->timestamp = timer_time_now();
		drdy->int_count++;
		return true;
	}
}

void drdy_signal(drdy_t *drdy) {
	(void)drdy;
	pthread_mutex_lock(&g_drdy_mtx);
	g_drdy_signalled = true;
	pthread_cond_broadcast(&g_drdy_cond);
	pthread_mutex_unlock(&g_drdy_mtx);
}

uint32_t drdy_timestamp(const drdy_t *drdy) {
	assert(!g_drdy_deinited);
	return drdy->timestamp;
}

uint32_t drdy_interrupt_count(const drdy_t *drdy) {
	assert(!g_drdy_deinited);
	return drdy->int_count;
}

uint32_t drdy_timeout_count(const drdy_t *drdy) {
	assert(!g_drdy_deinited);
	return drdy->timeout_count;
}

// ---- Mock transport and device ----

typedef struct {
	int in_flight;
	bool deinited;
	bool fail_reg_reads;
	uint8_t reg_val;
	uint32_t reg_reads;
	uint32_t delay_ns;
} mock_transport_state_t;

static mock_transport_state_t *g_transport_state = NULL;

static uint16_t mock_max_sample_rate(transport_t *t) {
	(void)t;
	return 10000;
}

static bool mock_read_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, uint8_t *rx, size_t len) {
	(void)t;
	(void)dev_addr;
	(void)reg;
	mock_transport_state_t *st = g_transport_state;
	assert(st != NULL);
	assert(!__atomic_load_n(&st->deinited, __ATOMIC_ACQUIRE));

	int concurrent = __atomic_add_fetch(&st->in_flight, 1, __ATOMIC_ACQ_REL);
	assert(concurrent == 1);

	if (st->delay_ns > 0) {
		struct timespec ts = { .tv_sec = 0, .tv_nsec = st->delay_ns };
		nanosleep(&ts, NULL);
	}

	assert(!__atomic_load_n(&st->deinited, __ATOMIC_ACQUIRE));
	__atomic_add_fetch(&st->reg_reads, 1, __ATOMIC_RELAXED);

	bool fail = __atomic_load_n(&st->fail_reg_reads, __ATOMIC_RELAXED);
	if (!fail) {
		for (size_t i = 0; i < len; i++) {
			rx[i] = st->reg_val;
		}
	}

	int after = __atomic_sub_fetch(&st->in_flight, 1, __ATOMIC_ACQ_REL);
	assert(after == 0);
	return !fail;
}

static bool mock_write_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, const uint8_t *tx, size_t len) {
	(void)t;
	(void)dev_addr;
	(void)reg;
	(void)tx;
	(void)len;
	return true;
}

static void mock_deinit(transport_t *t) {
	(void)t;
	if (g_transport_state) {
		assert(__atomic_load_n(&g_transport_state->in_flight, __ATOMIC_ACQUIRE) == 0);
		__atomic_store_n(&g_transport_state->deinited, true, __ATOMIC_RELEASE);
	}
}

static const transport_interface_t g_mock_transport_iface = {
	.name = "mock-spi",
	.cpu_bound = false,
	.max_sample_rate = mock_max_sample_rate,
	.read_reg = mock_read_reg,
	.write_reg = mock_write_reg,
	.recover = NULL,
	.deinit = mock_deinit,
};

typedef struct {
	bool (*step_fn)(imu_device_t *dev, uint32_t iter, float accel[3], float gyro[3], float mag[3]);
	uint32_t fail_delay_us;
	uint32_t iter;
	bool drdy_enabled;
} mock_dev_priv_t;

static bool mock_configure(imu_device_t *dev, IMU_FILTER filter, bool use_mag) {
	(void)dev;
	(void)filter;
	(void)use_mag;
	return true;
}

static bool mock_read_sample(imu_device_t *dev, float accel[3], float gyro[3], float mag[3]) {
	uint8_t dummy = 0;
	if (!transport_read_reg(dev->transport, dev->dev_addr, 0x01, &dummy, 1)) {
		return false;
	}
	mock_dev_priv_t *priv = (mock_dev_priv_t *)dev->priv;
	uint32_t iter = priv->iter++;
	return priv->step_fn(dev, iter, accel, gyro, mag);
}

static void mock_on_read_fail(imu_device_t *dev) {
	mock_dev_priv_t *priv = (mock_dev_priv_t *)dev->priv;
	if (priv->fail_delay_us > 0) {
		advance_time_us(priv->fail_delay_us);
	}
}

static void mock_enable_drdy(imu_device_t *dev, bool enable) {
	mock_dev_priv_t *priv = (mock_dev_priv_t *)dev->priv;
	priv->drdy_enabled = enable;
}

static const imu_device_interface_t g_mock_dev_iface_timed = {
	.name = "MOCK_IMU",
	.configure = mock_configure,
	.read_sample = mock_read_sample,
	.on_read_fail = mock_on_read_fail,
	.enable_drdy_output = NULL,
};

static const imu_device_interface_t g_mock_dev_iface_drdy = {
	.name = "MOCK_IMU",
	.configure = mock_configure,
	.read_sample = mock_read_sample,
	.on_read_fail = mock_on_read_fail,
	.enable_drdy_output = mock_enable_drdy,
};

// ---- Callback recording ----

static float g_cb_dt[MAX_CB_SAMPLES];
static float g_cb_yaw_deg = 0.0f;
static uint32_t g_cb_count = 0;
static uint32_t g_cb_target = 0;

static void reset_cb_state(uint32_t target) {
	pthread_mutex_lock(&g_sim_mtx);
	g_cb_count = 0;
	g_cb_target = target;
	g_cb_yaw_deg = 0.0f;
	memset(g_cb_dt, 0, sizeof(g_cb_dt));
	pthread_mutex_unlock(&g_sim_mtx);
}

static void record_cb(float *accel, float *gyro, float *mag, float dt) {
	(void)accel;
	(void)mag;
	pthread_mutex_lock(&g_sim_mtx);
	if (g_cb_count < MAX_CB_SAMPLES) {
		g_cb_dt[g_cb_count] = dt;
	}
	if (g_cb_target == 0 || g_cb_count < g_cb_target) {
		g_cb_yaw_deg += gyro[2] * dt;
	}
	g_cb_count++;
	if (g_cb_target > 0 && g_cb_count >= g_cb_target) {
		pthread_cond_broadcast(&g_sim_cond);
	}
	pthread_mutex_unlock(&g_sim_mtx);
}

static void wait_for_cb_count(uint32_t target) {
	pthread_mutex_lock(&g_sim_mtx);
	while (g_cb_count < target) {
		pthread_cond_wait(&g_sim_cond, &g_sim_mtx);
	}
	pthread_mutex_unlock(&g_sim_mtx);
}

static void fill_changing_sample(uint32_t iter, float accel[3], float gyro[3], float mag[3]) {
	accel[0] = 0.0f;
	accel[1] = 0.0f;
	accel[2] = 1.0f;
	gyro[0] = 0.0f;
	gyro[1] = 0.0f;
	gyro[2] = 100.0f + (float)(iter % 5) * 0.01f;
	mag[0] = 0.0f;
	mag[1] = 0.0f;
	mag[2] = 0.0f;
}

// ---- Test 1: 500 ms read-failure burst in timed mode ----

static bool step_500ms_fail_burst(imu_device_t *dev, uint32_t iter, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	if (iter >= 5 && iter < 55) {
		// 50 consecutive failed reads * 10 ms on_read_fail = 500 ms outage
		return false;
	}
	fill_changing_sample(iter, accel, gyro, mag);
	return true;
}

static void test_dt_recovery_after_500ms_read_fail_timed(void) {
	g_sim_us = 1000000;
	g_sim_yield_nanosleep = false;

	mock_transport_state_t tstate = { .reg_val = 0x5A };
	g_transport_state = &tstate;

	transport_t transport = { .interface = &g_mock_transport_iface };
	mock_dev_priv_t priv = {
		.step_fn = step_500ms_fail_burst,
		.fail_delay_us = 10000, // 10 ms per failure
	};
	imu_device_t dev = {
		.interface = &g_mock_dev_iface_timed,
		.transport = &transport,
		.variant = "TEST",
		.dev_addr = 0x68,
		.priv = &priv,
	};

	reset_cb_state(10);
	imu_thread_set_device(&dev, 1000, NULL);
	imu_thread_start(record_cb);

	wait_for_cb_count(10);
	imu_thread_stop();
	transport_deinit(&transport);
	g_transport_state = NULL;

	// Samples 0..4 are pre-failure; sample 5 is the first recovered sample after 500 ms outage.
	assert(g_cb_count >= 10);
	assert(fabsf(g_cb_dt[0] - 0.001f) < 1e-6f);
	for (int i = 1; i < 5; i++) {
		assert(fabsf(g_cb_dt[i] - 0.001f) < 2e-5f);
	}
	// First recovered sample MUST use nominal dt (0.001 s), never ~0.5 s.
	assert(fabsf(g_cb_dt[5] - 0.001f) < 1e-6f);
	assert(g_cb_dt[6] <= 0.003f + 1e-6f);
	// Integrated yaw across 10 samples at ~100 deg/s must stay ~1 deg, nowhere near 50 deg.
	assert(g_cb_yaw_deg < 2.0f);
}

// ---- Test 2: 500 ms read-failure burst in DRDY mode ----

static void test_dt_recovery_after_500ms_read_fail_drdy(void) {
	g_sim_us = 2000000;
	g_sim_yield_nanosleep = false;
	g_drdy_mode = DRDY_MODE_EDGE;
	g_drdy_step_us = 1000;

	mock_transport_state_t tstate = { .reg_val = 0x42 };
	g_transport_state = &tstate;

	transport_t transport = { .interface = &g_mock_transport_iface };
	drdy_t drdy = {0};
	mock_dev_priv_t priv = {
		.step_fn = step_500ms_fail_burst,
		.fail_delay_us = 10000,
	};
	imu_device_t dev = {
		.interface = &g_mock_dev_iface_drdy,
		.transport = &transport,
		.variant = NULL,
		.dev_addr = 0x68,
		.priv = &priv,
	};

	reset_cb_state(10);
	imu_thread_set_device(&dev, 1000, &drdy);
	assert(dev.use_drdy);
	imu_thread_start(record_cb);

	wait_for_cb_count(10);
	imu_thread_stop();
	transport_deinit(&transport);
	g_transport_state = NULL;

	assert(priv.drdy_enabled == false);
	assert(fabsf(g_cb_dt[5] - 0.001f) < 1e-6f);
	assert(fabsf(g_cb_dt[6] - 0.001f) < 2e-5f);
	assert(g_cb_yaw_deg < 2.0f);
}

// ---- Test 3: dt upper clamp on slow read / clock-stretch stall & DRDY timeout allowance ----

static bool step_slow_read_stall(imu_device_t *dev, uint32_t iter, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	if (iter == 3) {
		// Simulate a 200 ms clock-stretch / preemption stall before returning a sample
		advance_time_us(200000);
	}
	fill_changing_sample(iter, accel, gyro, mag);
	return true;
}

static void test_dt_clamped_on_slow_read_and_allows_single_drdy_timeout(void) {
	g_sim_us = 3000000;
	g_sim_yield_nanosleep = false;

	mock_transport_state_t tstate = { .reg_val = 0x11 };
	g_transport_state = &tstate;

	transport_t transport = { .interface = &g_mock_transport_iface };
	mock_dev_priv_t priv = {
		.step_fn = step_slow_read_stall,
	};
	imu_device_t dev = {
		.interface = &g_mock_dev_iface_timed,
		.transport = &transport,
		.dev_addr = 0x68,
		.priv = &priv,
	};

	reset_cb_state(6);
	imu_thread_set_device(&dev, 1000, NULL);
	imu_thread_start(record_cb);
	wait_for_cb_count(6);
	imu_thread_stop();
	transport_deinit(&transport);
	g_transport_state = NULL;

	// Sample 3 stalled 200 ms after sample 2's timestamp was captured, so sample 4 sees
	// the 200 ms gap and must clamp dt to 3 * nominal_dt = 0.003 s.
	assert(g_cb_dt[3] <= 0.003f + 1e-6f);
	assert(g_cb_dt[4] <= 0.003f + 1e-6f);
	assert(fabsf(g_cb_dt[4] - 0.003f) < 1e-5f);

	// Also verify a single missed DRDY edge (2 * nominal_dt) is preserved below the clamp.
	g_sim_us = 4000000;
	g_drdy_mode = DRDY_MODE_TIMEOUT;
	tstate.deinited = false;
	g_transport_state = &tstate;
	drdy_t drdy = {0};
	priv.iter = 0;
	priv.step_fn = step_slow_read_stall;
	imu_device_t dev_drdy = {
		.interface = &g_mock_dev_iface_drdy,
		.transport = &transport,
		.dev_addr = 0x68,
		.priv = &priv,
	};
	reset_cb_state(3);
	imu_thread_set_device(&dev_drdy, 1000, &drdy);
	imu_thread_start(record_cb);
	wait_for_cb_count(3);
	imu_thread_stop();
	transport_deinit(&transport);
	g_transport_state = NULL;

	assert(fabsf(g_cb_dt[1] - 0.002f) < 1e-4f);
}

// ---- Test 4: frozen streak recovery and terminal_status reporting ----

static bool step_frozen_then_recover(imu_device_t *dev, uint32_t iter, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	if (iter >= 2 && iter < 40) {
		accel[0] = 0.1f;
		accel[1] = 0.2f;
		accel[2] = 0.9f;
		gyro[0] = 0.0f;
		gyro[1] = 0.0f;
		gyro[2] = 50.0f;
		mag[0] = mag[1] = mag[2] = 0.0f;
		if (iter == 38) {
			advance_time_us(100000); // 100 ms gap while frozen
		}
		return true;
	}
	fill_changing_sample(iter, accel, gyro, mag);
	return true;
}

static void test_frozen_recovery_and_terminal_commands(void) {
	g_sim_us = 5000000;
	g_sim_yield_nanosleep = false;

	mock_transport_state_t tstate = { .reg_val = 0xAB };
	g_transport_state = &tstate;

	transport_t transport = { .interface = &g_mock_transport_iface };
	mock_dev_priv_t priv = {
		.step_fn = step_frozen_then_recover,
	};
	imu_device_t dev = {
		.interface = &g_mock_dev_iface_timed,
		.transport = &transport,
		.variant = "TR-C",
		.dev_addr = 0x68,
		.priv = &priv,
	};

	// Before setting device (or after stop), terminal commands must report no active IMU.
	if (g_cmd_status && g_cmd_read_reg) {
		const char *argv_s[] = { "imu_status" };
		reset_print_capture(true);
		g_cmd_status(1, argv_s);
		assert(strstr(g_print_log, "No active IMU.") != NULL);

		const char *argv_r[] = { "imu_read_reg", "0x75" };
		reset_print_capture(true);
		g_cmd_read_reg(2, argv_r);
		assert(strstr(g_print_log, "No active IMU.") != NULL);
	}

	// Wait for samples 0..1 + 31 pre-threshold identical samples + 1 recovered sample = 34 callbacks.
	reset_cb_state(35);
	imu_thread_set_device(&dev, 1000, NULL);
	imu_thread_start(record_cb);
	wait_for_cb_count(35);

	assert(g_cmd_read_reg != NULL);
	assert(g_cmd_status != NULL);

	const char *argv_reg[] = { "imu_read_reg", "0x75" };
	reset_print_capture(true);
	g_cmd_read_reg(2, argv_reg);
	assert(strstr(g_print_log, "Reg 0x75: 0xab (0b10101011)") != NULL);

	const char *argv_bad[] = { "imu_read_reg", "0x1ff" };
	reset_print_capture(true);
	g_cmd_read_reg(2, argv_bad);
	assert(strstr(g_print_log, "Invalid argument(s).") != NULL);

	const char *argv_st[] = { "imu_status" };
	reset_print_capture(true);
	g_cmd_status(1, argv_st);
	assert(strstr(g_print_log, "Model         : MOCK_IMU") != NULL);
	assert(strstr(g_print_log, "Variant       : TR-C") != NULL);
	assert(strstr(g_print_log, "Running       : yes") != NULL);

	imu_thread_stop();
	transport_deinit(&transport);
	g_transport_state = NULL;

	// First callback after unfreezing (index 33: iter 0,1, 2..32=31 identical -> 33 total before frozen,
	// then iter 40 is index 33) must receive nominal dt = 0.001 s despite the 100 ms gap while frozen.
	assert(fabsf(g_cb_dt[33] - 0.001f) < 1e-6f);

	// After stop, terminal commands must report no active IMU and not touch transport.
	reset_print_capture(true);
	g_cmd_status(1, argv_st);
	assert(strstr(g_print_log, "No active IMU.") != NULL);

	reset_print_capture(true);
	g_cmd_read_reg(2, argv_reg);
	assert(strstr(g_print_log, "No active IMU.") != NULL);
}

// ---- Test 5: Concurrent teardown race (terminal_read_reg + terminal_status vs imu_thread_stop + free) ----

static bool step_concurrent_teardown(imu_device_t *dev, uint32_t iter, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	if ((iter % 17) == 0) {
		return false;
	}
	fill_changing_sample(iter, accel, gyro, mag);
	return true;
}

static volatile bool g_stop_workers = false;

static void *terminal_read_reg_worker(void *arg) {
	(void)arg;
	const char *argv[] = { "imu_read_reg", "0x75" };
	while (!__atomic_load_n(&g_stop_workers, __ATOMIC_ACQUIRE)) {
		g_cmd_read_reg(2, argv);
	}
	return NULL;
}

static void *terminal_status_worker(void *arg) {
	(void)arg;
	const char *argv[] = { "imu_status" };
	while (!__atomic_load_n(&g_stop_workers, __ATOMIC_ACQUIRE)) {
		g_cmd_status(1, argv);
	}
	return NULL;
}

static void test_concurrent_teardown_and_terminal_commands(void) {
	g_sim_us = 6000000;
	g_sim_yield_nanosleep = true;
	g_drdy_mode = DRDY_MODE_BLOCK_OR_TICK;
	g_drdy_step_us = 500;
	reset_print_capture(false);

	// Ensure terminal commands are registered before workers start.
	assert(g_cmd_read_reg != NULL && g_cmd_status != NULL);

	__atomic_store_n(&g_stop_workers, false, __ATOMIC_RELEASE);
	pthread_t w_reg, w_status;
	assert(pthread_create(&w_reg, NULL, terminal_read_reg_worker, NULL) == 0);
	assert(pthread_create(&w_status, NULL, terminal_status_worker, NULL) == 0);

	for (int round = 0; round < 200; round++) {
		bool use_drdy = (round % 2) == 0;
		mock_transport_state_t *tstate = calloc(1, sizeof(*tstate));
		transport_t *transport = calloc(1, sizeof(*transport));
		drdy_t *drdy = use_drdy ? calloc(1, sizeof(*drdy)) : NULL;
		mock_dev_priv_t *priv = calloc(1, sizeof(*priv));
		imu_device_t *dev = calloc(1, sizeof(*dev));
		assert(tstate && transport && priv && dev);
		if (use_drdy) {
			assert(drdy);
		}

		tstate->reg_val = (uint8_t)(round & 0xFF);
		tstate->delay_ns = 15000; // 15 us bus transaction to widen overlap window
		g_transport_state = tstate;

		transport->interface = &g_mock_transport_iface;
		priv->step_fn = step_concurrent_teardown;
		priv->fail_delay_us = 1000;

		dev->interface = use_drdy ? &g_mock_dev_iface_drdy : &g_mock_dev_iface_timed;
		dev->transport = transport;
		dev->variant = (round % 3 == 0) ? "9250" : NULL;
		dev->dev_addr = 0x68;
		dev->priv = priv;

		reset_cb_state(0);
		imu_thread_set_device(dev, 1000, drdy);
		imu_thread_start(record_cb);

		struct timespec ts = { .tv_sec = 0, .tv_nsec = 150000 }; // ~150 us run
		nanosleep(&ts, NULL);

		imu_thread_stop();
		transport_deinit(transport);
		g_transport_state = NULL;

		// Free heap objects immediately after teardown; ASan catches any UAF from workers.
		free(dev);
		free(priv);
		free(drdy);
		free(transport);
		free(tstate);
	}

	__atomic_store_n(&g_stop_workers, true, __ATOMIC_RELEASE);
	assert(pthread_join(w_reg, NULL) == 0);
	assert(pthread_join(w_status, NULL) == 0);
}

int main(void) {
	test_dt_recovery_after_500ms_read_fail_timed();
	test_dt_recovery_after_500ms_read_fail_drdy();
	test_dt_clamped_on_slow_read_and_allows_single_drdy_timeout();
	test_frozen_recovery_and_terminal_commands();
	test_concurrent_teardown_and_terminal_commands();

	printf("All imu_thread regression tests passed.\n");
	return 0;
}
