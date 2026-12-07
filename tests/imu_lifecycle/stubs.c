#include "test_harness.h"
#include "hw.h"
#include "commands.h"
#include "terminal.h"
#include "timer.h"
#include "drdy.h"
#include "i2c_bb.h"
#include "spi_bb.h"
#include "mpu9150.h"
#include "icm20948.h"
#include "bmi160_wrapper.h"
#include "lsm6ds3.h"
#include "lsm6dsv32x.h"

#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

test_harness_t g_test;

stm32_gpio_t test_gpio_b = { .id = 1 };
stm32_gpio_t test_gpio_c = { .id = 2 };
stm32_gpio_t test_gpio_fb_sda = { .id = 3 };
stm32_gpio_t test_gpio_fb_scl = { .id = 4 };
stm32_gpio_t test_gpio_ext_sda = { .id = 5 };
stm32_gpio_t test_gpio_ext_scl = { .id = 6 };

SPIDriver SPID1;
SPIDriver SPID3;

static pthread_mutex_t g_sys_lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t g_fake_time_ms = 1000;
static uint32_t g_fake_time_us = 1000000;
static __thread thread_t *tls_self = NULL;

typedef struct {
	thread_t *tp;
	void (*fn)(void *);
	void *arg;
	pthread_mutex_t ready_mtx;
	pthread_cond_t ready_cv;
	bool ready;
} thread_start_ctx_t;

void test_harness_reset(void) {
	// Preserve registered terminal callbacks across resets since imu_thread_set_device
	// registers them once via static m_cmds_registered.
	void (*saved_status)(int, const char **) = g_test.cmd_imu_status;
	void (*saved_read_reg)(int, const char **) = g_test.cmd_imu_read_reg;

	memset(&g_test, 0, sizeof(g_test));
	g_test.cmd_imu_status = saved_status;
	g_test.cmd_imu_read_reg = saved_read_reg;

	memset(&SPID1, 0, sizeof(SPID1));
	memset(&SPID3, 0, sizeof(SPID3));
}

void test_harness_clear_cmd_log(void) {
	g_test.cmd_log[0] = '\0';
	g_test.cmd_log_len = 0;
}

// ---- ChibiOS stubs ----

systime_t chVTGetSystemTimeX(void) {
	return __atomic_load_n(&g_fake_time_ms, __ATOMIC_RELAXED);
}

void chSysLock(void) {
	pthread_mutex_lock(&g_sys_lock);
}

void chSysUnlock(void) {
	pthread_mutex_unlock(&g_sys_lock);
}

void chMtxObjectInit(mutex_t *mp) {
	pthread_mutex_init(&mp->mtx, NULL);
	mp->initialized = true;
}

void chMtxLock(mutex_t *mp) {
	assert(mp != NULL);
	assert(mp->initialized);
	pthread_mutex_lock(&mp->mtx);
}

void chMtxUnlock(mutex_t *mp) {
	assert(mp != NULL);
	assert(mp->initialized);
	pthread_mutex_unlock(&mp->mtx);
}

static void *thread_trampoline(void *p) {
	thread_start_ctx_t *ctx = (thread_start_ctx_t *)p;
	thread_t *tp = ctx->tp;
	void (*fn)(void *) = ctx->fn;
	void *arg = ctx->arg;

	tls_self = tp;

	pthread_mutex_lock(&ctx->ready_mtx);
	g_test.imu_pthread = pthread_self();
	__atomic_store_n(&g_test.imu_thread_running, true, __ATOMIC_RELEASE);
	ctx->ready = true;
	pthread_cond_signal(&ctx->ready_cv);
	pthread_mutex_unlock(&ctx->ready_mtx);

	fn(arg);
	return NULL;
}

thread_t *chThdCreateStatic(void *wsp, size_t size, tprio_t prio,
		void (*pf)(void *), void *arg) {
	assert(size >= sizeof(thread_t));
	thread_t *tp = (thread_t *)wsp;
	memset(tp, 0, sizeof(*tp));
	tp->fn = pf;
	tp->arg = arg;
	g_test.last_thread_prio = prio;

	thread_start_ctx_t ctx = {
		.tp = tp,
		.fn = pf,
		.arg = arg,
		.ready_mtx = PTHREAD_MUTEX_INITIALIZER,
		.ready_cv = PTHREAD_COND_INITIALIZER,
		.ready = false,
	};

	int rc = pthread_create(&tp->pt, NULL, thread_trampoline, &ctx);
	assert(rc == 0);

	pthread_mutex_lock(&ctx.ready_mtx);
	while (!ctx.ready) {
		pthread_cond_wait(&ctx.ready_cv, &ctx.ready_mtx);
	}
	pthread_mutex_unlock(&ctx.ready_mtx);
	pthread_mutex_destroy(&ctx.ready_mtx);
	pthread_cond_destroy(&ctx.ready_cv);

	return tp;
}

void chThdTerminate(thread_t *tp) {
	assert(tp != NULL);
	__atomic_store_n(&tp->terminate, true, __ATOMIC_RELEASE);
}

void chThdWait(thread_t *tp) {
	assert(tp != NULL);
	pthread_join(tp->pt, NULL);
	__atomic_store_n(&g_test.imu_thread_running, false, __ATOMIC_RELEASE);
}

bool chThdShouldTerminateX(void) {
	assert(tls_self != NULL);
	return __atomic_load_n(&tls_self->terminate, __ATOMIC_ACQUIRE);
}

void chThdSleep(systime_t time) {
	__atomic_add_fetch(&g_fake_time_ms, time, __ATOMIC_RELAXED);
	__atomic_add_fetch(&g_fake_time_us, time * 1000U, __ATOMIC_RELAXED);
	usleep(50);
}

void chThdSleepMilliseconds(uint32_t ms) {
	__atomic_add_fetch(&g_fake_time_ms, ms, __ATOMIC_RELAXED);
	__atomic_add_fetch(&g_fake_time_us, ms * 1000U, __ATOMIC_RELAXED);
}

void chRegSetThreadName(const char *name) {
	(void)name;
}

// ---- HAL / Driver stubs ----

void palSetPadMode(stm32_gpio_t *port, uint32_t pad, uint32_t mode) {
	(void)port;
	(void)pad;
	(void)mode;
}

void palSetPad(stm32_gpio_t *port, uint32_t pad) {
	(void)port;
	(void)pad;
}

void palClearPad(stm32_gpio_t *port, uint32_t pad) {
	(void)port;
	(void)pad;
}

void spiAcquireBus(SPIDriver *spip) { (void)spip; }
void spiSelect(SPIDriver *spip) { (void)spip; }
void spiExchange(SPIDriver *spip, size_t n, const void *txbuf, void *rxbuf) {
	(void)spip;
	(void)txbuf;
	memset(rxbuf, 0, n);
}
void spiSend(SPIDriver *spip, size_t n, const void *txbuf) {
	(void)spip;
	(void)n;
	(void)txbuf;
}
void spiUnselect(SPIDriver *spip) { (void)spip; }
void spiReleaseBus(SPIDriver *spip) { (void)spip; }

void spiStart(SPIDriver *spip, const SPIConfig *config) {
	spip->config = config;
	g_test.spi_start_count++;
	g_test.spi_active++;
}

void spiStop(SPIDriver *spip) {
	spip->config = NULL;
	g_test.spi_stop_count++;
	g_test.spi_active--;
}

void i2c_bb_init(i2c_bb_state *s) {
	assert(s != NULL);
	chMtxObjectInit(&s->mutex);
	s->has_started = false;
	s->has_error = false;
	g_test.i2c_init_count++;
	g_test.last_i2c_sda_gpio = s->sda_gpio;
	g_test.last_i2c_sda_pin = s->sda_pin;
}

void i2c_bb_restore_bus(i2c_bb_state *s) {
	assert(s != NULL);
	chMtxLock(&s->mutex);
	chMtxUnlock(&s->mutex);
}

bool i2c_bb_tx_rx(i2c_bb_state *s, uint16_t addr, uint8_t *txbuf, size_t txbytes,
		uint8_t *rxbuf, size_t rxbytes) {
	(void)addr;
	(void)txbuf;
	(void)txbytes;
	assert(s != NULL);
	chMtxLock(&s->mutex);
	if (rxbuf && rxbytes > 0) {
		memset(rxbuf, 0, rxbytes);
	}
	g_test.i2c_tx_rx_count++;
	chMtxUnlock(&s->mutex);
	return true;
}

void spi_bb_init(spi_bb_state *s) {
	assert(s != NULL);
	chMtxObjectInit(&s->mutex);
	s->mutex_init_done = true;
}
void spi_bb_begin(spi_bb_state *s) { (void)s; }
void spi_bb_end(spi_bb_state *s) { (void)s; }
uint8_t spi_bb_exchange_8_mode_3(spi_bb_state *s, uint8_t x) { (void)s; (void)x; return 0; }
void spi_bb_delay(void) {}
void spi_bb_delay_short(void) {}

// ---- DRDY stubs ----

void drdy_bind(drdy_t *drdy, stm32_gpio_t *gpio, uint32_t pin) {
	memset(drdy, 0, sizeof(*drdy));
	drdy->gpio = gpio;
	drdy->pin = pin;
	drdy->exti_line = 1U << pin;
	g_test.drdy_bind_count++;
}

void drdy_init(drdy_t *drdy) {
	(void)drdy;
	g_test.drdy_init_count++;
	g_test.drdy_active++;
}

void drdy_deinit(drdy_t *drdy) {
	(void)drdy;
	g_test.drdy_deinit_count++;
	g_test.drdy_active--;
}

bool drdy_wait(drdy_t *drdy, systime_t timeout) {
	(void)drdy;
	(void)timeout;
	usleep(50);
	return true;
}

void drdy_signal(drdy_t *drdy) {
	(void)drdy;
	g_test.drdy_signal_count++;
}

uint32_t drdy_timestamp(const drdy_t *drdy) {
	(void)drdy;
	return __atomic_add_fetch(&g_fake_time_us, 1000U, __ATOMIC_RELAXED);
}

uint32_t drdy_interrupt_count(const drdy_t *drdy) {
	return drdy->int_count;
}

uint32_t drdy_timeout_count(const drdy_t *drdy) {
	return drdy->timeout_count;
}

// ---- Timer / Terminal / Commands stubs ----

uint32_t timer_time_now(void) {
	return __atomic_add_fetch(&g_fake_time_us, 1000U, __ATOMIC_RELAXED);
}

float timer_calc_diff(uint32_t start, uint32_t end) {
	return (float)(end - start) / 1000000.0f;
}

void commands_printf(const char *format, ...) {
	va_list ap;
	va_start(ap, format);
	if (g_test.cmd_log_len + 1 < sizeof(g_test.cmd_log)) {
		int n = vsnprintf(g_test.cmd_log + g_test.cmd_log_len,
				sizeof(g_test.cmd_log) - g_test.cmd_log_len - 1, format, ap);
		if (n > 0) {
			size_t avail = sizeof(g_test.cmd_log) - 1 - g_test.cmd_log_len;
			g_test.cmd_log_len += (size_t)n < avail ? (size_t)n : avail;
			if (g_test.cmd_log_len + 1 < sizeof(g_test.cmd_log)) {
				g_test.cmd_log[g_test.cmd_log_len++] = '\n';
				g_test.cmd_log[g_test.cmd_log_len] = '\0';
			}
		}
	}
	va_end(ap);
}

void terminal_register_command_callback(
		const char *command,
		const char *help,
		const char *arg_names,
		void (*cbf)(int argc, const char **argv)) {
	(void)help;
	(void)arg_names;
	if (strcmp(command, "imu_status") == 0) {
		g_test.cmd_imu_status = cbf;
	} else if (strcmp(command, "imu_read_reg") == 0) {
		g_test.cmd_imu_read_reg = cbf;
	}
}

// ---- Mock IMU drivers ----

static bool mock_configure(imu_device_t *dev, IMU_FILTER filter, bool use_mag) {
	(void)filter;
	(void)use_mag;

	assert(dev->transport != NULL);
	assert(dev->transport->interface != NULL);

	const char *tname = dev->transport->interface->name;
	bool ok = true;
	if (strcmp(tname, "spi-hw") == 0 && g_test.fail_on_spi_hw) {
		ok = false;
	} else if (strcmp(tname, "spi-bb") == 0 && g_test.fail_on_spi_bb) {
		ok = false;
	} else if (strcmp(tname, "i2c-bb") == 0) {
		if (dev->transport->bus.i2c_bb.sda_gpio == HW_I2C_SDA_PORT && g_test.fail_on_ext_i2c) {
			ok = false;
		} else if (g_test.fail_on_i2c_bb) {
			ok = false;
		}
	}

	if (ok && g_test.override_odr_hz > 0) {
		dev->sample_rate_hz = g_test.override_odr_hz;
	}

	if (g_test.cfg_call_count < MAX_CONFIGURE_CALLS) {
		configure_call_record_t *rec = &g_test.cfg_calls[g_test.cfg_call_count++];
		snprintf(rec->transport_name, sizeof(rec->transport_name), "%s", tname);
		rec->use_drdy = dev->use_drdy;
		rec->sample_rate_hz = dev->sample_rate_hz;
		if (strcmp(tname, "i2c-bb") == 0) {
			rec->i2c_sda_gpio = dev->transport->bus.i2c_bb.sda_gpio;
			rec->i2c_sda_pin = dev->transport->bus.i2c_bb.sda_pin;
		}
		rec->succeeded = ok;
	}

	return ok;
}

static bool mock_read_sample(imu_device_t *dev, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	uint32_t n = __atomic_add_fetch(&g_test.samples_read, 1, __ATOMIC_RELAXED);
	float jitter = (float)(n & 7U) * 1e-4f;
	accel[0] = 0.01f + jitter;
	accel[1] = -0.01f;
	accel[2] = 1.0f;
	gyro[0] = 0.5f + jitter;
	gyro[1] = -0.2f;
	gyro[2] = 0.1f;
	mag[0] = 0.0f;
	mag[1] = 0.0f;
	mag[2] = 0.0f;
	return true;
}

static void mock_enable_drdy_output(imu_device_t *dev, bool enable) {
	(void)dev;
	if (enable) {
		g_test.drdy_output_enable_count++;
	} else {
		g_test.drdy_output_disable_count++;
	}
}

static const imu_device_interface_t mock_imu_iface = {
	.name = "mock-imu",
	.configure = mock_configure,
	.read_sample = mock_read_sample,
	.on_read_fail = NULL,
	.enable_drdy_output = mock_enable_drdy_output,
};

static imu_device_t make_mock_device(transport_t *transport) {
	return (imu_device_t){
		.interface = &mock_imu_iface,
		.transport = transport,
		.dev_addr = 0x6A,
	};
}

imu_device_t mpu9150_device(transport_t *transport) { return make_mock_device(transport); }
imu_device_t icm20948_device(transport_t *transport) { return make_mock_device(transport); }
imu_device_t bmi160_device(transport_t *transport, uint8_t interface) {
	(void)interface;
	return make_mock_device(transport);
}
imu_device_t lsm6ds3_device(transport_t *transport) { return make_mock_device(transport); }
imu_device_t lsm6dsv32x_device(transport_t *transport) { return make_mock_device(transport); }
