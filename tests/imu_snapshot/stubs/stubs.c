#include "ch.h"
#include "commands.h"
#include "imu_thread.h"
#include "mpu9150.h"
#include "icm20948.h"
#include "bmi160_wrapper.h"
#include "lsm6ds3.h"
#include "lsm6dsv32x.h"
#include "transport_i2c_bb.h"
#include "transport_spi_bb.h"
#include "transport_spi_hw.h"
#include "test_stubs.h"

#include <stddef.h>

static uint32_t g_systime_ticks = 0;
static uint16_t g_configured_rate_hz = 0;
static imu_cb_t g_imu_cb = NULL;
static imu_device_t *g_dev = NULL;

void test_stubs_reset(void) {
	__atomic_store_n(&g_systime_ticks, 0U, __ATOMIC_RELEASE);
	g_configured_rate_hz = 0;
	g_imu_cb = NULL;
	g_dev = NULL;
}

void test_set_systime_ms(uint32_t ms) {
	__atomic_store_n(&g_systime_ticks, (systime_t)ms * (CH_CFG_ST_FREQUENCY / 1000U), __ATOMIC_RELEASE);
}

void test_set_configured_rate_hz(uint16_t rate_hz) {
	g_configured_rate_hz = rate_hz;
}

imu_cb_t test_get_read_callback(void) {
	return g_imu_cb;
}

systime_t chVTGetSystemTimeX(void) {
	return __atomic_load_n(&g_systime_ticks, __ATOMIC_ACQUIRE);
}

void chThdSleepMilliseconds(uint32_t ms) {
	(void)ms;
}

void commands_printf(const char *format, ...) {
	(void)format;
}

static uint16_t stub_max_sample_rate(transport_t *t) {
	(void)t;
	return 900;
}

static bool stub_read_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, uint8_t *rx, size_t len) {
	(void)t;
	(void)dev_addr;
	(void)reg;
	(void)rx;
	(void)len;
	return true;
}

static bool stub_write_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, const uint8_t *tx, size_t len) {
	(void)t;
	(void)dev_addr;
	(void)reg;
	(void)tx;
	(void)len;
	return true;
}

static void stub_deinit(transport_t *t) {
	(void)t;
}

static const transport_interface_t stub_transport_if = {
	.name = "stub-i2c",
	.cpu_bound = true,
	.max_sample_rate = stub_max_sample_rate,
	.read_reg = stub_read_reg,
	.write_reg = stub_write_reg,
	.recover = NULL,
	.deinit = stub_deinit,
};

void transport_i2c_bb_init(transport_t *t, stm32_gpio_t *sda_gpio, uint8_t sda_pin,
		stm32_gpio_t *scl_gpio, uint8_t scl_pin, uint32_t bus_speed_hz) {
	(void)sda_gpio;
	(void)sda_pin;
	(void)scl_gpio;
	(void)scl_pin;
	(void)bus_speed_hz;
	t->interface = &stub_transport_if;
}

void transport_spi_bb_init(transport_t *t, stm32_gpio_t *nss_gpio, uint8_t nss_pin,
		stm32_gpio_t *sck_gpio, uint8_t sck_pin, stm32_gpio_t *mosi_gpio, uint8_t mosi_pin,
		stm32_gpio_t *miso_gpio, uint8_t miso_pin) {
	(void)nss_gpio;
	(void)nss_pin;
	(void)sck_gpio;
	(void)sck_pin;
	(void)mosi_gpio;
	(void)mosi_pin;
	(void)miso_gpio;
	(void)miso_pin;
	t->interface = &stub_transport_if;
}

void transport_spi_hw_init(transport_t *t, SPIDriver *spid, uint32_t af,
		stm32_gpio_t *nss_gpio, uint8_t nss_pin, stm32_gpio_t *sck_gpio, uint8_t sck_pin,
		stm32_gpio_t *mosi_gpio, uint8_t mosi_pin, stm32_gpio_t *miso_gpio, uint8_t miso_pin,
		uint32_t bus_speed_hz) {
	(void)spid;
	(void)af;
	(void)nss_gpio;
	(void)nss_pin;
	(void)sck_gpio;
	(void)sck_pin;
	(void)mosi_gpio;
	(void)mosi_pin;
	(void)miso_gpio;
	(void)miso_pin;
	(void)bus_speed_hz;
	t->interface = &stub_transport_if;
}

static bool stub_dev_configure(imu_device_t *dev, IMU_FILTER filter, bool use_mag) {
	(void)filter;
	(void)use_mag;
	if (g_configured_rate_hz > 0) {
		dev->sample_rate_hz = g_configured_rate_hz;
	}
	return true;
}

static bool stub_dev_read_sample(imu_device_t *dev, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	accel[0] = 0.0f;
	accel[1] = 0.0f;
	accel[2] = 1.0f;
	gyro[0] = 0.0f;
	gyro[1] = 0.0f;
	gyro[2] = 0.0f;
	mag[0] = 0.0f;
	mag[1] = 0.0f;
	mag[2] = 0.0f;
	return true;
}

static const imu_device_interface_t stub_dev_if = {
	.name = "stub-imu",
	.configure = stub_dev_configure,
	.read_sample = stub_dev_read_sample,
	.on_read_fail = NULL,
	.enable_drdy_output = NULL,
};

static imu_device_t make_stub_device(transport_t *transport) {
	imu_device_t dev = {
		.interface = &stub_dev_if,
		.transport = transport,
		.variant = NULL,
		.dev_addr = 0,
		.sample_rate_hz = 0,
		.use_drdy = false,
		.priv = NULL,
	};
	return dev;
}

imu_device_t mpu9150_device(transport_t *transport) {
	return make_stub_device(transport);
}

imu_device_t icm20948_device(transport_t *transport) {
	return make_stub_device(transport);
}

imu_device_t bmi160_device(transport_t *transport, uint8_t intf) {
	(void)intf;
	return make_stub_device(transport);
}

imu_device_t lsm6ds3_device(transport_t *transport) {
	return make_stub_device(transport);
}

imu_device_t lsm6dsv32x_device(transport_t *transport) {
	return make_stub_device(transport);
}

void imu_thread_set_device(imu_device_t *dev, uint16_t rate_hz, drdy_t *drdy) {
	(void)drdy;
	g_dev = dev;
	dev->use_drdy = false;
	dev->sample_rate_hz = rate_hz;
}

void imu_thread_start(void (*cb)(float *accel, float *gyro, float *mag, float dt)) {
	g_imu_cb = cb;
}

void imu_thread_stop(void) {
	g_imu_cb = NULL;
	g_dev = NULL;
}
