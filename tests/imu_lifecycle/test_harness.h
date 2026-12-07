#ifndef TEST_HARNESS_H_
#define TEST_HARNESS_H_

#include "hal.h"
#include "ch.h"
#include "i2c_bb.h"
#include "device.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

#define MAX_CONFIGURE_CALLS 16
#define MAX_CMD_LOG_BYTES   2048

typedef struct {
	char transport_name[32];
	bool use_drdy;
	uint16_t sample_rate_hz;
	stm32_gpio_t *i2c_sda_gpio;
	int i2c_sda_pin;
	bool succeeded;
} configure_call_record_t;

typedef struct {
	// Controls for mock IMU device
	bool fail_on_spi_hw;
	bool fail_on_spi_bb;
	bool fail_on_i2c_bb;
	bool fail_on_ext_i2c;
	uint16_t override_odr_hz; // 0 = keep requested sample_rate_hz

	// Call logs / counters
	configure_call_record_t cfg_calls[MAX_CONFIGURE_CALLS];
	size_t cfg_call_count;

	int spi_start_count;
	int spi_stop_count;
	int spi_active;

	int i2c_init_count;
	int i2c_tx_rx_count;
	stm32_gpio_t *last_i2c_sda_gpio;
	int last_i2c_sda_pin;

	int drdy_bind_count;
	int drdy_init_count;
	int drdy_deinit_count;
	int drdy_signal_count;
	int drdy_active;
	int drdy_output_enable_count;
	int drdy_output_disable_count;

	tprio_t last_thread_prio;
	pthread_t imu_pthread;
	bool imu_thread_running;
	uint32_t samples_read;

	// Captured terminal/commands output
	char cmd_log[MAX_CMD_LOG_BYTES];
	size_t cmd_log_len;

	// Registered terminal commands
	void (*cmd_imu_status)(int argc, const char **argv);
	void (*cmd_imu_read_reg)(int argc, const char **argv);
} test_harness_t;

extern test_harness_t g_test;

void test_harness_reset(void);
void test_harness_clear_cmd_log(void);

#endif /* TEST_HARNESS_H_ */
