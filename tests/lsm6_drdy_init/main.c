#include "lsm6ds3.h"
#include "lsm6dsv32x.h"
#include "imu_thread.h"
#include "drdy.h"
#include "transport.h"
#include "commands.h"
#include "terminal.h"
#include "timer.h"
#include "utils_math.h"

#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// ---- ChibiOS / firmware stubs ----

systime_t test_systime = 0;
static volatile bool g_thd_terminate = false;
static thread_t g_thd_obj = {0};
static void (*g_thd_fn)(void *) = NULL;
static void *g_thd_arg = NULL;

thread_t *chThdCreateStatic(void *wa, size_t size, tprio_t prio, void (*fn)(void *), void *arg) {
	(void)wa;
	(void)size;
	(void)prio;
	g_thd_terminate = false;
	g_thd_obj.terminated = false;
	g_thd_fn = fn;
	g_thd_arg = arg;
	if (g_thd_fn) {
		g_thd_fn(g_thd_arg);
	}
	return &g_thd_obj;
}

void chThdTerminate(thread_t *tp) {
	if (tp) {
		tp->terminated = true;
	}
	g_thd_terminate = true;
}

void chThdWait(thread_t *tp) {
	(void)tp;
}

bool chThdShouldTerminateX(void) {
	return g_thd_terminate;
}

void commands_printf(const char *format, ...) {
	(void)format;
	va_list ap;
	va_start(ap, format);
	va_end(ap);
}

void terminal_register_command_callback(
		const char *command,
		const char *help,
		const char *arg_names,
		void (*cbf)(int argc, const char **argv)) {
	(void)command;
	(void)help;
	(void)arg_names;
	(void)cbf;
}

void utils_byte_to_binary(uint8_t x, char *b) {
	for (int i = 0; i < 8; i++) {
		b[i] = (x & (1u << (7 - i))) ? '1' : '0';
	}
	b[8] = '\0';
}

// ---- Simulated time & register-level IMU model ----

static double g_sim_time_us = 0.0;
static uint32_t g_timer_ticks = 0; // 14 MHz TIM5

uint32_t timer_time_now(void) {
	return g_timer_ticks;
}

float timer_calc_diff(uint32_t start, uint32_t time) {
	return (float)(time - start) / 14000000.0f;
}

void timer_sleep(float seconds) {
	g_sim_time_us += (double)seconds * 1e6;
	g_timer_ticks += (uint32_t)(seconds * 14000000.0f);
}

#define MAX_OPS 256

typedef struct {
	bool is_write;
	uint8_t addr;
	uint8_t reg;
	uint8_t val;
	double time_us;
} reg_op_t;

typedef struct {
	uint8_t who_am_i;
	uint8_t dev_addr;
	uint8_t regs[256];
	bool written_after_reset[256];
	int write_order[256]; // 1-based sequence index of latest write after reset, 0 if unwritten
	int seq;

	int sw_reset_count;
	int sw_reset_clear_reads;
	int sw_reset_reads_left;
	bool sw_reset_while_powered_down;
	bool powered_down;
	double power_down_enter_us;
	double power_down_before_reset_us;
	double power_down_before_odr_us;

	reg_op_t ops[MAX_OPS];
	int op_count;
} mock_chip_t;

static mock_chip_t g_chip;

static bool chip_is_powered_down(const mock_chip_t *c) {
	if (c->who_am_i == 0x70) {
		return (c->regs[0x10] & 0x0F) == 0 && (c->regs[0x11] & 0x0F) == 0;
	}
	return (c->regs[0x10] & 0xF0) == 0 && (c->regs[0x11] & 0xF0) == 0;
}

static void chip_init(uint8_t who_am_i, uint8_t dev_addr) {
	memset(&g_chip, 0, sizeof(g_chip));
	g_sim_time_us = 0.0;
	g_timer_ticks = 0;
	g_chip.who_am_i = who_am_i;
	g_chip.dev_addr = dev_addr;
	g_chip.regs[0x0F] = who_am_i;
	g_chip.regs[0x12] = (who_am_i == 0x70) ? 0x44 : 0x04; // IF_INC=1 (and BDU=1 on DSV32X)
	g_chip.powered_down = true;
}

static void chip_apply_sw_reset(mock_chip_t *c) {
	uint8_t id = c->who_am_i;
	memset(c->regs, 0, sizeof(c->regs));
	c->regs[0x0F] = id;
	c->regs[0x12] = (id == 0x70) ? 0x44 : 0x04;
	memset(c->written_after_reset, 0, sizeof(c->written_after_reset));
	memset(c->write_order, 0, sizeof(c->write_order));
	c->seq = 0;
	c->powered_down = true;
}

static bool mock_read_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, uint8_t *rx, size_t len) {
	bool is_spi = transport_is_spi(t);
	if (!is_spi && dev_addr != g_chip.dev_addr) {
		return false;
	}

	for (size_t i = 0; i < len; i++) {
		uint8_t r = (uint8_t)(reg + i);
		if (r == 0x12 && g_chip.sw_reset_reads_left > 0) {
			g_chip.sw_reset_reads_left--;
			rx[i] = (uint8_t)(g_chip.regs[0x12] | 0x01);
			if (g_chip.sw_reset_reads_left == 0) {
				g_chip.regs[0x12] &= (uint8_t)~0x01;
			}
		} else {
			rx[i] = g_chip.regs[r];
		}

		if (g_chip.op_count < MAX_OPS) {
			g_chip.ops[g_chip.op_count++] = (reg_op_t){
				.is_write = false,
				.addr = dev_addr,
				.reg = r,
				.val = rx[i],
				.time_us = g_sim_time_us,
			};
		}
	}
	return true;
}

static bool mock_write_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, const uint8_t *tx, size_t len) {
	bool is_spi = transport_is_spi(t);
	if (!is_spi && dev_addr != g_chip.dev_addr) {
		return false;
	}

	for (size_t i = 0; i < len; i++) {
		uint8_t r = (uint8_t)(reg + i);
		uint8_t v = tx[i];

		if (g_chip.op_count < MAX_OPS) {
			g_chip.ops[g_chip.op_count++] = (reg_op_t){
				.is_write = true,
				.addr = dev_addr,
				.reg = r,
				.val = v,
				.time_us = g_sim_time_us,
			};
		}

		if (r == 0x12 && (v & 0x01)) {
			g_chip.sw_reset_count++;
			g_chip.sw_reset_while_powered_down = chip_is_powered_down(&g_chip);
			if (g_chip.powered_down) {
				g_chip.power_down_before_reset_us = g_sim_time_us - g_chip.power_down_enter_us;
			}
			chip_apply_sw_reset(&g_chip);
			if (g_chip.sw_reset_clear_reads > 0) {
				g_chip.sw_reset_reads_left = g_chip.sw_reset_clear_reads;
				g_chip.regs[0x12] |= 0x01;
			}
			continue;
		}

		bool was_pd = g_chip.powered_down;
		g_chip.regs[r] = v;
		g_chip.written_after_reset[r] = true;
		g_chip.write_order[r] = ++g_chip.seq;

		bool now_pd = chip_is_powered_down(&g_chip);
		if (!was_pd && now_pd) {
			g_chip.powered_down = true;
			g_chip.power_down_enter_us = g_sim_time_us;
		} else if (was_pd && !now_pd) {
			g_chip.powered_down = false;
			g_chip.power_down_before_odr_us = g_sim_time_us - g_chip.power_down_enter_us;
		}
	}
	return true;
}

static uint16_t mock_max_rate(transport_t *t) {
	(void)t;
	return 10000;
}

static const transport_interface_t iface_spi_hw = {
	.name = "spi-hw",
	.cpu_bound = false,
	.max_sample_rate = mock_max_rate,
	.read_reg = mock_read_reg,
	.write_reg = mock_write_reg,
};

static const transport_interface_t iface_spi_bb = {
	.name = "spi-bb",
	.cpu_bound = true,
	.max_sample_rate = mock_max_rate,
	.read_reg = mock_read_reg,
	.write_reg = mock_write_reg,
};

static const transport_interface_t iface_i2c_bb = {
	.name = "i2c-bb",
	.cpu_bound = true,
	.max_sample_rate = mock_max_rate,
	.read_reg = mock_read_reg,
	.write_reg = mock_write_reg,
};

// ---- DRDY mock for testing imu_thread.c ----

typedef struct {
	uint32_t turn_on_ms;
	bool unwired;
	int max_iterations;
	int wait_calls;
	systime_t wait_timeouts[16];
} drdy_sim_t;

static drdy_sim_t g_drdy_sim;

void drdy_bind(drdy_t *drdy, stm32_gpio_t *gpio, uint32_t pin) {
	memset(drdy, 0, sizeof(*drdy));
	drdy->gpio = gpio;
	drdy->pin = pin;
	drdy->exti_line = 1u << pin;
}

void drdy_init(drdy_t *drdy) {
	(void)drdy;
}

void drdy_deinit(drdy_t *drdy) {
	(void)drdy;
}

bool drdy_wait(drdy_t *drdy, systime_t timeout) {
	int idx = g_drdy_sim.wait_calls++;
	if (idx < 16) {
		g_drdy_sim.wait_timeouts[idx] = timeout;
	}

	bool result = false;
	if (g_drdy_sim.unwired) {
		test_systime += timeout;
		g_timer_ticks += (uint32_t)(((uint64_t)timeout * 14000000ULL) / CH_CFG_ST_FREQUENCY);
		drdy->timeout_count++;
		result = false;
	} else {
		uint32_t wait_ms = (idx == 0) ? g_drdy_sim.turn_on_ms : 1;
		systime_t needed = MS2ST(wait_ms);
		if (idx == 0 && timeout < needed) {
			test_systime += timeout;
			g_timer_ticks += (uint32_t)(((uint64_t)timeout * 14000000ULL) / CH_CFG_ST_FREQUENCY);
			drdy->timeout_count++;
			result = false;
		} else {
			test_systime += needed;
			g_timer_ticks += (uint32_t)(((uint64_t)needed * 14000000ULL) / CH_CFG_ST_FREQUENCY);
			drdy->timestamp = g_timer_ticks;
			drdy->int_count++;
			result = true;
		}
	}

	if (g_drdy_sim.wait_calls > g_drdy_sim.max_iterations + 2) {
		g_thd_terminate = true;
	}
	return result;
}

void drdy_signal(drdy_t *drdy) {
	(void)drdy;
}

uint32_t drdy_timestamp(const drdy_t *drdy) {
	return drdy->timestamp;
}

uint32_t drdy_interrupt_count(const drdy_t *drdy) {
	return drdy->int_count;
}

uint32_t drdy_timeout_count(const drdy_t *drdy) {
	return drdy->timeout_count;
}

// ---- Test cases ----

static void test_lsm6ds3_trc_drdy_spi(void) {
	chip_init(0x6A, LSM6DS3_ACC_GYRO_ADDR_A);
	transport_t tr = { .interface = &iface_spi_hw };
	imu_device_t dev = lsm6ds3_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;

	assert(dev.interface->configure(&dev, IMU_FILTER_MEDIUM, false));
	assert(dev.variant != NULL && strcmp(dev.variant, "TR-C") == 0);
	assert(dev.sample_rate_hz == 1660);

	// Reset happened cleanly while powered down, INT1_CTRL cleared.
	assert(g_chip.sw_reset_count == 1);
	assert(g_chip.sw_reset_while_powered_down);
	assert(g_chip.regs[0x0D] == 0x00);

	// Pulsed DRDY enabled on TR-C (0x0B == 0x80).
	assert(g_chip.regs[0x0B] == 0x80);

	// CTRL4_C: LPF1_SEL_G (0x02) | DRDY_MASK (0x08) | I2C_DISABLE (0x04) = 0x0E.
	assert(g_chip.regs[0x13] == 0x0E);
	assert(g_chip.regs[0x12] == (LSM6DS3_ACC_GYRO_BDU_BLOCK_UPDATE | LSM6DS3_ACC_GYRO_IF_INC_ENABLED));

	// Write order: CTRL3_C, CTRL4_C, DRDY_PULSE_CFG_G, CTRL8_XL, CTRL6_G all before CTRL1_XL & CTRL2_G.
	assert(g_chip.write_order[0x12] > 0);
	assert(g_chip.write_order[0x13] > 0);
	assert(g_chip.write_order[0x0B] > 0);
	assert(g_chip.write_order[0x17] > 0);
	assert(g_chip.write_order[0x15] > 0);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x12]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x13]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x0B]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x17]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x15]);
	assert(g_chip.write_order[0x11] > g_chip.write_order[0x10]);
}

static void test_lsm6ds3_original_drdy_i2c_leaves_0x0b_untouched(void) {
	chip_init(0x69, LSM6DS3_ACC_GYRO_ADDR_B);
	// Pre-seed 0x0B (ORIENT_CFG_G) after reset check via sentinel in ops; note SW_RESET clears regs,
	// so verify written_after_reset[0x0B] == false and no write op to 0x0B occurs at all.
	transport_t tr = { .interface = &iface_i2c_bb };
	imu_device_t dev = lsm6ds3_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;

	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert(dev.dev_addr == LSM6DS3_ACC_GYRO_ADDR_B);
	assert(dev.variant == NULL);
	assert(g_chip.sw_reset_count == 1);

	// 0x0B must never be touched on original LSM6DS3 (0x69).
	assert(!g_chip.written_after_reset[0x0B]);
	for (int i = 0; i < g_chip.op_count; i++) {
		assert(!(g_chip.ops[i].is_write && g_chip.ops[i].reg == 0x0B));
	}

	// CTRL4_C: BW_SCAL_ODR (0x80) | DRDY_MASK (0x08), I2C_DISABLE (0x04) clear.
	assert(g_chip.regs[0x13] == 0x88);
	assert((g_chip.regs[0x13] & 0x04) == 0);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x13]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x12]);
}

static void test_lsm6ds3_spi_bb_vs_i2c_bb_spi(void) {
	// spi-bb must set I2C_DISABLE.
	chip_init(0x6A, LSM6DS3_ACC_GYRO_ADDR_A);
	transport_t tr_spi_bb = { .interface = &iface_spi_bb };
	imu_device_t dev = lsm6ds3_device(&tr_spi_bb);
	dev.use_drdy = false;
	dev.sample_rate_hz = 1000;
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert((g_chip.regs[0x13] & 0x04) == 0x04);

	// i2c-bb (including IMU_COM_I2C_BB_SPI) must NOT set I2C_DISABLE.
	chip_init(0x6A, LSM6DS3_ACC_GYRO_ADDR_A);
	transport_t tr_i2c_bb = { .interface = &iface_i2c_bb };
	dev = lsm6ds3_device(&tr_i2c_bb);
	dev.use_drdy = false;
	dev.sample_rate_hz = 1000;
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert((g_chip.regs[0x13] & 0x04) == 0);
}

static void test_lsm6ds3_warm_reset_drdy_to_poll_clears_stale(void) {
	chip_init(0x6A, LSM6DS3_ACC_GYRO_ADDR_A);
	// Simulate pre-existing DRDY / FIFO / ODR state from a previous run or warm reset.
	g_chip.regs[0x0A] = 0x26; // FIFO_CTRL5
	g_chip.regs[0x0B] = 0x80; // DRDY_PULSED
	g_chip.regs[0x0D] = 0x02; // INT1_DRDY_G
	g_chip.regs[0x10] = 0x84; // XL active
	g_chip.regs[0x11] = 0x8C; // G active
	g_chip.regs[0x13] = 0x0E;
	g_chip.powered_down = false;

	transport_t tr = { .interface = &iface_spi_hw };
	imu_device_t dev = lsm6ds3_device(&tr);
	dev.use_drdy = false;
	dev.sample_rate_hz = 1000;

	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert(g_chip.sw_reset_count == 1);
	assert(g_chip.sw_reset_while_powered_down);
	assert(g_chip.regs[0x0A] == 0x00);
	assert(g_chip.regs[0x0B] == 0x00);
	assert(g_chip.regs[0x0D] == 0x00);
	assert(g_chip.regs[0x13] == (LSM6DS3_ACC_GYRO_LPF1_SEL_G_ENABLED | LSM6DS3_ACC_GYRO_I2C_DISABLE_SPI_ONLY));
}

static void test_lsm6dsv32x_drdy_spi(void) {
	chip_init(0x70, 0x6A);
	// Simulate warm reconfig from active state with stale INT1_CTRL, FIFO, and OIS bits.
	g_chip.regs[0x0A] = 0x33;
	g_chip.regs[0x0D] = 0x02;
	g_chip.regs[0x10] = 0x0C; // XL active
	g_chip.regs[0x11] = 0x0C; // G active
	g_chip.regs[0x70] = 0xFF; // OIS bits
	g_chip.powered_down = false;

	transport_t tr = { .interface = &iface_spi_hw };
	imu_device_t dev = lsm6dsv32x_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;

	assert(dev.interface->configure(&dev, IMU_FILTER_HIGH, false));
	assert(dev.sample_rate_hz == 1920);

	// Power-down >= 300 us before SW_RESET and before ODR re-enable.
	assert(g_chip.sw_reset_count == 1);
	assert(g_chip.sw_reset_while_powered_down);
	assert(g_chip.power_down_before_reset_us >= 300.0);
	assert(g_chip.power_down_before_odr_us >= 300.0);

	// Stale registers cleared, SPI I2C_I3C_disable set.
	assert(g_chip.regs[0x0A] == 0x00);
	assert(g_chip.regs[0x0D] == 0x00);
	assert(g_chip.regs[0x70] == 0x00);
	assert(g_chip.regs[0x03] == 0x01); // IF_CFG bit 0: I2C_I3C_disable

	// CTRL3 = BDU | IF_INC, CTRL4 = DRDY_MASK (0x08) | DRDY_PULSED (0x02), CTRL9 has XL_FASTSETTL_MODE.
	assert(g_chip.regs[0x12] == 0x44);
	assert(g_chip.regs[0x13] == 0x0A);
	assert((g_chip.regs[0x18] & 0x20) == 0x20);

	// Ordering: IF_CFG, CTRL3, CTRL4, CTRL8, CTRL9, CTRL6, CTRL7 all written before CTRL1/CTRL2.
	assert(g_chip.write_order[0x03] > 0);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x03]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x12]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x13]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x17]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x18]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x15]);
	assert(g_chip.write_order[0x10] > g_chip.write_order[0x16]);
	assert(g_chip.write_order[0x11] > g_chip.write_order[0x10]);
}

static void test_lsm6dsv32x_i2c_and_spi_bb_poll(void) {
	// I2C poll mode: IF_CFG bit 0 stays 0, CTRL4 stays 0, ODR = 7680 Hz (0x0C).
	chip_init(0x70, 0x6B);
	g_chip.regs[0x0D] = 0x02;
	transport_t tr_i2c = { .interface = &iface_i2c_bb };
	imu_device_t dev = lsm6dsv32x_device(&tr_i2c);
	dev.use_drdy = false;
	dev.sample_rate_hz = 1000;

	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert(dev.dev_addr == 0x6B);
	assert((g_chip.regs[0x03] & 0x01) == 0);
	assert(g_chip.regs[0x0D] == 0x00);
	assert(g_chip.regs[0x13] == 0x00);
	assert(g_chip.regs[0x10] == 0x0C);
	assert(g_chip.regs[0x11] == 0x0C);

	// spi-bb sets IF_CFG bit 0.
	chip_init(0x70, 0x6A);
	transport_t tr_spi_bb = { .interface = &iface_spi_bb };
	dev = lsm6dsv32x_device(&tr_spi_bb);
	dev.use_drdy = false;
	dev.sample_rate_hz = 1000;
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert(g_chip.regs[0x03] == 0x01);
}

static void test_sw_reset_delayed_and_stuck(void) {
	// Delayed self-clear (clears on 3rd read of CTRL3): succeeds on both drivers.
	chip_init(0x6A, LSM6DS3_ACC_GYRO_ADDR_A);
	g_chip.sw_reset_clear_reads = 3;
	transport_t tr = { .interface = &iface_spi_hw };
	imu_device_t dev = lsm6ds3_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));

	chip_init(0x70, 0x6A);
	g_chip.sw_reset_clear_reads = 3;
	dev = lsm6dsv32x_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false));

	// Stuck SW_RESET (never clears): fails cleanly on both drivers.
	chip_init(0x6A, LSM6DS3_ACC_GYRO_ADDR_A);
	g_chip.sw_reset_clear_reads = 99;
	dev = lsm6ds3_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;
	assert(!dev.interface->configure(&dev, IMU_FILTER_LOW, false));

	chip_init(0x70, 0x6A);
	g_chip.sw_reset_clear_reads = 99;
	dev = lsm6dsv32x_device(&tr);
	dev.use_drdy = true;
	dev.sample_rate_hz = 1000;
	assert(!dev.interface->configure(&dev, IMU_FILTER_LOW, false));
}

static int g_cb_count = 0;

static bool dummy_read_sample(imu_device_t *dev, float accel[3], float gyro[3], float mag[3]) {
	(void)dev;
	static float k = 0.0f;
	k += 0.01f;
	accel[0] = k; accel[1] = 0.0f; accel[2] = 1.0f;
	gyro[0] = k; gyro[1] = 0.0f; gyro[2] = 0.0f;
	mag[0] = 0.0f; mag[1] = 0.0f; mag[2] = 0.0f;
	return true;
}

static void dummy_enable_drdy(imu_device_t *dev, bool enable) {
	(void)dev;
	(void)enable;
}

static void dummy_cb(float *accel, float *gyro, float *mag, float dt) {
	(void)accel;
	(void)gyro;
	(void)mag;
	assert(dt > 0.0f);
	g_cb_count++;
	if (g_cb_count >= g_drdy_sim.max_iterations) {
		g_thd_terminate = true;
	}
}

static void test_drdy_startup_settle(void) {
	static const imu_device_interface_t sim_iface = {
		.name = "SIM",
		.read_sample = dummy_read_sample,
		.enable_drdy_output = dummy_enable_drdy,
	};
	transport_t tr = { .interface = &iface_spi_hw };
	stm32_gpio_t gpio = {0};
	drdy_t drdy;

	// 1. High-rate (6660 Hz) with 151 ms gyro turn-on masking period -> zero DRDY timeouts.
	memset(&g_drdy_sim, 0, sizeof(g_drdy_sim));
	g_drdy_sim.turn_on_ms = 151;
	g_drdy_sim.max_iterations = 4;
	g_cb_count = 0;
	test_systime = 0;
	g_timer_ticks = 0;

	imu_device_t dev = { .interface = &sim_iface, .transport = &tr };
	drdy_bind(&drdy, &gpio, 9);
	imu_thread_set_device(&dev, 6660, &drdy);
	imu_thread_start(dummy_cb);
	imu_thread_stop();

	assert(drdy_timeout_count(&drdy) == 0);
	assert(drdy_interrupt_count(&drdy) == 4);
	assert(g_cb_count == 4);
	assert(g_drdy_sim.wait_timeouts[0] >= MS2ST(200));
	assert(g_drdy_sim.wait_timeouts[1] == 2 * US2ST(1000000 / 6660));

	// 2. Low-rate (15 Hz) with 220 ms turn-on + settling -> still zero DRDY timeouts.
	memset(&g_drdy_sim, 0, sizeof(g_drdy_sim));
	g_drdy_sim.turn_on_ms = 220;
	g_drdy_sim.max_iterations = 3;
	g_cb_count = 0;
	test_systime = 0;
	g_timer_ticks = 0;

	dev = (imu_device_t){ .interface = &sim_iface, .transport = &tr };
	drdy_bind(&drdy, &gpio, 9);
	imu_thread_set_device(&dev, 15, &drdy);
	imu_thread_start(dummy_cb);
	imu_thread_stop();

	assert(drdy_timeout_count(&drdy) == 0);
	assert(drdy_interrupt_count(&drdy) == 3);
	assert(g_cb_count == 3);

	// 3. Unwired DRDY pin: startup waits once (>= 200 ms), then falls back to 2 * period.
	memset(&g_drdy_sim, 0, sizeof(g_drdy_sim));
	g_drdy_sim.unwired = true;
	g_drdy_sim.max_iterations = 3;
	g_cb_count = 0;
	test_systime = 0;
	g_timer_ticks = 0;

	dev = (imu_device_t){ .interface = &sim_iface, .transport = &tr };
	drdy_bind(&drdy, &gpio, 9);
	imu_thread_set_device(&dev, 1000, &drdy);
	imu_thread_start(dummy_cb);
	imu_thread_stop();

	assert(drdy_timeout_count(&drdy) == 3);
	assert(drdy_interrupt_count(&drdy) == 0);
	assert(g_cb_count == 3);
	assert(g_drdy_sim.wait_timeouts[0] >= MS2ST(200));
	assert(g_drdy_sim.wait_timeouts[1] == 2 * US2ST(1000000 / 1000));
	assert(g_drdy_sim.wait_timeouts[2] == 2 * US2ST(1000000 / 1000));
}

int main(void) {
	test_lsm6ds3_trc_drdy_spi();
	test_lsm6ds3_original_drdy_i2c_leaves_0x0b_untouched();
	test_lsm6ds3_spi_bb_vs_i2c_bb_spi();
	test_lsm6ds3_warm_reset_drdy_to_poll_clears_stale();
	test_lsm6dsv32x_drdy_spi();
	test_lsm6dsv32x_i2c_and_spi_bb_poll();
	test_sw_reset_delayed_and_stuck();
	test_drdy_startup_settle();
	printf("All lsm6_drdy_init tests passed.\n");
	return 0;
}
