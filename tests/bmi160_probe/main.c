#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bmi160_wrapper.h"

typedef enum {
	BUS_NORMAL = 0,
	BUS_CONST_BYTE,
	BUS_COM_FAIL_ALL,
	BUS_COM_FAIL_ON_REG,
} bus_mode_t;

typedef struct {
	uint8_t regs[256];
	uint8_t expected_dev_addr;
	bus_mode_t mode;
	uint8_t const_byte;
	uint8_t fail_reg;
	uint32_t read_calls;
	uint32_t write_calls;
	uint32_t soft_resets;
} sim_bus_t;

static sim_bus_t g_sim;

static void sim_init_valid_device(uint8_t expected_dev_addr) {
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.expected_dev_addr = expected_dev_addr;
	g_sim.mode = BUS_NORMAL;
	g_sim.regs[BMI160_CHIP_ID_ADDR] = BMI160_CHIP_ID;
	g_sim.regs[BMI160_ERROR_REG_ADDR] = 0x00;
	g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] =
		(uint8_t)((BMI160_ACCEL_BW_NORMAL_AVG4 << 4) | BMI160_ACCEL_ODR_100HZ);
	g_sim.regs[BMI160_ACCEL_RANGE_ADDR] = BMI160_ACCEL_RANGE_2G;
	g_sim.regs[BMI160_GYRO_CONFIG_ADDR] =
		(uint8_t)((BMI160_GYRO_BW_NORMAL_MODE << 4) | BMI160_GYRO_ODR_100HZ);
	g_sim.regs[BMI160_GYRO_RANGE_ADDR] = BMI160_GYRO_RANGE_2000_DPS;
}

static uint8_t strip_spi_dir(uint8_t dev_addr, uint8_t reg) {
	return (dev_addr == 0) ? (uint8_t)(reg & 0x7F) : reg;
}

static bool sim_read_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, uint8_t *rx, size_t len) {
	(void)t;
	g_sim.read_calls++;
	if (dev_addr != g_sim.expected_dev_addr) {
		fprintf(stderr, "FAIL: unexpected dev_addr on read: got 0x%02x, expected 0x%02x\n",
			dev_addr, g_sim.expected_dev_addr);
		return false;
	}

	uint8_t addr = strip_spi_dir(dev_addr, reg);
	if (g_sim.mode == BUS_COM_FAIL_ALL) {
		return false;
	}
	if (g_sim.mode == BUS_COM_FAIL_ON_REG && addr == g_sim.fail_reg) {
		return false;
	}
	if (g_sim.mode == BUS_CONST_BYTE) {
		memset(rx, g_sim.const_byte, len);
		return true;
	}
	if ((size_t)addr + len > sizeof(g_sim.regs)) {
		return false;
	}
	memcpy(rx, &g_sim.regs[addr], len);
	return true;
}

static bool sim_write_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, const uint8_t *tx, size_t len) {
	(void)t;
	g_sim.write_calls++;
	if (dev_addr != g_sim.expected_dev_addr) {
		fprintf(stderr, "FAIL: unexpected dev_addr on write: got 0x%02x, expected 0x%02x\n",
			dev_addr, g_sim.expected_dev_addr);
		return false;
	}
	if (g_sim.mode == BUS_COM_FAIL_ALL || g_sim.mode == BUS_CONST_BYTE) {
		/* Empty SPI bus still clocks out bytes without a real slave present. */
		if (g_sim.mode == BUS_COM_FAIL_ALL) {
			return false;
		}
	}

	uint8_t addr = strip_spi_dir(dev_addr, reg);
	if (g_sim.mode == BUS_COM_FAIL_ON_REG && addr == g_sim.fail_reg) {
		return false;
	}
	if ((size_t)addr + len > sizeof(g_sim.regs)) {
		return false;
	}
	if (g_sim.mode == BUS_NORMAL) {
		memcpy(&g_sim.regs[addr], tx, len);
		if (addr == BMI160_COMMAND_REG_ADDR && len == 1 && tx[0] == BMI160_SOFT_RESET_CMD) {
			g_sim.soft_resets++;
		}
	}
	return true;
}

static uint16_t sim_max_sample_rate(transport_t *t) {
	(void)t;
	return 1000;
}

static const transport_interface_t sim_transport_iface = {
	.name = "sim-bus",
	.cpu_bound = false,
	.max_sample_rate = sim_max_sample_rate,
	.read_reg = sim_read_reg,
	.write_reg = sim_write_reg,
	.recover = NULL,
	.deinit = NULL,
};

static transport_t sim_transport = {
	.interface = &sim_transport_iface,
};

static void put_le16(uint8_t *dst, int16_t val) {
	uint16_t u = (uint16_t)val;
	dst[0] = (uint8_t)(u & 0xFF);
	dst[1] = (uint8_t)((u >> 8) & 0xFF);
}

static bool approx_eq(float actual, float expected) {
	float diff = actual - expected;
	return diff > -1e-6f && diff < 1e-6f;
}

static void test_empty_spi_bus_byte(uint8_t bus_byte, const char *label) {
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.expected_dev_addr = 0;
	g_sim.mode = BUS_CONST_BYTE;
	g_sim.const_byte = bus_byte;

	imu_device_t dev = bmi160_device(&sim_transport, BMI160_SPI_INTF);
	bool ok = dev.interface->configure(&dev, IMU_FILTER_LOW, false);
	if (ok) {
		fprintf(stderr, "FAIL [%s]: configure() unexpectedly succeeded on empty SPI bus\n", label);
		assert(!ok);
	}
	assert(g_sim.read_calls > 0);
	assert(g_sim.write_calls == 0);
}

static void test_com_fail_during_init(uint8_t intf, uint8_t expected_addr, bus_mode_t mode,
		uint8_t fail_reg, const char *label) {
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.expected_dev_addr = expected_addr;
	g_sim.mode = mode;
	g_sim.fail_reg = fail_reg;
	g_sim.regs[BMI160_CHIP_ID_ADDR] = BMI160_CHIP_ID;

	imu_device_t dev = bmi160_device(&sim_transport, intf);
	bool ok = dev.interface->configure(&dev, IMU_FILTER_HIGH, false);
	if (ok) {
		fprintf(stderr, "FAIL [%s]: configure() succeeded despite transport read failure\n", label);
		assert(!ok);
	}
	assert(g_sim.read_calls > 0);
	assert(g_sim.write_calls == 0);
}

static void test_valid_probe_configure_and_sample(uint8_t intf, uint8_t expected_addr,
		IMU_FILTER filter, uint8_t expected_acc_odr, uint8_t expected_gyr_conf,
		const char *label) {
	sim_init_valid_device(expected_addr);

	/* Populate gyro (0x0C..0x11) and accel (0x12..0x17) sample registers. */
	put_le16(&g_sim.regs[BMI160_GYRO_DATA_ADDR + 0], 16384);  /* +1000.0 dps */
	put_le16(&g_sim.regs[BMI160_GYRO_DATA_ADDR + 2], -8192);  /* -500.0 dps */
	put_le16(&g_sim.regs[BMI160_GYRO_DATA_ADDR + 4], 0);      /* 0.0 dps */
	put_le16(&g_sim.regs[BMI160_ACCEL_DATA_ADDR + 0], 2048);  /* +1.0 g */
	put_le16(&g_sim.regs[BMI160_ACCEL_DATA_ADDR + 2], -1024); /* -0.5 g */
	put_le16(&g_sim.regs[BMI160_ACCEL_DATA_ADDR + 4], 4096);  /* +2.0 g */

	imu_device_t dev = bmi160_device(&sim_transport, intf);
	bool ok = dev.interface->configure(&dev, filter, false);
	if (!ok) {
		fprintf(stderr, "FAIL [%s]: configure() returned false for valid BMI160\n", label);
		assert(ok);
	}

	assert(g_sim.soft_resets == 1);
	assert((g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] & BMI160_ACCEL_ODR_MASK) == expected_acc_odr);
	assert(g_sim.regs[BMI160_ACCEL_RANGE_ADDR] == BMI160_ACCEL_RANGE_16G);
	assert(g_sim.regs[BMI160_GYRO_CONFIG_ADDR] == expected_gyr_conf);
	assert(g_sim.regs[BMI160_GYRO_RANGE_ADDR] == BMI160_GYRO_RANGE_2000_DPS);

	float accel[3] = {0};
	float gyro[3] = {0};
	float mag[3] = {1.0f, 1.0f, 1.0f};
	assert(dev.interface->read_sample(&dev, accel, gyro, mag));

	assert(approx_eq(accel[0], 1.0f));
	assert(approx_eq(accel[1], -0.5f));
	assert(approx_eq(accel[2], 2.0f));
	assert(approx_eq(gyro[0], 1000.0f));
	assert(approx_eq(gyro[1], -500.0f));
	assert(approx_eq(gyro[2], 0.0f));
	assert(approx_eq(mag[0], 0.0f));
	assert(approx_eq(mag[1], 0.0f));
	assert(approx_eq(mag[2], 0.0f));
}

static void test_err_reg_failure_after_valid_init(void) {
	sim_init_valid_device(0);
	/* Bit [3:1] == 1 -> BMI160_E_ACCEL_ODR_BW_INVALID */
	g_sim.regs[BMI160_ERROR_REG_ADDR] = (1u << 1);

	imu_device_t dev = bmi160_device(&sim_transport, BMI160_SPI_INTF);
	assert(!dev.interface->configure(&dev, IMU_FILTER_LOW, false));
	assert(g_sim.soft_resets == 1);
}

int main(void) {
	test_empty_spi_bus_byte(0x00, "SPI empty bus 0x00");
	test_empty_spi_bus_byte(0xFF, "SPI empty bus 0xFF");

	test_com_fail_during_init(BMI160_SPI_INTF, 0, BUS_COM_FAIL_ALL, 0,
		"SPI COM fail all reads");
	test_com_fail_during_init(BMI160_SPI_INTF, 0, BUS_COM_FAIL_ON_REG, BMI160_CHIP_ID_ADDR,
		"SPI COM fail on CHIP_ID");
	test_com_fail_during_init(BMI160_I2C_INTF, BMI160_I2C_ADDR, BUS_COM_FAIL_ALL, 0,
		"I2C COM fail all reads");

	test_valid_probe_configure_and_sample(BMI160_SPI_INTF, 0, IMU_FILTER_MEDIUM,
		BMI160_ACCEL_ODR_1600HZ,
		(uint8_t)((BMI160_GYRO_BW_OSR2_MODE << 4) | BMI160_GYRO_ODR_3200HZ),
		"SPI valid BMI160");

	test_valid_probe_configure_and_sample(BMI160_I2C_INTF, BMI160_I2C_ADDR, IMU_FILTER_HIGH,
		BMI160_ACCEL_ODR_1600HZ,
		(uint8_t)((BMI160_GYRO_BW_OSR4_MODE << 4) | BMI160_GYRO_ODR_3200HZ),
		"I2C valid BMI160");

	test_err_reg_failure_after_valid_init();

	printf("All BMI160 probe regression tests passed!\n");
	return 0;
}
