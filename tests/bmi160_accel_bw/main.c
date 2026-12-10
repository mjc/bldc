#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bmi160_wrapper.h"

typedef struct {
	uint8_t regs[256];
	uint8_t expected_dev_addr;
	uint32_t acc_conf_writes;
	uint32_t soft_resets;
} sim_bmi160_t;

static sim_bmi160_t g_sim;

static void sim_reset_regs(sim_bmi160_t *sim) {
	memset(sim->regs, 0, sizeof(sim->regs));
	sim->regs[BMI160_CHIP_ID_ADDR] = BMI160_CHIP_ID;
	sim->regs[BMI160_ERROR_REG_ADDR] = 0x00;
	/* Datasheet reset values: Normal filter (0x20) + 100 Hz ODR (0x08). */
	sim->regs[BMI160_ACCEL_CONFIG_ADDR] =
		(uint8_t)((BMI160_ACCEL_BW_NORMAL_AVG4 << 4) | BMI160_ACCEL_ODR_100HZ);
	sim->regs[BMI160_ACCEL_RANGE_ADDR] = BMI160_ACCEL_RANGE_2G;
	sim->regs[BMI160_GYRO_CONFIG_ADDR] =
		(uint8_t)((BMI160_GYRO_BW_NORMAL_MODE << 4) | BMI160_GYRO_ODR_100HZ);
	sim->regs[BMI160_GYRO_RANGE_ADDR] = BMI160_GYRO_RANGE_2000_DPS;
}

static bool sim_read_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, uint8_t *rx, size_t len) {
	(void)t;
	if (dev_addr != g_sim.expected_dev_addr) {
		fprintf(stderr, "FAIL: unexpected dev_addr on read: got 0x%02x, expected 0x%02x\n",
			dev_addr, g_sim.expected_dev_addr);
		return false;
	}
	/* Bosch's BMI160 driver sets bit 7 (BMI160_SPI_RD_MASK) on SPI register reads. */
	if (dev_addr == 0) {
		reg &= 0x7F;
	}
	if ((size_t)reg + len > sizeof(g_sim.regs)) {
		return false;
	}
	memcpy(rx, &g_sim.regs[reg], len);
	return true;
}

static bool sim_write_reg(transport_t *t, uint8_t dev_addr, uint8_t reg, const uint8_t *tx, size_t len) {
	(void)t;
	if (dev_addr != g_sim.expected_dev_addr) {
		fprintf(stderr, "FAIL: unexpected dev_addr on write: got 0x%02x, expected 0x%02x\n",
			dev_addr, g_sim.expected_dev_addr);
		return false;
	}
	if ((size_t)reg + len > sizeof(g_sim.regs)) {
		return false;
	}
	for (size_t i = 0; i < len; i++) {
		uint8_t addr = (uint8_t)(reg + i);
		uint8_t val = tx[i];
		if (addr == BMI160_COMMAND_REG_ADDR && val == BMI160_SOFT_RESET_CMD) {
			g_sim.soft_resets++;
			sim_reset_regs(&g_sim);
			continue;
		}
		g_sim.regs[addr] = val;
		if (addr == BMI160_ACCEL_CONFIG_ADDR) {
			g_sim.acc_conf_writes++;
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
};

static transport_t sim_transport = {
	.interface = &sim_transport_iface,
};

static void check_wrapper_filter(uint8_t intf, uint8_t expected_addr, IMU_FILTER filter,
		uint8_t expected_acc_conf, uint8_t expected_gyr_conf, const char *label) {
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.expected_dev_addr = expected_addr;
	sim_reset_regs(&g_sim);

	imu_device_t dev = bmi160_device(&sim_transport, intf);
	bool ok = dev.interface->configure(&dev, filter, false);
	if (!ok) {
		fprintf(stderr, "FAIL [%s]: configure() returned false\n", label);
		assert(ok);
	}
	if (g_sim.soft_resets != 1) {
		fprintf(stderr, "FAIL [%s]: expected 1 soft reset, got %u\n", label, g_sim.soft_resets);
		assert(g_sim.soft_resets == 1);
	}

	uint8_t acc_conf = g_sim.regs[BMI160_ACCEL_CONFIG_ADDR];
	uint8_t gyr_conf = g_sim.regs[BMI160_GYRO_CONFIG_ADDR];
	if (acc_conf != expected_acc_conf) {
		fprintf(stderr, "FAIL [%s]: ACC_CONF=0x%02x (bwp=0x%x, odr=0x%x), expected 0x%02x\n",
			label, acc_conf, (acc_conf & BMI160_ACCEL_BW_MASK) >> 4,
			acc_conf & BMI160_ACCEL_ODR_MASK, expected_acc_conf);
		assert(acc_conf == expected_acc_conf);
	}
	if (gyr_conf != expected_gyr_conf) {
		fprintf(stderr, "FAIL [%s]: GYR_CONF=0x%02x, expected 0x%02x\n",
			label, gyr_conf, expected_gyr_conf);
		assert(gyr_conf == expected_gyr_conf);
	}
}

static int8_t direct_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
	return sim_read_reg(&sim_transport, dev_addr, reg_addr, data, len) ? BMI160_OK : BMI160_E_COM_FAIL;
}

static int8_t direct_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
	return sim_write_reg(&sim_transport, dev_addr, reg_addr, data, len) ? BMI160_OK : BMI160_E_COM_FAIL;
}

static void direct_delay(uint32_t ms) {
	(void)ms;
}

static void check_runtime_transitions_and_bit_preservation(void) {
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.expected_dev_addr = BMI160_I2C_ADDR;
	sim_reset_regs(&g_sim);

	struct bmi160_dev dev;
	memset(&dev, 0, sizeof(dev));
	dev.id = BMI160_I2C_ADDR;
	dev.interface = BMI160_I2C_INTF;
	dev.read = direct_read;
	dev.write = direct_write;
	dev.delay_ms = direct_delay;

	assert(bmi160_init(&dev) == BMI160_OK);

	dev.accel_cfg.range = BMI160_ACCEL_RANGE_16G;
	dev.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;
	dev.accel_cfg.odr = BMI160_ACCEL_ODR_1600HZ;
	dev.gyro_cfg.range = BMI160_GYRO_RANGE_2000_DPS;
	dev.gyro_cfg.power = BMI160_GYRO_NORMAL_MODE;
	dev.gyro_cfg.odr = BMI160_GYRO_ODR_3200HZ;
	dev.gyro_cfg.bw = BMI160_GYRO_BW_NORMAL_MODE;

	/* Transition Normal -> OSR2 -> OSR4 -> Normal without soft reset. */
	dev.accel_cfg.bw = BMI160_ACCEL_BW_OSR2_AVG2;
	assert(bmi160_set_sens_conf(&dev) == BMI160_OK);
	assert(g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] == 0x1C);

	dev.accel_cfg.bw = BMI160_ACCEL_BW_OSR4_AVG1;
	assert(bmi160_set_sens_conf(&dev) == BMI160_OK);
	assert(g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] == 0x0C);

	dev.accel_cfg.bw = BMI160_ACCEL_BW_NORMAL_AVG4;
	assert(bmi160_set_sens_conf(&dev) == BMI160_OK);
	assert(g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] == 0x2C);

	/* Ensure process_accel_bw preserves bit 7 (acc_us) and bits [3:0] (acc_odr). */
	g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] |= BMI160_ACCEL_UNDERSAMPLING_MASK;
	dev.accel_cfg.bw = BMI160_ACCEL_BW_OSR2_AVG2;
	assert(bmi160_set_sens_conf(&dev) == BMI160_OK);
	assert(g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] == (BMI160_ACCEL_UNDERSAMPLING_MASK | 0x1C));

	/* Out-of-range bandwidth must be rejected without modifying ACC_CONF. */
	uint8_t prev_acc_conf = g_sim.regs[BMI160_ACCEL_CONFIG_ADDR];
	dev.accel_cfg.bw = BMI160_ACCEL_BW_MAX + 1;
	assert(bmi160_set_sens_conf(&dev) == BMI160_E_OUT_OF_RANGE);
	assert(g_sim.regs[BMI160_ACCEL_CONFIG_ADDR] == prev_acc_conf);
}

int main(void) {
	check_wrapper_filter(BMI160_I2C_INTF, BMI160_I2C_ADDR, IMU_FILTER_LOW,
		(uint8_t)((BMI160_ACCEL_BW_NORMAL_AVG4 << 4) | BMI160_ACCEL_ODR_1600HZ),
		(uint8_t)((BMI160_GYRO_BW_NORMAL_MODE << 4) | BMI160_GYRO_ODR_3200HZ),
		"I2C IMU_FILTER_LOW");

	check_wrapper_filter(BMI160_I2C_INTF, BMI160_I2C_ADDR, IMU_FILTER_MEDIUM,
		(uint8_t)((BMI160_ACCEL_BW_OSR2_AVG2 << 4) | BMI160_ACCEL_ODR_1600HZ),
		(uint8_t)((BMI160_GYRO_BW_OSR2_MODE << 4) | BMI160_GYRO_ODR_3200HZ),
		"I2C IMU_FILTER_MEDIUM");

	check_wrapper_filter(BMI160_I2C_INTF, BMI160_I2C_ADDR, IMU_FILTER_HIGH,
		(uint8_t)((BMI160_ACCEL_BW_OSR4_AVG1 << 4) | BMI160_ACCEL_ODR_1600HZ),
		(uint8_t)((BMI160_GYRO_BW_OSR4_MODE << 4) | BMI160_GYRO_ODR_3200HZ),
		"I2C IMU_FILTER_HIGH");

	check_wrapper_filter(BMI160_SPI_INTF, 0, IMU_FILTER_MEDIUM,
		(uint8_t)((BMI160_ACCEL_BW_OSR2_AVG2 << 4) | BMI160_ACCEL_ODR_1600HZ),
		(uint8_t)((BMI160_GYRO_BW_OSR2_MODE << 4) | BMI160_GYRO_ODR_3200HZ),
		"SPI IMU_FILTER_MEDIUM");

	check_runtime_transitions_and_bit_preservation();

	printf("All BMI160 accel_bw regression tests passed!\n");
	return 0;
}
