#include "hal.h"
#include "icm20948.h"
#include "mpu9150.h"
#include "transport_i2c_bb.h"
#include "transport_spi_bb.h"
#include "transport_spi_hw.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

SPIDriver SPID1;
SPIDriver SPID3;

static stm32_gpio_t gpio_a = { 1 };
static stm32_gpio_t gpio_c = { 3 };

typedef enum {
	SIM_NONE = 0,
	SIM_EMPTY_00,
	SIM_EMPTY_FF,
	SIM_ICM20948,
	SIM_MPU9250,
	SIM_MPU9255,
} sim_device_t;

typedef struct {
	sim_device_t dev;
	uint8_t i2c_addr;
	bool enforce_spi_i2c_if_dis;
	bool enforce_mpu_cfg_clock;
	bool fail_next_write;
	uint32_t fail_write_countdown;

	// Device state
	uint8_t bank;
	bool i2c_if_disabled;
	uint8_t user_ctrl;
	uint8_t pwr_mgmt_1;
	uint8_t accel_cfg;
	uint8_t gyro_cfg;
	uint8_t dlpf_cfg;
	uint8_t int_pin_cfg;
	int16_t sample_seq;

	// Telemetry / violation counters
	uint32_t max_hz_seen;
	uint32_t min_hz_seen;
	uint32_t user_ctrl_i2c_if_dis_writes;
	uint32_t int_pin_cfg_bypass_writes;
	uint32_t main_die_03_0a_accesses;
	uint32_t mag_i2c_reads;
	uint32_t mag_i2c_writes;
	uint32_t spi_err_injections;
	uint32_t sample_reads;
	uint32_t last_sample_hz;
} sim_state_t;

static sim_state_t g_sim;

static uint32_t spi_clk_hz(const SPIDriver *spip) {
	assert(spip && spip->config);
	uint32_t pclk = (spip == &SPID1) ? STM32_PCLK2 : STM32_PCLK1;
	uint8_t br = (uint8_t)((spip->config->cr1 >> 3) & 0x7U);
	return pclk >> (br + 1);
}

static uint8_t spi_br_of(const SPIDriver *spip) {
	return (uint8_t)((spip->config->cr1 >> 3) & 0x7U);
}

static void reset_sim(sim_device_t dev, uint8_t i2c_addr) {
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.dev = dev;
	g_sim.i2c_addr = i2c_addr;
	g_sim.min_hz_seen = UINT32_MAX;
	memset(&SPID1, 0, sizeof(SPID1));
	memset(&SPID3, 0, sizeof(SPID3));
}

static void record_spi_hz(const SPIDriver *spip) {
	uint32_t hz = spi_clk_hz(spip);
	if (hz > g_sim.max_hz_seen) {
		g_sim.max_hz_seen = hz;
	}
	if (hz < g_sim.min_hz_seen) {
		g_sim.min_hz_seen = hz;
	}
}

static void sim_spi_write_reg(uint8_t reg, uint8_t val, uint32_t hz) {
	if (g_sim.dev == SIM_ICM20948) {
		if (reg == ICM20948_BANK_SEL) {
			g_sim.bank = (val >> 4) & 0x3U;
			return;
		}
		if (g_sim.bank == 0) {
			if (reg == ICM20948_USER_CTRL) {
				g_sim.user_ctrl = val;
				if (val & ICM20948_USER_CTRL_I2C_IF_DIS) {
					g_sim.i2c_if_disabled = true;
					g_sim.user_ctrl_i2c_if_dis_writes++;
				}
				return;
			}
			if (g_sim.enforce_spi_i2c_if_dis) {
				assert(g_sim.i2c_if_disabled && "ICM20948 SPI write before I2C_IF_DIS");
			}
			if (reg == ICM20948_PWR_MGMT_1) {
				g_sim.pwr_mgmt_1 = val;
			}
		} else if (g_sim.bank == 2) {
			if (g_sim.enforce_spi_i2c_if_dis) {
				assert(g_sim.i2c_if_disabled && "ICM20948 SPI Bank2 write before I2C_IF_DIS");
			}
			if (reg == ICM20948_ACCEL_CONFIG) {
				g_sim.accel_cfg = val;
			} else if (reg == ICM20948_GYRO_CONFIG_1) {
				g_sim.gyro_cfg = val;
			}
		}
		return;
	}

	if (g_sim.dev == SIM_MPU9250 || g_sim.dev == SIM_MPU9255) {
		if (reg >= 0x03 && reg <= 0x0A) {
			g_sim.main_die_03_0a_accesses++;
		}
		if (g_sim.enforce_mpu_cfg_clock && hz != 0) {
			assert(hz <= 1000000U && "MPU9250 SPI config write exceeded 1 MHz");
		}
		if (reg == MPU9150_USER_CTRL) {
			g_sim.user_ctrl = val;
			if (val & (1U << MPU9150_USERCTRL_I2C_IF_DIS_BIT)) {
				g_sim.i2c_if_disabled = true;
				g_sim.user_ctrl_i2c_if_dis_writes++;
			}
			return;
		}
		if (g_sim.enforce_spi_i2c_if_dis) {
			assert(g_sim.i2c_if_disabled && "MPU9250 SPI write before I2C_IF_DIS");
		}
		if (reg == MPU9150_PWR_MGMT_1) {
			g_sim.pwr_mgmt_1 = val;
		} else if (reg == MPU9150_ACCEL_CONFIG) {
			g_sim.accel_cfg = val;
		} else if (reg == MPU9150_GYRO_CONFIG) {
			g_sim.gyro_cfg = val;
		} else if (reg == MPU9150_CONFIG) {
			g_sim.dlpf_cfg = val;
		} else if (reg == MPU9150_INT_PIN_CFG) {
			g_sim.int_pin_cfg = val;
			if (val & 0x02U) {
				g_sim.int_pin_cfg_bypass_writes++;
			}
		}
	}
}

static uint8_t sim_spi_read_byte(uint8_t reg, size_t offset, uint32_t hz) {
	if (g_sim.dev == SIM_EMPTY_00) {
		return 0x00;
	}
	if (g_sim.dev == SIM_EMPTY_FF) {
		return 0xFF;
	}

	if (g_sim.dev == SIM_ICM20948) {
		if (g_sim.enforce_spi_i2c_if_dis) {
			assert(g_sim.i2c_if_disabled && "ICM20948 SPI read before I2C_IF_DIS");
		}
		if (g_sim.bank == 0 && reg == ICM20948_WHO_AM_I && offset == 0) {
			return ICM20948_WHO_AM_I_VAL;
		}
		if (g_sim.bank == 0 && reg == ICM20948_ACCEL_XOUT_H && offset < 12) {
			if (offset == 0) {
				g_sim.sample_seq++;
				g_sim.sample_reads++;
				g_sim.last_sample_hz = hz;
			}
			return (uint8_t)((g_sim.sample_seq + (int16_t)offset) & 0xFF);
		}
		return 0x00;
	}

	if (g_sim.dev == SIM_MPU9250 || g_sim.dev == SIM_MPU9255) {
		if (reg >= 0x03 && reg <= 0x0A) {
			g_sim.main_die_03_0a_accesses++;
		}
		if (g_sim.enforce_spi_i2c_if_dis) {
			assert(g_sim.i2c_if_disabled && "MPU9250 SPI read before I2C_IF_DIS");
		}
		if (reg == MPU9150_WHO_AM_I && offset == 0) {
			if (g_sim.enforce_mpu_cfg_clock && hz != 0) {
				assert(hz <= 1000000U && "MPU9250 WHO_AM_I read exceeded 1 MHz");
			}
			return (g_sim.dev == SIM_MPU9255) ? 0x73 : 0x71;
		}
		if (reg == MPU9150_ACCEL_XOUT_H && offset < 14) {
			if (offset == 0) {
				g_sim.sample_seq++;
				g_sim.sample_reads++;
				g_sim.last_sample_hz = hz;
			}
			return (uint8_t)((g_sim.sample_seq * 3 + (int16_t)offset) & 0xFF);
		}
		return 0x00;
	}

	return 0x00;
}

// ChibiOS HAL stubs
void palSetPadMode(stm32_gpio_t *port, uint8_t pad, uint32_t mode) {
	(void)port;
	(void)pad;
	(void)mode;
}

void spiAcquireBus(SPIDriver *spip) {
	assert(!spip->bus_acquired);
	spip->bus_acquired = true;
}

void spiReleaseBus(SPIDriver *spip) {
	assert(spip->bus_acquired);
	spip->bus_acquired = false;
}

void spiStart(SPIDriver *spip, const SPIConfig *config) {
	assert(config != NULL);
	assert((config->cr1 & (SPI_CR1_CPOL | SPI_CR1_CPHA)) == (SPI_CR1_CPOL | SPI_CR1_CPHA));
	spip->config = config;
	spip->started = true;
	spip->start_count++;
}

void spiStop(SPIDriver *spip) {
	spip->started = false;
}

void spiSelect(SPIDriver *spip) {
	assert(spip->bus_acquired && spip->started && !spip->selected);
	spip->selected = true;
}

void spiUnselect(SPIDriver *spip) {
	assert(spip->selected);
	spip->selected = false;
}

void spiExchange(SPIDriver *spip, size_t n, const void *txbuf, void *rxbuf) {
	assert(spip->bus_acquired && spip->started && spip->selected && n >= 1);
	record_spi_hz(spip);
	const uint8_t *tx = txbuf;
	uint8_t *rx = rxbuf;
	uint8_t addr = tx[0];
	assert((addr & 0x80U) != 0);
	uint8_t reg = addr & 0x7FU;
	uint32_t hz = spi_clk_hz(spip);
	rx[0] = 0xFF;
	for (size_t i = 1; i < n; i++) {
		rx[i] = sim_spi_read_byte(reg, i - 1, hz);
	}
}

void spiSend(SPIDriver *spip, size_t n, const void *txbuf) {
	assert(spip->bus_acquired && spip->started && spip->selected && n >= 1);
	record_spi_hz(spip);
	if (g_sim.fail_next_write) {
		if (g_sim.fail_write_countdown == 0) {
			g_sim.fail_next_write = false;
			g_sim.spi_err_injections++;
			if (spip->err_cb) {
				spip->err_cb(spip);
			}
			return;
		}
		g_sim.fail_write_countdown--;
	}
	const uint8_t *tx = txbuf;
	uint8_t addr = tx[0];
	assert((addr & 0x80U) == 0);
	uint8_t reg = addr & 0x7FU;
	uint32_t hz = spi_clk_hz(spip);
	for (size_t i = 1; i < n; i++) {
		sim_spi_write_reg((uint8_t)(reg + i - 1), tx[i], hz);
	}
}

// Bit-bang SPI stubs
static struct {
	bool active;
	bool has_cmd;
	bool is_read;
	uint8_t reg;
	size_t byte_idx;
} g_bb_spi;

void spi_bb_init(spi_bb_state *s) { (void)s; }
void spi_bb_delay(void) {}
void spi_bb_delay_short(void) {}

void spi_bb_begin(spi_bb_state *s) {
	(void)s;
	memset(&g_bb_spi, 0, sizeof(g_bb_spi));
	g_bb_spi.active = true;
}

void spi_bb_end(spi_bb_state *s) {
	(void)s;
	g_bb_spi.active = false;
}

uint8_t spi_bb_exchange_8_mode_3(spi_bb_state *s, uint8_t x) {
	(void)s;
	assert(g_bb_spi.active);
	if (!g_bb_spi.has_cmd) {
		g_bb_spi.has_cmd = true;
		g_bb_spi.is_read = (x & 0x80U) != 0;
		g_bb_spi.reg = x & 0x7FU;
		g_bb_spi.byte_idx = 0;
		return 0xFF;
	}
	if (g_bb_spi.is_read) {
		return sim_spi_read_byte(g_bb_spi.reg, g_bb_spi.byte_idx++, 0);
	}
	sim_spi_write_reg((uint8_t)(g_bb_spi.reg + g_bb_spi.byte_idx++), x, 0);
	return 0x00;
}

// Bit-bang I2C stubs
void i2c_bb_init(i2c_bb_state *s) { (void)s; }
void i2c_bb_restore_bus(i2c_bb_state *s) { (void)s; }

bool i2c_bb_tx_rx(i2c_bb_state *s, uint16_t addr, uint8_t *txbuf, size_t txbytes, uint8_t *rxbuf, size_t rxbytes) {
	(void)s;
	if (g_sim.dev == SIM_EMPTY_00 || g_sim.dev == SIM_EMPTY_FF) {
		return false;
	}
	if ((g_sim.dev == SIM_MPU9250 || g_sim.dev == SIM_MPU9255) && addr == 0x0C) {
		if (!g_sim.int_pin_cfg_bypass_writes) {
			return false;
		}
		assert(txbytes >= 1);
		uint8_t reg = txbuf[0];
		if (rxbytes > 0) {
			g_sim.mag_i2c_reads++;
			for (size_t i = 0; i < rxbytes; i++) {
				rxbuf[i] = (uint8_t)(0x10 + i);
			}
		} else if (txbytes > 1) {
			g_sim.mag_i2c_writes++;
			assert(reg == MPU9150_CNTL && txbuf[1] == 0x01);
		}
		return true;
	}

	if (addr != g_sim.i2c_addr) {
		return false;
	}
	assert(txbytes >= 1);
	uint8_t reg = txbuf[0];
	if (rxbytes > 0) {
		for (size_t i = 0; i < rxbytes; i++) {
			rxbuf[i] = sim_spi_read_byte(reg, i, 0);
		}
	} else {
		for (size_t i = 1; i < txbytes; i++) {
			sim_spi_write_reg((uint8_t)(reg + i - 1), txbuf[i], 0);
		}
	}
	return true;
}

// ---- Tests ----

static void test_spi_hw_prescalers(void) {
	transport_t t;
	memset(&t, 0, sizeof(t));
	reset_sim(SIM_NONE, 0);

	// SPID1 (PCLK2 = 84 MHz) at 10.5 MHz
	transport_spi_hw_init(&t, &SPID1, 5, &gpio_a, 4, &gpio_a, 5, &gpio_a, 7, &gpio_a, 6, 10500000);
	assert(transport_is_spi(&t) == true);
	assert(spi_br_of(&SPID1) == 2); // /8 = 10.5 MHz
	assert(spi_clk_hz(&SPID1) == 10500000U);

	transport_cap_speed(&t, 7000000);
	assert(spi_br_of(&SPID1) == 3); // /16 = 5.25 MHz
	assert(spi_clk_hz(&SPID1) == 5250000U);

	transport_cap_speed(&t, 1000000);
	assert(spi_br_of(&SPID1) == 6); // /128 = 656.25 kHz
	assert(spi_clk_hz(&SPID1) == 656250U);

	transport_cap_speed(&t, 0);
	assert(spi_br_of(&SPID1) == 2); // restored 10.5 MHz
	assert(spi_clk_hz(&SPID1) == 10500000U);

	transport_cap_speed(&t, 20000000);
	assert(spi_br_of(&SPID1) == 2); // clamped to max_bus_hz = 10.5 MHz

	transport_deinit(&t);

	// SPID3 (PCLK1 = 42 MHz) with bus_hz = 0 (default 10.5 MHz)
	memset(&t, 0, sizeof(t));
	reset_sim(SIM_NONE, 0);
	transport_spi_hw_init(&t, &SPID3, 6, &gpio_a, 7, &gpio_c, 10, &gpio_c, 12, &gpio_c, 11, 0);
	assert(spi_br_of(&SPID3) == 1); // /4 = 10.5 MHz
	assert(spi_clk_hz(&SPID3) == 10500000U);

	transport_cap_speed(&t, 7000000);
	assert(spi_br_of(&SPID3) == 2); // /8 = 5.25 MHz
	assert(spi_clk_hz(&SPID3) == 5250000U);

	transport_cap_speed(&t, 1000000);
	assert(spi_br_of(&SPID3) == 5); // /64 = 656.25 kHz
	assert(spi_clk_hz(&SPID3) == 656250U);

	transport_cap_speed(&t, 0);
	assert(spi_br_of(&SPID3) == 1); // restored 10.5 MHz
	transport_deinit(&t);

	// Board-configured lower max_bus_hz (4 MHz on SPID1 -> /32 = 2.625 MHz) must not be exceeded
	memset(&t, 0, sizeof(t));
	reset_sim(SIM_NONE, 0);
	transport_spi_hw_init(&t, &SPID1, 5, &gpio_a, 4, &gpio_a, 5, &gpio_a, 7, &gpio_a, 6, 4000000);
	assert(spi_clk_hz(&SPID1) == 2625000U);
	transport_cap_speed(&t, 7000000);
	assert(spi_clk_hz(&SPID1) == 2625000U);
	transport_cap_speed(&t, 0);
	assert(spi_clk_hz(&SPID1) == 2625000U);
	transport_deinit(&t);

	// Check transport_is_spi across spi-bb and i2c-bb
	transport_t t_bb;
	memset(&t_bb, 0, sizeof(t_bb));
	transport_spi_bb_init(&t_bb, &gpio_a, 0, &gpio_a, 1, &gpio_a, 2, &gpio_a, 3);
	assert(transport_is_spi(&t_bb) == true);
	transport_cap_speed(&t_bb, 1000000); // safe no-op

	transport_t t_i2c;
	memset(&t_i2c, 0, sizeof(t_i2c));
	transport_i2c_bb_init(&t_i2c, &gpio_a, 0, &gpio_a, 1, 400000);
	assert(transport_is_spi(&t_i2c) == false);
	transport_cap_speed(&t_i2c, 1000000); // safe no-op
}

static void test_icm20948_spi_hw(SPIDriver *spid) {
	transport_t t;
	memset(&t, 0, sizeof(t));
	reset_sim(SIM_ICM20948, 0);
	g_sim.enforce_spi_i2c_if_dis = true;
	g_sim.bank = 2; // Simulate warm MCU reboot leaving IMU on Bank 2

	transport_spi_hw_init(&t, spid, 6, &gpio_a, 7, &gpio_c, 10, &gpio_c, 12, &gpio_c, 11, 10500000);
	imu_device_t dev = icm20948_device(&t);

	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == true);
	assert(dev.dev_addr == 0);
	assert(g_sim.user_ctrl_i2c_if_dis_writes >= 2); // probe + reset_init_icm
	assert(g_sim.max_hz_seen <= 7000000U);
	assert(spi_clk_hz(spid) == 5250000U);
	assert(g_sim.bank == 0);
	assert(g_sim.pwr_mgmt_1 == 1);
	assert(g_sim.accel_cfg == 0b00000110);
	assert(g_sim.gyro_cfg == 0b00000110);

	float accel[3], gyro[3], mag[3];
	assert(dev.interface->read_sample(&dev, accel, gyro, mag) == true);
	assert(g_sim.last_sample_hz == 5250000U);
	assert(mag[0] == 0.0f && mag[1] == 0.0f && mag[2] == 0.0f);

	// Verify on_read_fail re-writes I2C_IF_DIS and stays <= 7 MHz
	uint32_t before = g_sim.user_ctrl_i2c_if_dis_writes;
	g_sim.i2c_if_disabled = false;
	dev.interface->on_read_fail(&dev);
	assert(g_sim.user_ctrl_i2c_if_dis_writes == before + 1);
	assert(g_sim.i2c_if_disabled == true);
	assert(g_sim.max_hz_seen <= 7000000U);

	// Verify reset_init_icm write error propagates out of configure()
	reset_sim(SIM_ICM20948, 0);
	g_sim.enforce_spi_i2c_if_dis = true;
	g_sim.fail_next_write = true;
	g_sim.fail_write_countdown = 3; // Fail PWR_MGMT_1 inside reset_init_icm() after probe succeeds
	transport_spi_hw_init(&t, spid, 6, &gpio_a, 7, &gpio_c, 10, &gpio_c, 12, &gpio_c, 11, 10500000);
	dev = icm20948_device(&t);
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == false);
	assert(g_sim.spi_err_injections == 1);
	assert(spi_clk_hz(spid) == 10500000U); // restored on failure

	// Empty SPI bus (0x00 and 0xFF) must fail configure()
	sim_device_t empties[] = { SIM_EMPTY_00, SIM_EMPTY_FF };
	for (size_t i = 0; i < 2; i++) {
		reset_sim(empties[i], 0);
		transport_spi_hw_init(&t, spid, 6, &gpio_a, 7, &gpio_c, 10, &gpio_c, 12, &gpio_c, 11, 10500000);
		dev = icm20948_device(&t);
		assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == false);
		assert(g_sim.max_hz_seen <= 7000000U);
		assert(spi_clk_hz(spid) == 10500000U);
	}
}

static void test_icm20948_spi_bb_and_i2c(void) {
	// BB SPI
	transport_t t_bb;
	memset(&t_bb, 0, sizeof(t_bb));
	reset_sim(SIM_ICM20948, 0);
	g_sim.enforce_spi_i2c_if_dis = true;
	transport_spi_bb_init(&t_bb, &gpio_a, 0, &gpio_a, 1, &gpio_a, 2, &gpio_a, 3);
	imu_device_t dev = icm20948_device(&t_bb);
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == true);
	assert(g_sim.i2c_if_disabled == true);

	reset_sim(SIM_EMPTY_FF, 0);
	transport_spi_bb_init(&t_bb, &gpio_a, 0, &gpio_a, 1, &gpio_a, 2, &gpio_a, 3);
	dev = icm20948_device(&t_bb);
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == false);

	// I2C primary 0x68
	transport_t t_i2c;
	memset(&t_i2c, 0, sizeof(t_i2c));
	reset_sim(SIM_ICM20948, 0x68);
	transport_i2c_bb_init(&t_i2c, &gpio_a, 0, &gpio_a, 1, 400000);
	dev = icm20948_device(&t_i2c);
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == true);
	assert(dev.dev_addr == 0x68);
	assert(g_sim.user_ctrl_i2c_if_dis_writes == 0);

	// I2C AD0=1 fallback 0x69 (starting on Bank 2 to cover warm reboot)
	reset_sim(SIM_ICM20948, 0x69);
	g_sim.bank = 2;
	transport_i2c_bb_init(&t_i2c, &gpio_a, 0, &gpio_a, 1, 400000);
	dev = icm20948_device(&t_i2c);
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == true);
	assert(dev.dev_addr == 0x69);
	assert(g_sim.user_ctrl_i2c_if_dis_writes == 0);

	// Preserve discovered 0x69 address across on_read_fail()
	dev.interface->on_read_fail(&dev);
	assert(dev.dev_addr == 0x69);

	// Absent on both 0x68 and 0x69
	reset_sim(SIM_EMPTY_FF, 0);
	transport_i2c_bb_init(&t_i2c, &gpio_a, 0, &gpio_a, 1, 400000);
	dev = icm20948_device(&t_i2c);
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, false) == false);
}

static void test_mpu9250_spi_hw(SPIDriver *spid, sim_device_t chip, const char *expected_variant) {
	transport_t t;
	memset(&t, 0, sizeof(t));
	reset_sim(chip, 0);
	g_sim.enforce_spi_i2c_if_dis = true;
	g_sim.enforce_mpu_cfg_clock = true;

	transport_spi_hw_init(&t, spid, 6, &gpio_a, 7, &gpio_c, 10, &gpio_c, 12, &gpio_c, 11, 10500000);
	imu_device_t dev = mpu9150_device(&t);

	// Pass use_mag = true: SPI must disable bypass mag and never touch INT_PIN_CFG or 0x03..0x0A
	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, true) == true);
	assert(dev.dev_addr == 0);
	assert(dev.variant != NULL && strcmp(dev.variant, expected_variant) == 0);
	assert(g_sim.i2c_if_disabled == true);
	assert(g_sim.user_ctrl_i2c_if_dis_writes == 1);
	assert(g_sim.min_hz_seen <= 1000000U);
	assert(g_sim.int_pin_cfg_bypass_writes == 0);
	assert(g_sim.main_die_03_0a_accesses == 0);

	// After configure(), bus clock must be restored to 10.5 MHz for sample reads
	assert(spi_clk_hz(spid) == 10500000U);

	// Read 15 samples (crossing MAG_DIV = 10) and verify no mag/main-die accesses and 10.5 MHz burst speed
	float accel[3], gyro[3], mag[3];
	for (int i = 0; i < 15; i++) {
		mag[0] = mag[1] = mag[2] = 99.0f;
		assert(dev.interface->read_sample(&dev, accel, gyro, mag) == true);
		assert(g_sim.last_sample_hz == 10500000U);
		assert(mag[0] == 0.0f && mag[1] == 0.0f && mag[2] == 0.0f);
	}
	assert(g_sim.sample_reads == 15);
	assert(g_sim.main_die_03_0a_accesses == 0);
	assert(g_sim.int_pin_cfg_bypass_writes == 0);

	// on_read_fail() must re-init at <= 1 MHz with I2C_IF_DIS, then restore 10.5 MHz
	g_sim.i2c_if_disabled = false;
	g_sim.min_hz_seen = UINT32_MAX;
	dev.interface->on_read_fail(&dev);
	assert(g_sim.i2c_if_disabled == true);
	assert(g_sim.user_ctrl_i2c_if_dis_writes == 2);
	assert(g_sim.min_hz_seen <= 1000000U);
	assert(spi_clk_hz(spid) == 10500000U);
	assert(g_sim.int_pin_cfg_bypass_writes == 0);

	// Empty SPI bus (0x00 and 0xFF) must fail configure() and restore 10.5 MHz
	sim_device_t empties[] = { SIM_EMPTY_00, SIM_EMPTY_FF };
	for (size_t i = 0; i < 2; i++) {
		reset_sim(empties[i], 0);
		transport_spi_hw_init(&t, spid, 6, &gpio_a, 7, &gpio_c, 10, &gpio_c, 12, &gpio_c, 11, 10500000);
		dev = mpu9150_device(&t);
		assert(dev.interface->configure(&dev, IMU_FILTER_LOW, true) == false);
		assert(g_sim.min_hz_seen <= 1000000U);
		assert(spi_clk_hz(spid) == 10500000U);
	}
}

static void test_mpu9250_i2c_mag_preserved(void) {
	transport_t t_i2c;
	memset(&t_i2c, 0, sizeof(t_i2c));
	reset_sim(SIM_MPU9250, 0x69); // AD0 = 1 fallback on I2C
	transport_i2c_bb_init(&t_i2c, &gpio_a, 0, &gpio_a, 1, 400000);
	imu_device_t dev = mpu9150_device(&t_i2c);

	assert(dev.interface->configure(&dev, IMU_FILTER_LOW, true) == true);
	assert(dev.dev_addr == 0x69);
	assert(g_sim.user_ctrl_i2c_if_dis_writes == 0);
	assert(g_sim.int_pin_cfg_bypass_writes == 1);

	float accel[3], gyro[3], mag[3];
	assert(dev.interface->read_sample(&dev, accel, gyro, mag) == true);
	assert(g_sim.mag_i2c_reads == 1);
	assert(g_sim.mag_i2c_writes == 1);
}

int main(void) {
	test_spi_hw_prescalers();
	test_icm20948_spi_hw(&SPID1);
	test_icm20948_spi_hw(&SPID3);
	test_icm20948_spi_bb_and_i2c();
	test_mpu9250_spi_hw(&SPID1, SIM_MPU9250, "9250");
	test_mpu9250_spi_hw(&SPID3, SIM_MPU9255, "9255");
	test_mpu9250_i2c_mag_preserved();

	printf("All icm_mpu_spi_safety tests passed.\n");
	return 0;
}
