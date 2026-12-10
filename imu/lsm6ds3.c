/*
	Copyright 2020 Mitch Lustig
	Copyright 2026 Benjamin Vedder benjamin@vedder.se
	Copyright 2026 Lukas Hrazky

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.

	The VESC firmware is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with this program.  If not, see <http://www.gnu.org/licenses/>.
	*/

#include "lsm6ds3.h"
#include "commands.h"
#include "timer.h"

/*
 * Anti-alias low-pass cutoffs at different IMU_FILTER values:
 * fs = output rate, based on the configured Sample Rate (the poll frequency in poll mode, or the
 * data-ready rate in DRDY mode)
 *
 * This file drives two variants:
 *
 * LSM6DS3TR-C (most controllers)
 *   poll:
 *     ODR: both 6.66 kHz
 *
 *     filter   accel               gyro
 *     LOW      400 Hz (analog)     351 Hz
 *     MEDIUM   133 Hz (ODR/50)     237 Hz
 *     HIGH     67 Hz  (ODR/100)    173 Hz
 *
 *   DRDY:
 *     ODR: both fs
 *
 *     filter   accel               gyro (scales with ODR)
 *     LOW      fs/2 (<=400 Hz)     245-351 Hz
 *     MEDIUM   fs/4                195-237 Hz
 *     HIGH     fs/9                155-173 Hz
 *
 * LSM6DS3 (legacy, not used on current hardware)
 *   poll:
 *     ODR: accel 6.66 kHz, gyro fs (<=1.66 kHz)
 *
 *     filter   accel                        gyro
 *     LOW      fs/2 (<=400 Hz)              ODR default (~fs)
 *     MEDIUM   fs/4                         ODR default (~fs)
 *     HIGH     fs/8                         ODR default (~fs)
 *
 *   DRDY:
 *     ODR: both fs (<=1.66 kHz)
 *
 *     filter   accel                        gyro
 *     LOW      fs/2 (<=400 Hz)              ODR default (~fs)
 *     MEDIUM   fs/4                         ODR default (~fs)
 *     HIGH     fs/8                         ODR default (~fs)
 */

static bool read_reg(imu_device_t *dev, uint8_t reg, uint8_t *res) {
	return transport_read_reg(dev->transport, dev->dev_addr, reg, res, 1);
}

static bool write_reg(imu_device_t *dev, uint8_t reg, uint8_t value) {
	return transport_write_reg(dev->transport, dev->dev_addr, reg, &value, 1);
}

static bool read_gyro_accel(imu_device_t *dev, uint8_t *res) {
	return transport_read_reg(dev->transport, dev->dev_addr, LSM6DS3_ACC_GYRO_OUTX_L_G, res, 12);
}

// Output sensitivities for the configured full scales (CTRL1_XL = ±16 g, CTRL2_G = ±2000 dps).
#define GYRO_DPS_PER_LSB	(70.0f / 1000.0f)   // 70 mdps/LSB
#define ACCEL_G_PER_LSB		(0.488f / 1000.0f)  // 0.488 mg/LSB

// The accelerometer and gyroscope share the CTRL1_XL / CTRL2_G ODR encoding (12.5..6660 Hz).
static const struct { uint16_t hz; uint8_t code; } odr_ladder[] = {
	{13,   LSM6DS3_ACC_GYRO_ODR_XL_13Hz},
	{26,   LSM6DS3_ACC_GYRO_ODR_XL_26Hz},
	{52,   LSM6DS3_ACC_GYRO_ODR_XL_52Hz},
	{104,  LSM6DS3_ACC_GYRO_ODR_XL_104Hz},
	{208,  LSM6DS3_ACC_GYRO_ODR_XL_208Hz},
	{416,  LSM6DS3_ACC_GYRO_ODR_XL_416Hz},
	{833,  LSM6DS3_ACC_GYRO_ODR_XL_833Hz},
	{1660, LSM6DS3_ACC_GYRO_ODR_XL_1660Hz},
	{3330, LSM6DS3_ACC_GYRO_ODR_XL_3330Hz},
	{6660, LSM6DS3_ACC_GYRO_ODR_XL_6660Hz},
};
#define ODR_LADDER_N (sizeof(odr_ladder) / sizeof(odr_ladder[0]))

// Lowest ladder index whose ODR >= rate_hz, capped at max_hz.
static uint8_t odr_index(uint16_t rate_hz, uint16_t max_hz) {
	uint16_t target = rate_hz < max_hz ? rate_hz : max_hz;
	uint8_t i = 0;
	while (i < ODR_LADDER_N - 1 && odr_ladder[i].hz < target) {
		i++;
	}
	return i;
}

static bool reset_device(imu_device_t *dev) {
	// Power down accel and gyro before reset so outputs and filters start clean,
	// then issue SW_RESET (clears stale INT1_CTRL, FIFO, and control registers).
	bool ok = write_reg(dev, LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_POWER_DOWN) &&
			write_reg(dev, LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_POWER_DOWN) &&
			write_reg(dev, LSM6DS3_ACC_GYRO_CTRL3_C, LSM6DS3_ACC_GYRO_SW_RESET_RESET_DEVICE);
	if (!ok) {
		return false;
	}

	// SW_RESET self-clears within 50 us on LSM6DS3TR-C (AN5130 §5.7).
	timer_sleep(50e-6f);
	for (int i = 0; i < 10; i++) {
		uint8_t ctrl3 = 0;
		if (!read_reg(dev, LSM6DS3_ACC_GYRO_CTRL3_C, &ctrl3)) {
			return false;
		}
		if (!(ctrl3 & LSM6DS3_ACC_GYRO_SW_RESET_RESET_DEVICE)) {
			return write_reg(dev, LSM6DS3_ACC_GYRO_INT1_CTRL, 0);
		}
		timer_sleep(50e-6f);
	}
	return false;
}

static bool configure(imu_device_t *dev, IMU_FILTER filter, bool use_mag) {
	(void)use_mag;

	uint8_t rxb[1] = {0};

	dev->dev_addr = LSM6DS3_ACC_GYRO_ADDR_A;
	bool ok = read_reg(dev, LSM6DS3_ACC_GYRO_WHO_AM_I_REG, rxb);
	if (!ok || (rxb[0] != 0x69 && rxb[0] != 0x6A && rxb[0] != 0x6C)) {
		commands_printf("LSM6DS3 Address A failed, trying B (rx: %d)", rxb[0]);
		dev->dev_addr = LSM6DS3_ACC_GYRO_ADDR_B;
		ok = read_reg(dev, LSM6DS3_ACC_GYRO_WHO_AM_I_REG, rxb);
		if (!ok || (rxb[0] != 0x69 && rxb[0] != 0x6A && rxb[0] != 0x6C)) {
			commands_printf("LSM6DS3 Address B failed (rx: %d)", rxb[0]);
			return false;
		}
	}

	bool is_trc = false;
	if (rxb[0] == 0x6A) {
		is_trc = true;
		dev->variant = "TR-C";
	}

	ok = ok && reset_device(dev);

	// The non-TR-C gyro tops out at 1660 Hz; the TR-C gyro reaches the accel's 6660 Hz.
	uint16_t gyro_max = is_trc ? 6660 : 1660;

	// ODR selection. In DRDY mode the gyro's data-ready drives one read per sample, so run both
	// sensors at the (quantized) sample rate, synchronized. In poll mode the accelerometer runs
	// at its max ODR so the poll always reads the freshest sample; the TR-C gyro does the same,
	// while the non-TR-C gyro has no separate filter (its bandwidth follows the ODR) and so
	// tracks the sample rate instead of oversampling.
	uint8_t accel_odr, gyro_odr;
	if (dev->use_drdy) {
		uint8_t idx = odr_index(dev->sample_rate_hz, gyro_max);
		accel_odr = gyro_odr = odr_ladder[idx].code;
		dev->sample_rate_hz = odr_ladder[idx].hz; // the quantized ODR is the real output rate
	} else {
		accel_odr = gyro_odr = odr_ladder[ODR_LADDER_N - 1].code;
		if (!is_trc) {
			gyro_odr = odr_ladder[odr_index(dev->sample_rate_hz, gyro_max)].code;
		}
	}

	// Accelerometer resolution and data rate
	uint8_t ctrl1_xl = LSM6DS3_ACC_GYRO_FS_XL_16g | accel_odr;

	// Accelerometer filtering
	#define LSM6DS3TRC_BW0_XL 0x1
	#define LSM6DS3TRC_LPF1_BW_SEL 0x2
	if (is_trc) {
		// Always use accelerometer analog low-pass at 400Hz
		ctrl1_xl |= LSM6DS3TRC_BW0_XL;
		// In DRDY mode the accel runs at the sample rate, so anti-alias with the digital LPF1:
		// ODR/2 (LOW) or ODR/4 (MEDIUM). HIGH switches to LPF2 in CTRL8_XL below.
		if (dev->use_drdy && filter == IMU_FILTER_MEDIUM) {
			ctrl1_xl |= LSM6DS3TRC_LPF1_BW_SEL;
		}
	} else {
		// Standard LSM6DS3: absolute analog anti-alias (BW_XL) targeting rate/2 (LOW), rate/4
		// (MEDIUM) or rate/8 (HIGH). At the 6.66 kHz poll ODR the automatic ODR-tied bandwidth is
		// "not used" (datasheet table 48), so the anti-alias has to be set manually (also enabled
		// in CTRL4_C below). BW_XL is an absolute {400,200,100,50} Hz cutoff, picked as
		// ~scaled_rate/4 and clamped at 400 Hz.
		uint16_t scaled_rate = filter == IMU_FILTER_HIGH ? dev->sample_rate_hz / 2 :
				filter == IMU_FILTER_MEDIUM ? dev->sample_rate_hz : dev->sample_rate_hz * 2;
		if (scaled_rate <= 208) {
			ctrl1_xl |= LSM6DS3_ACC_GYRO_BW_XL_50Hz;
		} else if (scaled_rate <= 416) {
			ctrl1_xl |= LSM6DS3_ACC_GYRO_BW_XL_100Hz;
		} else if (scaled_rate <= 833) {
			ctrl1_xl |= LSM6DS3_ACC_GYRO_BW_XL_200Hz;
		}
		// else: BW_XL_400Hz (register value 0x00, the widest)
	}

	// Configure block update, register auto-increment, and DRDY / SPI interface
	// settings before enabling sensor ODRs (AN5130 §4.3.1).
	uint8_t ctrl3_c = LSM6DS3_ACC_GYRO_BDU_BLOCK_UPDATE | LSM6DS3_ACC_GYRO_IF_INC_ENABLED;
	ok = ok && write_reg(dev, LSM6DS3_ACC_GYRO_CTRL3_C, ctrl3_c);

	// Miscellaneous filtering, DRDY masking, and SPI-only configuration in CTRL4_C
	// TRC Variant CTRL4 register is very different from other variants
	uint8_t ctrl4_c = is_trc ? LSM6DS3_ACC_GYRO_LPF1_SEL_G_ENABLED
			: LSM6DS3_ACC_GYRO_BW_SCAL_ODR_ENABLED;
	if (dev->use_drdy) {
		ctrl4_c |= LSM6DS3_ACC_GYRO_DRDY_MSK_ENABLED;
	}
	if (transport_is_spi(dev->transport)) {
		ctrl4_c |= LSM6DS3_ACC_GYRO_I2C_DISABLE_SPI_ONLY;
	}
	ok = ok && write_reg(dev, LSM6DS3_ACC_GYRO_CTRL4_C, ctrl4_c);

	// Use 75 us pulsed DRDY on TR-C so INT1 always produces a rising edge on EXTI.
	// Original LSM6DS3 (0x69) maps 0x0B to ORIENT_CFG_G with bits [7:6] reserved 0,
	// so leave 0x0B untouched on non-TR-C variants.
	if (is_trc && dev->use_drdy) {
		ok = ok && write_reg(dev, LSM6DS3TRC_ACC_GYRO_DRDY_PULSE_CFG_G,
				LSM6DS3TRC_ACC_GYRO_DRDY_PULSED_ENABLED);
	}

	if (is_trc) {
		// Extra accelerometer filtering for TRC variant
		#define LSM6DS3TRC_LPF2_XL_EN 0x80
		#define LSM6DS3TRC_HPCF_XL_ODR9 0x40
		#define LSM6DS3TRC_HPCF_XL_ODR50 0x00
		#define LSM6DS3TRC_HPCF_XL_ODR100 0x20
		uint8_t ctrl8_xl = 0;
		if (dev->use_drdy) {
			// Accel at the sample rate: LOW/MEDIUM use LPF1 (ODR/2, ODR/4 set above); HIGH
			// uses LPF2 at ODR/9 for a tighter cutoff.
			if (filter == IMU_FILTER_HIGH) {
				ctrl8_xl |= LSM6DS3TRC_LPF2_XL_EN | LSM6DS3TRC_HPCF_XL_ODR9;
			}
		} else {
			// Poll (accel at 6660 Hz): LPF2 anti-aliases the sub-sampled stream.
			if (filter == IMU_FILTER_MEDIUM) {
				ctrl8_xl |= LSM6DS3TRC_LPF2_XL_EN | LSM6DS3TRC_HPCF_XL_ODR50;
			} else if (filter == IMU_FILTER_HIGH) {
				ctrl8_xl |= LSM6DS3TRC_LPF2_XL_EN | LSM6DS3TRC_HPCF_XL_ODR100;
			}
		}
		ok = ok && write_reg(dev, LSM6DS3_ACC_GYRO_CTRL8_XL, ctrl8_xl);

		// Extra gyro filtering for TRC variant
		#define LSM6DS3TRC_FTYPE_L 0x00
		#define LSM6DS3TRC_FTYPE_M 0x01
		#define LSM6DS3TRC_FTYPE_H 0x02
		uint8_t ctrl6_g = 0;
		if (filter == IMU_FILTER_LOW) {
			ctrl6_g |= LSM6DS3TRC_FTYPE_L;
		} else if (filter == IMU_FILTER_MEDIUM) {
			ctrl6_g |= LSM6DS3TRC_FTYPE_M;
		} else if (filter == IMU_FILTER_HIGH) {
			ctrl6_g |= LSM6DS3TRC_FTYPE_H;
		}
		ok = ok && write_reg(dev, LSM6DS3_ACC_GYRO_CTRL6_G, ctrl6_g);
	}

	// Enable accelerometer and gyroscope last (writing non-zero ODR exits power-down).
	ok = ok && write_reg(dev, LSM6DS3_ACC_GYRO_CTRL1_XL, ctrl1_xl);
	uint8_t ctrl2_g = LSM6DS3_ACC_GYRO_FS_G_2000dps | gyro_odr;
	ok = ok && write_reg(dev, LSM6DS3_ACC_GYRO_CTRL2_G, ctrl2_g);

	if (!ok) {
		commands_printf("LSM6DS3 config failed");
		return false;
	}
	return true;
}

static bool read_sample(imu_device_t *dev, float accel[3], float gyro[3], float mag[3]) {
	uint8_t rxb[12];
	if (!read_gyro_accel(dev, rxb)) {
		return false;
	}

	gyro[0] = (int16_t)(rxb[1] << 8 | rxb[0]) * GYRO_DPS_PER_LSB;
	gyro[1] = (int16_t)(rxb[3] << 8 | rxb[2]) * GYRO_DPS_PER_LSB;
	gyro[2] = (int16_t)(rxb[5] << 8 | rxb[4]) * GYRO_DPS_PER_LSB;
	accel[0] = (int16_t)(rxb[7] << 8 | rxb[6]) * ACCEL_G_PER_LSB;
	accel[1] = (int16_t)(rxb[9] << 8 | rxb[8]) * ACCEL_G_PER_LSB;
	accel[2] = (int16_t)(rxb[11] << 8 | rxb[10]) * ACCEL_G_PER_LSB;
	mag[0] = 0; mag[1] = 0; mag[2] = 0;

	return true;
}

static void enable_drdy_output(imu_device_t *dev, bool enable) {
	write_reg(dev, LSM6DS3_ACC_GYRO_INT1_CTRL,
			enable ? LSM6DS3_ACC_GYRO_INT1_DRDY_G_ENABLED : 0);
}

static const imu_device_interface_t lsm6ds3_interface = {
	.name = "LSM6DS3",
	.configure = configure,
	.read_sample = read_sample,
	.on_read_fail = NULL,
	.enable_drdy_output = enable_drdy_output,
};

imu_device_t lsm6ds3_device(transport_t *transport) {
	return (imu_device_t){ .interface = &lsm6ds3_interface, .transport = transport };
}
