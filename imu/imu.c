/*
	Copyright 2019 Benjamin Vedder	benjamin@vedder.se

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

#include "imu.h"
#include "hw.h"
#include "imu_config.h"
#include "mpu9150.h"
#include "ahrs.h"
#include "commands.h"
#include "icm20948.h"
#include "bmi160_wrapper.h"
#include "lsm6ds3.h"
#include "lsm6dsv32x.h"
#include "transport_i2c_bb.h"
#include "transport_spi_bb.h"
#include "transport_spi_hw.h"
#include "drdy.h"
#include "imu_thread.h"
#include "utils_math.h"
#include "Fusion.h"
#include "digital_filter.h"

#include <math.h>
#include <string.h>

// Time for the sensor output to settle after configure() takes it out of power-down,
// so that the attitude is seeded from a valid sample. This covers the accelerometer:
// the LSM6DS3TR-C needs up to 80 samples at 6.66 kHz when polled (12 ms, AN5130
// tables 9 and 13), longer only with HIGH filtering at sample rates <= 416 Hz. The
// LSM6DSV32X fast-settles its LPF2, leaving up to 27 samples at 7.68 kHz (3.5 ms,
// AN6016 table 19). The BMI160 needs 3.8 ms, which its configure() already waits for.
// The gyro turn-on (70+ ms) is left to the high-gain AHRS init window.
#define IMU_SETTLE_MS 30
#define BIQUAD_MAX_NORM_FC 0.45f

typedef struct {
	float q0;
	float q1;
	float q2;
	float q3;
	float accel[3];
	float gyro[3];
	float mag[3];
} imu_snapshot_t;

// Private variables
static ATTITUDE_INFO m_att;
static FusionAhrs m_fusionAhrs;
static imu_snapshot_t m_snap_buf[2] = {
	{ .q0 = 1.0f },
	{ .q0 = 1.0f },
};
static uint32_t m_snap_seq[2] = { 0, 0 };
static uint32_t m_snap_idx = 0;
static MUTEX_DECL(m_snap_write_mtx);
static transport_t m_transport;
#if defined(IMU_DRDY_GPIO) || defined(IMU_EXT_DRDY_GPIO)
static drdy_t m_drdy;
#endif
static imu_device_t m_dev;
static imu_config m_settings;
static systime_t init_time;
static bool imu_ready;
static bool m_att_seeded;
static Biquad acc_x_biquad, acc_y_biquad, acc_z_biquad, gyro_x_biquad, gyro_y_biquad, gyro_z_biquad;

// Private functions
static void imu_read_callback(float *accel, float *gyro, float *mag, float dt);

// Function pointers
static void (*m_read_callback)(float *acc, float *gyro, float *mag, float dt) = NULL;

static imu_device_t imu_device_create(uint8_t dev, uint8_t com, transport_t *transport) {
	switch (dev) {
	case IMU_DEV_MPU9X50:
		return mpu9150_device(transport);
	case IMU_DEV_ICM20948:
		return icm20948_device(transport);
	case IMU_DEV_BMI160:
		return bmi160_device(transport, (com == IMU_COM_SPI_BB || com == IMU_COM_SPI_HW)
				? BMI160_SPI_INTF : BMI160_I2C_INTF);
	case IMU_DEV_LSM6DS3:
		return lsm6ds3_device(transport);
	case IMU_DEV_LSM6DSV32X:
		return lsm6dsv32x_device(transport);
	default:
		return (imu_device_t){0};
	}
}

static uint8_t imu_dev_for_external(IMU_TYPE type) {
	switch (type) {
	case IMU_TYPE_EXTERNAL_MPU9X50:
		return IMU_DEV_MPU9X50;
	case IMU_TYPE_EXTERNAL_ICM20948:
		return IMU_DEV_ICM20948;
	case IMU_TYPE_EXTERNAL_BMI160:
		return IMU_DEV_BMI160;
	case IMU_TYPE_EXTERNAL_LSM6DS3:
		return IMU_DEV_LSM6DS3;
	case IMU_TYPE_EXTERNAL_LSM6DSV32X:
		return IMU_DEV_LSM6DSV32X;
	case IMU_TYPE_OFF:
	case IMU_TYPE_INTERNAL:
		break;
	}
	return IMU_DEV_NONE;
}

#ifdef IMU_FALLBACK_COM
// Bind m_transport to the board's fallback bus. A board declares IMU_FALLBACK_COM
// plus the matching IMU_FALLBACK_* pins when it wires the IMU to a different bus
// on some hardware revisions (see imu/imu_config.h).
static void imu_fallback_transport_init(void) {
#if IMU_FALLBACK_COM == IMU_COM_I2C_BB
	transport_i2c_bb_init(&m_transport, IMU_FALLBACK_I2C_SDA_GPIO, IMU_FALLBACK_I2C_SDA_PIN,
			IMU_FALLBACK_I2C_SCL_GPIO, IMU_FALLBACK_I2C_SCL_PIN, IMU_FALLBACK_BUS_SPEED_HZ);
#else
#error "IMU_FALLBACK_COM currently supports only IMU_COM_I2C_BB"
#endif
}
#endif

#ifdef IMU_EXT_COM
// Bind m_transport to the board's dedicated external IMU bus. A board declares IMU_EXT_COM
// plus the matching IMU_EXT_* pins when external IMUs attach there instead of the I2C COMM
// header (see imu/imu_config.h).
static void imu_ext_transport_init(void) {
#if IMU_EXT_COM == IMU_COM_SPI_HW
	transport_spi_hw_init(&m_transport, &IMU_EXT_SPI_DEV, IMU_EXT_SPI_AF,
			IMU_EXT_SPI_NSS_GPIO, IMU_EXT_SPI_NSS_PIN, IMU_EXT_SPI_SCK_GPIO, IMU_EXT_SPI_SCK_PIN,
			IMU_EXT_SPI_MOSI_GPIO, IMU_EXT_SPI_MOSI_PIN, IMU_EXT_SPI_MISO_GPIO, IMU_EXT_SPI_MISO_PIN,
			IMU_EXT_BUS_SPEED_HZ);
#elif IMU_EXT_COM == IMU_COM_SPI_BB
	transport_spi_bb_init(&m_transport, IMU_EXT_SPI_NSS_GPIO, IMU_EXT_SPI_NSS_PIN,
			IMU_EXT_SPI_SCK_GPIO, IMU_EXT_SPI_SCK_PIN, IMU_EXT_SPI_MOSI_GPIO, IMU_EXT_SPI_MOSI_PIN,
			IMU_EXT_SPI_MISO_GPIO, IMU_EXT_SPI_MISO_PIN);
#else
#error "IMU_EXT_COM currently supports only IMU_COM_SPI_HW and IMU_COM_SPI_BB"
#endif
}
#endif

// Publish a consistent attitude and sensor snapshot for lower-priority readers
// without masking interrupts via chSysLock() (which would add FOC ISR jitter).
// Uses a 2-slot ping-pong buffer so a high-priority reader preempting a writer
// still finds the previously published active slot complete and wait-free.
static void imu_publish_snapshot(const ATTITUDE_INFO *att,
		const float accel[3], const float gyro[3], const float mag[3]) {
	chMtxLock(&m_snap_write_mtx);

	uint32_t next = (__atomic_load_n(&m_snap_idx, __ATOMIC_RELAXED) & 1U) ^ 1U;
	uint32_t seq = __atomic_load_n(&m_snap_seq[next], __ATOMIC_RELAXED);
	__atomic_store_n(&m_snap_seq[next], seq + 1U, __ATOMIC_RELAXED);
	__atomic_thread_fence(__ATOMIC_ACQ_REL);

	m_snap_buf[next].q0 = att->q0;
	m_snap_buf[next].q1 = att->q1;
	m_snap_buf[next].q2 = att->q2;
	m_snap_buf[next].q3 = att->q3;
	memcpy(m_snap_buf[next].accel, accel, sizeof(m_snap_buf[next].accel));
	memcpy(m_snap_buf[next].gyro, gyro, sizeof(m_snap_buf[next].gyro));
	memcpy(m_snap_buf[next].mag, mag, sizeof(m_snap_buf[next].mag));

	__atomic_store_n(&m_snap_seq[next], seq + 2U, __ATOMIC_RELEASE);
	__atomic_store_n(&m_snap_idx, next, __ATOMIC_RELEASE);

	chMtxUnlock(&m_snap_write_mtx);
}

static void imu_read_snapshot(imu_snapshot_t *out) {
	for (int attempt = 0; attempt < 4; attempt++) {
		uint32_t idx = __atomic_load_n(&m_snap_idx, __ATOMIC_ACQUIRE) & 1U;
		uint32_t s1 = __atomic_load_n(&m_snap_seq[idx], __ATOMIC_ACQUIRE);
		if ((s1 & 1U) == 0U) {
			*out = m_snap_buf[idx];
			__atomic_thread_fence(__ATOMIC_ACQ_REL);
			uint32_t s2 = __atomic_load_n(&m_snap_seq[idx], __ATOMIC_RELAXED);
			if (s1 == s2 && (__atomic_load_n(&m_snap_idx, __ATOMIC_ACQUIRE) & 1U) == idx) {
				return;
			}
		}
	}

	uint32_t fallback = (__atomic_load_n(&m_snap_idx, __ATOMIC_ACQUIRE) & 1U) ^ 1U;
	uint32_t f1 = __atomic_load_n(&m_snap_seq[fallback], __ATOMIC_ACQUIRE);
	if ((f1 & 1U) == 0U) {
		*out = m_snap_buf[fallback];
		__atomic_thread_fence(__ATOMIC_ACQ_REL);
		if (__atomic_load_n(&m_snap_seq[fallback], __ATOMIC_RELAXED) == f1) {
			return;
		}
	}

	memset(out, 0, sizeof(*out));
	out->q0 = 1.0f;
}

static void imu_read_attitude(ATTITUDE_INFO *att) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	att->q0 = snap.q0;
	att->q1 = snap.q1;
	att->q2 = snap.q2;
	att->q3 = snap.q3;
}

static void configure_biquad_lowpass(Biquad *biquad, float cutoff_hz, float rate_hz) {
	float fc = cutoff_hz / rate_hz;
	if (fc > BIQUAD_MAX_NORM_FC) {
		fc = BIQUAD_MAX_NORM_FC;
	}
	biquad_config(biquad, BQ_LOWPASS, fc);
}

// (Re)configure the software low-pass biquads, normalizing the cutoffs to the
// actual sample rate. A non-positive rate (no active device) leaves them untouched.
static void configure_biquads(float rate_hz) {
	if (rate_hz <= 0.0f) {
		return;
	}
	if (m_settings.accel_lowpass_filter_x > 0.0f) {
		configure_biquad_lowpass(&acc_x_biquad, m_settings.accel_lowpass_filter_x, rate_hz);
	}
	if (m_settings.accel_lowpass_filter_y > 0.0f) {
		configure_biquad_lowpass(&acc_y_biquad, m_settings.accel_lowpass_filter_y, rate_hz);
	}
	if (m_settings.accel_lowpass_filter_z > 0.0f) {
		configure_biquad_lowpass(&acc_z_biquad, m_settings.accel_lowpass_filter_z, rate_hz);
	}
	if (m_settings.gyro_lowpass_filter > 0.0f) {
		configure_biquad_lowpass(&gyro_x_biquad, m_settings.gyro_lowpass_filter, rate_hz);
		configure_biquad_lowpass(&gyro_y_biquad, m_settings.gyro_lowpass_filter, rate_hz);
		configure_biquad_lowpass(&gyro_z_biquad, m_settings.gyro_lowpass_filter, rate_hz);
	}
}

void imu_init(imu_config *set) {
	bool imu_changed = set->sample_rate_hz != m_settings.sample_rate_hz ||
		set->type != m_settings.type || set->filter != m_settings.filter ||
		set->use_magnetometer != m_settings.use_magnetometer;

	m_settings = *set;

	if (!imu_changed) {
		// The device is unchanged, only the biquad cutoffs may have changed.
		configure_biquads(m_dev.sample_rate_hz);
		return;
	}

	imu_stop();
	imu_reset_orientation();

	if (m_settings.sample_rate_hz <= 0) {
		// Leave the IMU off
		return;
	}

	// Resolve the active (device, transport) pair: the internal IMU from
	// compile-time board macros, an external IMU from the runtime type.
	uint8_t dev = IMU_DEV_NONE;
	uint8_t com = IMU_COM_NONE;
	drdy_t *drdy = NULL;

	if (set->type == IMU_TYPE_INTERNAL) {
#if IMU_DEV != IMU_DEV_NONE
		dev = IMU_DEV;
		com = IMU_COM;

#ifdef IMU_DRDY_GPIO
		drdy_bind(&m_drdy, IMU_DRDY_GPIO, IMU_DRDY_PIN);
		drdy = &m_drdy;
#endif

#if IMU_COM == IMU_COM_I2C_BB
		transport_i2c_bb_init(&m_transport, IMU_I2C_SDA_GPIO, IMU_I2C_SDA_PIN,
				IMU_I2C_SCL_GPIO, IMU_I2C_SCL_PIN, IMU_BUS_SPEED_HZ);
#elif IMU_COM == IMU_COM_SPI_BB
		transport_spi_bb_init(&m_transport, IMU_SPI_NSS_GPIO, IMU_SPI_NSS_PIN,
				IMU_SPI_SCK_GPIO, IMU_SPI_SCK_PIN, IMU_SPI_MOSI_GPIO, IMU_SPI_MOSI_PIN,
				IMU_SPI_MISO_GPIO, IMU_SPI_MISO_PIN);
#elif IMU_COM == IMU_COM_SPI_HW
		transport_spi_hw_init(&m_transport, &IMU_SPI_DEV, IMU_SPI_AF,
				IMU_SPI_NSS_GPIO, IMU_SPI_NSS_PIN, IMU_SPI_SCK_GPIO, IMU_SPI_SCK_PIN,
				IMU_SPI_MOSI_GPIO, IMU_SPI_MOSI_PIN, IMU_SPI_MISO_GPIO, IMU_SPI_MISO_PIN,
				IMU_BUS_SPEED_HZ);
#elif IMU_COM == IMU_COM_I2C_BB_SPI
		// LSM6DS3 wired to the SPI pins but driven as bit-bang I2C: park NSS high and MISO low, then
		// run I2C with SDA on the MOSI pin and SCL on the SCK pin.
		palSetPadMode(IMU_SPI_NSS_GPIO, IMU_SPI_NSS_PIN, PAL_MODE_OUTPUT_PUSHPULL);
		palSetPad(IMU_SPI_NSS_GPIO, IMU_SPI_NSS_PIN);
		palSetPadMode(IMU_SPI_MISO_GPIO, IMU_SPI_MISO_PIN, PAL_MODE_OUTPUT_PUSHPULL);
		palClearPad(IMU_SPI_MISO_GPIO, IMU_SPI_MISO_PIN);
		transport_i2c_bb_init(&m_transport, IMU_SPI_MOSI_GPIO, IMU_SPI_MOSI_PIN,
				IMU_SPI_SCK_GPIO, IMU_SPI_SCK_PIN, IMU_BUS_SPEED_HZ);
#endif
#endif // IMU_DEV != IMU_DEV_NONE
	} else {
		dev = imu_dev_for_external(set->type);
		if (dev != IMU_DEV_NONE) {
#ifdef IMU_EXT_COM
			com = IMU_EXT_COM;
			imu_ext_transport_init();

#ifdef IMU_EXT_DRDY_GPIO
			drdy_bind(&m_drdy, IMU_EXT_DRDY_GPIO, IMU_EXT_DRDY_PIN);
			drdy = &m_drdy;
#endif
#else
			com = IMU_COM_I2C_BB;
			transport_i2c_bb_init(&m_transport, HW_I2C_SDA_PORT, HW_I2C_SDA_PIN,
					HW_I2C_SCL_PORT, HW_I2C_SCL_PIN, 0);
#endif
		}
	}

	if (dev != IMU_DEV_NONE) {
		m_dev = imu_device_create(dev, com, &m_transport);
		uint16_t rate_hz = MIN(m_settings.sample_rate_hz, transport_max_sample_rate(&m_transport));
		imu_thread_set_device(&m_dev, rate_hz, drdy);
		bool configured = m_dev.interface->configure(&m_dev, m_settings.filter, m_settings.use_magnetometer);

#ifdef IMU_FALLBACK_COM
		if (!configured) {
			// No response on the primary bus. Some hardware revisions wire the
			// same IMU to a different bus, so re-bind to the fallback transport
			// and try once more.
			commands_printf("IMU: no response on primary bus, trying fallback");
			transport_deinit(&m_transport);
			imu_fallback_transport_init();
			com = IMU_FALLBACK_COM;
			m_dev = imu_device_create(dev, com, &m_transport);
			rate_hz = MIN(m_settings.sample_rate_hz, transport_max_sample_rate(&m_transport));
			imu_thread_set_device(&m_dev, rate_hz, drdy);
			configured = m_dev.interface->configure(&m_dev, m_settings.filter, m_settings.use_magnetometer);
		}
#endif

		if (configured) {
			configure_biquads(m_dev.sample_rate_hz);
			chThdSleepMilliseconds(IMU_SETTLE_MS);
			imu_thread_start(imu_read_callback);
		}
	}
}

void imu_reset_orientation(void) {
	__atomic_store_n(&imu_ready, false, __ATOMIC_RELEASE);
	m_att_seeded = false;
	init_time = chVTGetSystemTimeX();
	ahrs_init_attitude_info(&m_att);
	FusionAhrsInitialise(&m_fusionAhrs, 10.0, 1.0);
	ahrs_update_all_parameters(&m_att, 1.0, 10.0, 0.0, 2.0);
	biquad_reset(&acc_x_biquad);
	biquad_reset(&acc_y_biquad);
	biquad_reset(&acc_z_biquad);
	biquad_reset(&gyro_x_biquad);
	biquad_reset(&gyro_y_biquad);
	biquad_reset(&gyro_z_biquad);
	const float zero[3] = {0.0f, 0.0f, 0.0f};
	imu_publish_snapshot(&m_att, zero, zero, zero);
}

i2c_bb_state *imu_get_i2c(void) {
	return &m_transport.bus.i2c_bb;
}

void imu_stop(void) {
	imu_thread_stop();
	transport_deinit(&m_transport);
}

bool imu_startup_done(void) {
	return __atomic_load_n(&imu_ready, __ATOMIC_ACQUIRE);
}

float imu_get_roll(void) {
	ATTITUDE_INFO att;
	imu_read_attitude(&att);
	return ahrs_get_roll(&att);
}

float imu_get_pitch(void) {
	ATTITUDE_INFO att;
	imu_read_attitude(&att);
	return ahrs_get_pitch(&att);
}

float imu_get_yaw(void) {
	ATTITUDE_INFO att;
	imu_read_attitude(&att);
	return ahrs_get_yaw(&att);
}

void imu_get_rpy(float *rpy) {
	ATTITUDE_INFO att;
	imu_read_attitude(&att);
	ahrs_get_roll_pitch_yaw(rpy, &att);
}

void imu_get_accel(float *accel) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	memcpy(accel, snap.accel, sizeof(snap.accel));
}

void imu_get_gyro(float *gyro) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	memcpy(gyro, snap.gyro, sizeof(snap.gyro));
}

void imu_get_mag(float *mag) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	memcpy(mag, snap.mag, sizeof(snap.mag));
}

static void imu_derotate_with_rpy(const float *input, const float *rpy, float *output) {
	const float ax = input[0];
	const float ay = input[1];
	const float az = input[2];

	const float sr = sinf(rpy[0]);
	const float cr = -cosf(rpy[0]);
	const float sp = sinf(rpy[1]);
	const float cp = -cosf(rpy[1]);
	const float sy = sinf(rpy[2]);
	const float cy = cosf(rpy[2]);

	float c_ax = ax * cp + ay * sp * sr + az * sp * cr;
	float c_ay = ay * cr - az * sr;
	float c_az = -ax * sp + ay * cp * sr + az * cp * cr;

	float c_ax2 = cy * c_ax + sy * c_ay;
	float c_ay2 = sy * c_ax - cy * c_ay;

	output[0] = c_ax2;
	output[1] = c_ay2;
	output[2] = c_az;
}

void imu_derotate(const float *input, float *output) {
	float rpy[3];
	imu_get_rpy(rpy);
	imu_derotate_with_rpy(input, rpy, output);
}

void imu_get_accel_derotated(float *accel) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	ATTITUDE_INFO att = {
		.q0 = snap.q0,
		.q1 = snap.q1,
		.q2 = snap.q2,
		.q3 = snap.q3,
	};
	float rpy[3];
	ahrs_get_roll_pitch_yaw(rpy, &att);
	imu_derotate_with_rpy(snap.accel, rpy, accel);
}

void imu_get_gyro_derotated(float *gyro) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	ATTITUDE_INFO att = {
		.q0 = snap.q0,
		.q1 = snap.q1,
		.q2 = snap.q2,
		.q3 = snap.q3,
	};
	float rpy[3];
	ahrs_get_roll_pitch_yaw(rpy, &att);
	imu_derotate_with_rpy(snap.gyro, rpy, gyro);
}

void imu_get_quaternions(float *q) {
	imu_snapshot_t snap;
	imu_read_snapshot(&snap);
	q[0] = snap.q0;
	q[1] = snap.q1;
	q[2] = snap.q2;
	q[3] = snap.q3;
}

void imu_get_calibration(float yaw, float *imu_cal) {
	// Backup current settings
	float backup_sample_rate = m_settings.sample_rate_hz;
	AHRS_MODE backup_ahrs_mode = m_settings.mode;
	float backup_roll = m_settings.rot_roll;
	float backup_pitch = m_settings.rot_pitch;
	float backup_yaw = m_settings.rot_yaw;
	float backup_accel_offset_x = m_settings.accel_offsets[0];
	float backup_accel_offset_y = m_settings.accel_offsets[1];
	float backup_accel_offset_z = m_settings.accel_offsets[2];
	float backup_gyro_offset_x = m_settings.gyro_offsets[0];
	float backup_gyro_offset_y = m_settings.gyro_offsets[1];
	float backup_gyro_offset_z = m_settings.gyro_offsets[2];

	// Override settings
	m_settings.sample_rate_hz = 1000;
	m_settings.mode = AHRS_MODE_MADGWICK;
	ahrs_update_all_parameters(&m_att, 1.0, 10.0, 0.0, 2.0);
	m_settings.rot_roll = 0;
	m_settings.rot_pitch = 0;
	m_settings.rot_yaw = 0;
	m_settings.accel_offsets[0] = 0;
	m_settings.accel_offsets[1] = 0;
	m_settings.accel_offsets[2] = 0;
	m_settings.gyro_offsets[0] = 0;
	m_settings.gyro_offsets[1] = 0;
	m_settings.gyro_offsets[2] = 0;

	// Sample gyro for offsets
	float original_gyro_offsets[3] = {0, 0, 0};
	for (int i = 0; i < 1000; i++) {
		float gyro[3];
		imu_get_gyro(gyro);
		original_gyro_offsets[0] += gyro[0];
		original_gyro_offsets[1] += gyro[1];
		original_gyro_offsets[2] += gyro[2];
		chThdSleepMilliseconds(1);
	}
	original_gyro_offsets[0] /= 1000;
	original_gyro_offsets[1] /= 1000;
	original_gyro_offsets[2] /= 1000;

	// Set gyro offsets
	m_settings.gyro_offsets[0] = original_gyro_offsets[0];
	m_settings.gyro_offsets[1] = original_gyro_offsets[1];
	m_settings.gyro_offsets[2] = original_gyro_offsets[2];

	// Reset AHRS and wait 1.5 seconds (for AHRS to settle now that gyro is calibrated)
	ahrs_init_attitude_info(&m_att);
	chThdSleepMilliseconds(1500);

	// Sample roll
	float roll_sample = 0;
	for (int i = 0; i < 250; i++) {
		roll_sample += imu_get_roll();
		chThdSleepMilliseconds(1);
	}
	roll_sample = roll_sample / 250;

	// Set roll rotations to level out roll axis
	m_settings.rot_roll = -RAD2DEG_f(roll_sample);

	// Rotate gyro offsets to match new IMU orientation
	float rotation1[3] = {DEG2RAD_f(m_settings.rot_roll), DEG2RAD_f(m_settings.rot_pitch), DEG2RAD_f(m_settings.rot_yaw)};
	utils_rotate_vector3(original_gyro_offsets, rotation1, m_settings.gyro_offsets, false);

	// Reset AHRS and wait 1.5 seconds (for AHRS to settle now that pitch is calibrated)
	ahrs_init_attitude_info(&m_att);
	chThdSleepMilliseconds(1500);

	// Sample pitch
	float pitch_sample = 0;
	for (int i = 0; i < 250; i++) {
		pitch_sample += imu_get_pitch();
		chThdSleepMilliseconds(1);
	}
	pitch_sample = pitch_sample / 250;

	// Set pitch rotation to level out pitch axis
	m_settings.rot_pitch = RAD2DEG_f(pitch_sample);

	// Rotate imu offsets to match
	float rotation2[3] = {DEG2RAD_f(m_settings.rot_roll), DEG2RAD_f(m_settings.rot_pitch), DEG2RAD_f(m_settings.rot_yaw)};
	utils_rotate_vector3(original_gyro_offsets, rotation2, m_settings.gyro_offsets, false);

	// Set yaw rotations to match user input
	m_settings.rot_yaw = yaw;

	// Rotate gyro offsets to match new IMU orientation
	float rotation3[3] = {DEG2RAD_f(m_settings.rot_roll), DEG2RAD_f(m_settings.rot_pitch), DEG2RAD_f(m_settings.rot_yaw)};
	utils_rotate_vector3(original_gyro_offsets, rotation3, m_settings.gyro_offsets, false);

	// Note to future person interested in calibration:
	// This is where accel calibration should go, because at this point the values should be 0,0,1
	// All the IMU units I've tested haven't needed significant accel correction, so I've skipped it.
	// I'm worried that blindly setting them to 0,0,1 may do more harm that good (need more testing).

	// Return calibration
	imu_cal[0] = m_settings.rot_roll;
	imu_cal[1] = m_settings.rot_pitch;
	imu_cal[2] = m_settings.rot_yaw;
	imu_cal[3] = m_settings.accel_offsets[0];
	imu_cal[4] = m_settings.accel_offsets[1];
	imu_cal[5] = m_settings.accel_offsets[2];
	imu_cal[6] = m_settings.gyro_offsets[0];
	imu_cal[7] = m_settings.gyro_offsets[1];
	imu_cal[8] = m_settings.gyro_offsets[2];

	// Restore settings
	m_settings.sample_rate_hz = backup_sample_rate;
	m_settings.mode = backup_ahrs_mode;
	ahrs_update_all_parameters(
			&m_att,
			m_settings.accel_confidence_decay,
			m_settings.mahony_kp,
			m_settings.mahony_ki,
			m_settings.madgwick_beta);
	m_settings.rot_roll = backup_roll;
	m_settings.rot_pitch = backup_pitch;
	m_settings.rot_yaw = backup_yaw;
	m_settings.accel_offsets[0] = backup_accel_offset_x;
	m_settings.accel_offsets[1] = backup_accel_offset_y;
	m_settings.accel_offsets[2] = backup_accel_offset_z;
	m_settings.gyro_offsets[0] = backup_gyro_offset_x;
	m_settings.gyro_offsets[1] = backup_gyro_offset_y;
	m_settings.gyro_offsets[2] = backup_gyro_offset_z;

	ahrs_init_attitude_info(&m_att);
	FusionAhrsReinitialise(&m_fusionAhrs);
}

/*
 * Set the yaw-component of the IMU state. Currently only works for the fusion filter.
 */
void imu_set_yaw(float yaw_deg) {
	FusionAhrsSetYaw(&m_fusionAhrs, yaw_deg);
}

void imu_set_read_callback(void (*func)(float *acc, float *gyro, float *mag, float dt)) {
	__atomic_store_n(&m_read_callback, func, __ATOMIC_RELEASE);
}

static void imu_read_callback(float *accel, float *gyro, float *mag, float dt) {
	// Once seeded, the high-gain init window only needs to smooth out seed noise
	// and sensor turn-on; 1000 ms is the fallback if no plausible accel arrives.
	systime_t window_ms = m_att_seeded ? 200 : 1000;
	bool ready = __atomic_load_n(&imu_ready, __ATOMIC_RELAXED);
	if (!ready && ST2MS(chVTGetSystemTimeX() - init_time) > window_ms) {
		ahrs_update_all_parameters(
				&m_att,
				m_settings.accel_confidence_decay,
				m_settings.mahony_kp,
				m_settings.mahony_ki,
				m_settings.madgwick_beta);

		FusionAhrsSetGain(&m_fusionAhrs, m_settings.madgwick_beta);
		FusionAhrsSetAccConfDecay(&m_fusionAhrs, m_settings.accel_confidence_decay);

		__atomic_store_n(&imu_ready, true, __ATOMIC_RELEASE);
		ready = true;
	}

#ifdef IMU_CUSTOM_FUNC
	IMU_CUSTOM_FUNC;
#endif // IMU_CUSTOM_FUNC

#ifdef IMU_ROT_Y_270
	float a2_old = accel[2];
	float g2_old = gyro[2];
	float m2_old = mag[2];
	accel[2] = accel[0];
	accel[0] = -a2_old;
	gyro[2] = gyro[0];
	gyro[0] = -g2_old;
	mag[2] = mag[0];
	mag[0] = -m2_old;
#endif

#ifdef IMU_FLIP
	accel[0] *= -1.0;
	accel[2] *= -1.0;
	gyro[0] *= -1.0;
	gyro[2] *= -1.0;
	mag[0] *= -1.0;
	mag[2] *= -1.0;
#endif

#ifdef IMU_ROT_180
	accel[0] *= -1.0;
	accel[1] *= -1.0;
	gyro[0] *= -1.0;
	gyro[1] *= -1.0;
	mag[0] *= -1.0;
	mag[1] *= -1.0;
#endif

#ifdef IMU_ROT_90
	float a0_old = accel[0];
	float g0_old = gyro[0];
	float m0_old = mag[0];
	accel[0] = accel[1];
	accel[1] = -a0_old;
	gyro[0] = gyro[1];
	gyro[1] = -g0_old;
	mag[0] = mag[1];
	mag[1] = -m0_old;
#endif

#ifdef IMU_ROT_270
	float a0_old = accel[0];
	float g0_old = gyro[0];
	float m0_old = mag[0];
	accel[0] = -accel[1];
	accel[1] = a0_old;
	gyro[0] = -gyro[1];
	gyro[1] = g0_old;
	mag[0] = -mag[1];
	mag[1] = m0_old;
#endif

	// Rotate axes (ZYX) into local buffers so readers never observe intermediate stages.

	float s1 = sinf(DEG2RAD_f(m_settings.rot_yaw));
	float c1 = cosf(DEG2RAD_f(m_settings.rot_yaw));
	float s2 = sinf(DEG2RAD_f(m_settings.rot_pitch));
	float c2 = cosf(DEG2RAD_f(m_settings.rot_pitch));
	float s3 = sinf(DEG2RAD_f(m_settings.rot_roll));
	float c3 = cosf(DEG2RAD_f(m_settings.rot_roll));

	float m11 = c1 * c2;	float m12 = c1 * s2 * s3 - c3 * s1;	float m13 = s1 * s3 + c1 * c3 * s2;
	float m21 = c2 * s1;	float m22 = c1 * c3 + s1 * s2 * s3;	float m23 = c3 * s1 * s2 - c1 * s3;
	float m31 = -s2; 		float m32 = c2 * s3;				float m33 = c2 * c3;

	float accel_f[3];
	accel_f[0] = accel[0] * m11 + accel[1] * m12 + accel[2] * m13;
	accel_f[1] = accel[0] * m21 + accel[1] * m22 + accel[2] * m23;
	accel_f[2] = accel[0] * m31 + accel[1] * m32 + accel[2] * m33;

	float gyro_f[3];
	gyro_f[0] = gyro[0] * m11 + gyro[1] * m12 + gyro[2] * m13;
	gyro_f[1] = gyro[0] * m21 + gyro[1] * m22 + gyro[2] * m23;
	gyro_f[2] = gyro[0] * m31 + gyro[1] * m32 + gyro[2] * m33;

	float mag_f[3];
	mag_f[0] = mag[0] * m11 + mag[1] * m12 + mag[2] * m13;
	mag_f[1] = mag[0] * m21 + mag[1] * m22 + mag[2] * m23;
	mag_f[2] = mag[0] * m31 + mag[1] * m32 + mag[2] * m33;

	// Accelerometer and Gyro offset compensation and estimation
	for (int i = 0; i < 3; i++) {
		accel_f[i] -= m_settings.accel_offsets[i];
		gyro_f[i] -= m_settings.gyro_offsets[i];
	}

	// Seed the attitude from gravity instead of converging from identity.
	if (!m_att_seeded && !ready) {
		float mag_sq = SQ(accel_f[0]) + SQ(accel_f[1]) + SQ(accel_f[2]);
		if (mag_sq > SQ(0.7) && mag_sq < SQ(1.3)) {
			biquad_seed(&acc_x_biquad, accel_f[0]);
			biquad_seed(&acc_y_biquad, accel_f[1]);
			biquad_seed(&acc_z_biquad, accel_f[2]);
			ahrs_update_initial_orientation(accel_f, mag_f, &m_att);
			m_fusionAhrs.quaternion.element.w = m_att.q0;
			m_fusionAhrs.quaternion.element.x = m_att.q1;
			m_fusionAhrs.quaternion.element.y = m_att.q2;
			m_fusionAhrs.quaternion.element.z = m_att.q3;
			m_att_seeded = true;
			init_time = chVTGetSystemTimeX();
		}
	}

	// Apply filters
	if (m_settings.accel_lowpass_filter_x > 0.0f) {
		accel_f[0] = biquad_process(&acc_x_biquad, accel_f[0]);
	}
	if (m_settings.accel_lowpass_filter_y > 0.0f) {
		accel_f[1] = biquad_process(&acc_y_biquad, accel_f[1]);
	}
	if (m_settings.accel_lowpass_filter_z > 0.0f) {
		accel_f[2] = biquad_process(&acc_z_biquad, accel_f[2]);
	}
	if (m_settings.gyro_lowpass_filter > 0.0f) {
		gyro_f[0] = biquad_process(&gyro_x_biquad, gyro_f[0]);
		gyro_f[1] = biquad_process(&gyro_y_biquad, gyro_f[1]);
		gyro_f[2] = biquad_process(&gyro_z_biquad, gyro_f[2]);
	}

	float gyro_rad[3];
	gyro_rad[0] = DEG2RAD_f(gyro_f[0]);
	gyro_rad[1] = DEG2RAD_f(gyro_f[1]);
	gyro_rad[2] = DEG2RAD_f(gyro_f[2]);

	switch (m_settings.mode) {
		case AHRS_MODE_MADGWICK:
			ahrs_update_madgwick_imu(gyro_rad, accel_f, dt, &m_att);
			break;
		case AHRS_MODE_MAHONY:
			ahrs_update_mahony_imu(gyro_rad, accel_f, dt, &m_att);
			break;
		case AHRS_MODE_MADGWICK_FUSION: {
			FusionVector3 calibratedGyroscope = {
					.axis.x = gyro_f[0],
					.axis.y = gyro_f[1],
					.axis.z = gyro_f[2],
			};
			FusionVector3 calibratedAccelerometer = {
					.axis.x = accel_f[0],
					.axis.y = accel_f[1],
					.axis.z = accel_f[2],
			};
			FusionAhrsUpdateWithoutMagnetometer(&m_fusionAhrs, calibratedGyroscope, calibratedAccelerometer, dt);
			m_att.q0 = m_fusionAhrs.quaternion.element.w;
			m_att.q1 = m_fusionAhrs.quaternion.element.x;
			m_att.q2 = m_fusionAhrs.quaternion.element.y;
			m_att.q3 = m_fusionAhrs.quaternion.element.z;
		} break;
	}

	imu_publish_snapshot(&m_att, accel_f, gyro_f, mag_f);

	void (*cb)(float *acc, float *gyro, float *mag, float dt) =
		__atomic_load_n(&m_read_callback, __ATOMIC_ACQUIRE);
	if (cb) {
		cb(accel_f, gyro_rad, mag_f, dt);
	}
}
