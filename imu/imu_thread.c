/*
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

#include "imu_thread.h"
#include "drdy.h"
#include "ch.h"
#include "terminal.h"
#include "commands.h"
#include "timer.h"
#include "utils_math.h"

#include <stdio.h>
#include <string.h>

// In DRDY mode, fall back to a timed read after this many sample periods
// without a data-ready edge, so a missed edge or an unwired pin can't stall
// the loop.
#define DRDY_TIMEOUT_PERIODS 2

#define DRDY_STARTUP_TIMEOUT_MS 200

// Reads on a dead bus can still "succeed" while returning constant data. A
// live MEMS chip always has noise, so treat this many consecutive
// bit-identical samples as a dead bus. The limit has enough headroom over the
// short duplicate runs of a poll transiently outrunning the ODR.
#define FROZEN_SAMPLES_LIMIT 32

// Wall-time window for measuring delivered sample rate.
#define RATE_WINDOW_S 0.5f

static THD_FUNCTION(thread_func, arg);

static stkalign_t m_wa[THD_WORKING_AREA_SIZE(1536) / sizeof(stkalign_t)];
static MUTEX_DECL(m_dev_mtx);
static thread_t *m_thd = NULL;
static imu_device_t *m_dev = NULL;
static bool m_dev_ready = false;
static drdy_t *m_drdy = NULL;
static uint32_t m_read_fails;
static uint32_t m_frozen_streak;
static uint32_t m_overruns;
static uint32_t m_dt_clamps;
static float m_actual_rate_hz;
static bool m_rate_valid;
static float m_avg_work_s;
static float m_max_work_s;
static float m_prev_sample[6];
static bool m_drdy_active = false;
static void (*m_cb)(float *accel, float *gyro, float *mag, float dt);
static bool m_cmds_registered = false;

static void terminal_read_reg(int argc, const char **argv) {
	if (argc != 2) {
		commands_printf("This command requires one argument.");
		return;
	}

	int reg = -1;
	sscanf(argv[1], "%i", &reg); // %i auto-detects base: 0x.. hex, else decimal
	if (reg < 0 || reg > 0xFF) {
		commands_printf("Invalid argument(s).");
		return;
	}

	uint8_t val = 0;
	bool active = false;
	bool ok = false;

	chMtxLock(&m_dev_mtx);
	if (m_dev && m_dev_ready) {
		active = true;
		ok = transport_read_reg(m_dev->transport, m_dev->dev_addr, reg, &val, 1);
	}
	chMtxUnlock(&m_dev_mtx);

	if (!active) {
		commands_printf("No active IMU.");
		return;
	}

	if (ok) {
		char bl[9];
		utils_byte_to_binary(val, bl);
		commands_printf("Reg 0x%02x: 0x%02x (0b%s)", reg, val, bl);
	} else {
		commands_printf("Read failed.");
	}
}

static void terminal_status(int argc, const char **argv) {
	(void)argc;
	(void)argv;

	chMtxLock(&m_dev_mtx);
	if (!m_dev || !m_dev_ready) {
		chMtxUnlock(&m_dev_mtx);
		commands_printf("No active IMU.");
		return;
	}

	const char *model = m_dev->interface->name;
	const char *variant = m_dev->variant;
	const char *transport_name = m_dev->transport->interface->name;
	uint16_t sample_rate_hz = m_dev->sample_rate_hz;
	uint32_t read_fails;
	uint32_t frozen_streak;
	uint32_t overruns;
	uint32_t dt_clamps;
	float actual_hz;
	bool rate_valid;
	float avg_work_s;
	float max_work_s;
	chSysLock();
	read_fails = m_read_fails;
	frozen_streak = m_frozen_streak;
	overruns = m_overruns;
	dt_clamps = m_dt_clamps;
	actual_hz = m_actual_rate_hz;
	rate_valid = m_rate_valid;
	avg_work_s = m_avg_work_s;
	max_work_s = m_max_work_s;
	chSysUnlock();
	bool drdy_active = m_drdy_active && m_drdy != NULL;
	uint32_t drdy_ints = drdy_active ? drdy_interrupt_count(m_drdy) : 0;
	uint32_t drdy_timeouts = drdy_active ? drdy_timeout_count(m_drdy) : 0;

	const char *running = m_thd ? "yes" : "no";
	if (m_thd && frozen_streak >= FROZEN_SAMPLES_LIMIT) {
		running = "frozen";
	}
	chMtxUnlock(&m_dev_mtx);

	commands_printf("Model         : %s", model);
	if (variant) {
		commands_printf("Variant       : %s", variant);
	}

	bool degraded = rate_valid && (actual_hz < (float)sample_rate_hz * 0.90f);

	commands_printf(
			"Transport     : %s\n"
			"Running       : %s",
			transport_name,
			running);
	if (rate_valid) {
		commands_printf("Sample Rate   : %d Hz (actual: %.1f Hz%s)",
				sample_rate_hz,
				(double)actual_hz,
				degraded ? " DEGRADED" : "");
	} else {
		commands_printf("Sample Rate   : %d Hz", sample_rate_hz);
	}
	if (max_work_s > 0.0f) {
		commands_printf("Sample work   : avg %u us, max %u us (read+cb)",
				(unsigned)(avg_work_s * 1e6f + 0.5f),
				(unsigned)(max_work_s * 1e6f + 0.5f));
	}
	commands_printf("Read fails    : %u", read_fails);

	if (drdy_active) {
		commands_printf(
				"DRDY ints     : %u\n"
				"DRDY timeouts : %u",
				drdy_ints,
				drdy_timeouts);
	} else {
		commands_printf("Overruns      : %u", overruns);
	}
	if (dt_clamps > 0U) {
		commands_printf("dt clamps     : %u", dt_clamps);
	}
}

// The timed loop period, rounded down to whole ticks so the rate is at least the requested one.
static systime_t loop_interval(uint16_t rate_hz) {
	return MAX(CH_CFG_ST_FREQUENCY / rate_hz, 1);
}

void imu_thread_set_device(imu_device_t *dev, uint16_t rate_hz, drdy_t *drdy) {
	chMtxLock(&m_dev_mtx);
	m_dev = dev;
	m_dev_ready = false;
	m_drdy = drdy;
	chSysLock();
	m_read_fails = 0;
	m_frozen_streak = 0;
	m_overruns = 0;
	m_dt_clamps = 0;
	m_actual_rate_hz = 0.0f;
	m_rate_valid = false;
	m_avg_work_s = 0.0f;
	m_max_work_s = 0.0f;
	chSysUnlock();

	// Interrupt mode only when both a DRDY pin is wired to this device and the device can
	// route its data-ready to it; otherwise the timed loop runs and the pin stays unused.
	// Resolved here (before configure()) so the device's configure() can adapt its
	// ODR/filter setup.
	dev->use_drdy = drdy != NULL && dev->interface->enable_drdy_output != NULL;

	// In DRDY mode this is the requested rate, which configure() replaces with the ODR it programs.
	dev->sample_rate_hz = dev->use_drdy ? rate_hz : CH_CFG_ST_FREQUENCY / loop_interval(rate_hz);

	if (!m_cmds_registered) {
		terminal_register_command_callback(
				"imu_read_reg",
				"Read a register of the active IMU",
				"[reg]",
				terminal_read_reg);
		terminal_register_command_callback(
				"imu_status",
				"Print status of the active IMU",
				0,
				terminal_status);
		m_cmds_registered = true;
	}
	chMtxUnlock(&m_dev_mtx);
}

void imu_thread_start(void (*cb)(float *accel, float *gyro, float *mag, float dt)) {
	chMtxLock(&m_dev_mtx);
	m_cb = cb;

	m_drdy_active = m_dev->use_drdy;
	if (m_drdy_active) {
		drdy_init(m_drdy);
		m_dev->interface->enable_drdy_output(m_dev, true);
	}

	// Run above NORMALPRIO threads and the CAN read thread (NORMALPRIO + 1) when the
	// transport allows it (is not CPU-heavy).
	tprio_t prio = m_dev->transport->interface->cpu_bound ? NORMALPRIO : NORMALPRIO + 2;
	m_dev_ready = true;
	thread_t *thd = chThdCreateStatic(m_wa, sizeof(m_wa), prio, thread_func, NULL);
	chSysLock();
	m_thd = thd;
	chSysUnlock();
	chMtxUnlock(&m_dev_mtx);
}

bool imu_thread_is_current(void) {
	syssts_t sts = chSysGetStatusAndLockX();
	bool is_cur = (m_thd != NULL && m_thd == chThdGetSelfX());
	chSysRestoreStatusX(sts);
	return is_cur;
}

void imu_thread_stop(void) {
	chMtxLock(&m_dev_mtx);
	m_dev_ready = false;
	chSysLock();
	thread_t *thd = m_thd;
	if (thd == chThdGetSelfX()) {
		chSysUnlock();
		chMtxUnlock(&m_dev_mtx);
		return;
	}
	m_thd = NULL;
	chSysUnlock();
	if (thd) {
		chThdTerminate(thd);
		if (m_drdy_active) {
			drdy_signal(m_drdy); // unblock a DRDY wait so the thread sees the terminate flag
		}
	}
	chMtxUnlock(&m_dev_mtx);

	if (thd) {
		chThdWait(thd);
	}

	chMtxLock(&m_dev_mtx);
	if (m_dev && m_drdy_active) {
		m_dev->interface->enable_drdy_output(m_dev, false);
		drdy_deinit(m_drdy);
	}

	m_dev = NULL;
	m_dev_ready = false;
	m_drdy = NULL;
	m_drdy_active = false;
	chMtxUnlock(&m_dev_mtx);
}

static void update_rate_window(uint32_t now_ts, bool delivered,
		bool *win_started, uint32_t *win_start_ts, uint32_t *win_delivered) {
	if (!*win_started) {
		*win_start_ts = now_ts;
		*win_started = true;
		return;
	}
	if (delivered) {
		(*win_delivered)++;
	}
	float elapsed = timer_calc_diff(*win_start_ts, now_ts);
	if (elapsed >= RATE_WINDOW_S) {
		float rate = (float)(*win_delivered) / elapsed;
		chSysLock();
		m_actual_rate_hz = rate;
		m_rate_valid = true;
		chSysUnlock();
		*win_start_ts = now_ts;
		*win_delivered = 0;
	}
}

static THD_FUNCTION(thread_func, arg) {
	(void)arg;
	chRegSetThreadName("IMU");

	const systime_t period = US2ST(1000000 / m_dev->sample_rate_hz);
	const systime_t interval = loop_interval(m_dev->sample_rate_hz);
	const float nominal_dt = 1.0f / m_dev->sample_rate_hz;
	const float max_dt = (DRDY_TIMEOUT_PERIODS + 1) * nominal_dt;

	uint32_t last_ts = timer_time_now();
	systime_t deadline = chVTGetSystemTimeX();
	bool first_sample = true;
	bool first_drdy = true;

	bool win_started = false;
	uint32_t win_start_ts = 0;
	uint32_t win_delivered = 0;
	float avg_work_s = 0.0f;
	float max_work_s = 0.0f;

	while (!chThdShouldTerminateX()) {
		uint32_t ts = 0;
		bool drdy = false;
		if (m_drdy_active) {
			systime_t timeout = DRDY_TIMEOUT_PERIODS * period;
			if (first_drdy) {
				timeout += MS2ST(DRDY_STARTUP_TIMEOUT_MS);
				first_drdy = false;
			}
			drdy = drdy_wait(m_drdy, timeout, &ts);
			if (chThdShouldTerminateX()) {
				break;
			}
		}

		if (!drdy) {
			ts = timer_time_now();
		}
		uint32_t work_start = drdy ? timer_time_now() : ts;
		if (first_sample && !m_drdy_active) {
			deadline = chVTGetSystemTimeX();
		}

		float accel[3], gyro[3], mag[3];
		bool read_ok = false;
		bool frozen = false;
		uint32_t frozen_streak = m_frozen_streak;

		chMtxLock(&m_dev_mtx);
		read_ok = m_dev->interface->read_sample(m_dev, accel, gyro, mag);
		if (!read_ok) {
			chSysLock();
			m_read_fails++;
			chSysUnlock();
			if (m_dev->interface->on_read_fail) {
				m_dev->interface->on_read_fail(m_dev);
			}
		} else {
			// Detect a dead bus by a run of bit-identical samples and stop calling the
			// callback until it changes again (mag is left out of the comparison).
			if (memcmp(m_prev_sample, accel, sizeof(accel)) == 0 &&
					memcmp(m_prev_sample + 3, gyro, sizeof(gyro)) == 0) {
				if (frozen_streak < FROZEN_SAMPLES_LIMIT) {
					frozen_streak++;
				}
			} else {
				frozen_streak = 0;
				memcpy(m_prev_sample, accel, sizeof(accel));
				memcpy(m_prev_sample + 3, gyro, sizeof(gyro));
			}
			frozen = frozen_streak >= FROZEN_SAMPLES_LIMIT;
		}
		chMtxUnlock(&m_dev_mtx);

		if (!read_ok) {
			// Reset stream continuity so recovery uses nominal dt rather than
			// integrating the entire failure outage.
			first_sample = true;
			uint32_t fail_ts = timer_time_now();
			last_ts = fail_ts;
			update_rate_window(fail_ts, false, &win_started, &win_start_ts, &win_delivered);
			// Always yield at least a tick so a lightweight on_read_fail can't busy-spin.
			chThdSleep(1);
			continue;
		}

		if (frozen) {
			first_sample = true;
			last_ts = ts;
		} else {
			// An edge stamp can be older than the previous iteration's timeout-fallback stamp
			// (edge fired right after the timeout expired), keep dt from wrapping to negative.
			if (!first_sample && (int32_t)(ts - last_ts) <= 0) {
				ts = timer_time_now();
			}

			if (m_cb) {
				float dt = first_sample ? nominal_dt : timer_calc_diff(last_ts, ts);
				if (dt > max_dt) {
					dt = max_dt;
					chSysLock();
					m_dt_clamps++;
					chSysUnlock();
				}
				m_cb(accel, gyro, mag, dt);
			}
			first_sample = false;
			last_ts = ts;
		}

		uint32_t work_end = timer_time_now();
		float work_s = timer_calc_diff(work_start, work_end);
		if (work_s >= 0.0f) {
			if (avg_work_s == 0.0f) {
				avg_work_s = work_s;
			} else {
				avg_work_s += 0.02f * (work_s - avg_work_s);
			}
			if (work_s > max_work_s) {
				max_work_s = work_s;
			}
		}
		update_rate_window(work_end, !frozen, &win_started, &win_start_ts, &win_delivered);

		chSysLock();
		m_frozen_streak = frozen_streak;
		m_avg_work_s = avg_work_s;
		m_max_work_s = max_work_s;
		chSysUnlock();
		// In DRDY mode the next edge wakes the loop, we only sleep in timed mode
		if (!m_drdy_active) {
			systime_t now = chVTGetSystemTimeX();
			deadline += interval;
			systime_t remaining = deadline - now;
			if (remaining == 0 || remaining > interval) {
				// Too late for this deadline, restart the schedule
				chSysLock();
				m_overruns++;
				chSysUnlock();
				deadline = now + 1;
				remaining = 1;
			}
			chThdSleep(remaining);
		}
	}
}
