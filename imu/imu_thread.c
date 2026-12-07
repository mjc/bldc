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

// Reads on a dead bus can still "succeed" while returning constant data. A
// live MEMS chip always has noise, so treat this many consecutive
// bit-identical samples as a dead bus. The limit has enough headroom over the
// short duplicate runs of a poll transiently outrunning the ODR.
#define FROZEN_SAMPLES_LIMIT 32

// Threshold-triggered headroom guard for elevated (non-cpu_bound) IMU threads.
// Over each 1 ms window, require non-DMA waits to accumulate both >= 100 us of
// elapsed wait time and >= 1 SysTick edge (so phase-locked waits between ticks
// cannot prevent ChibiOS from advancing lower-priority quanta). If either
// threshold is missed, sleep 2 ticks (100-200 us, >= 1 full SysTick). This is
// a lightweight heuristic, not a hard CPU reservation: worst-case latency is
// bounded below by single-callback execution time, and both elapsed wait time
// and SysTick counts can include ISR preemption during waits.
#define HEADROOM_WINDOW_MS 1U
#define HEADROOM_MIN_IDLE_S 0.0001f
#define HEADROOM_MIN_IDLE_TICKS 1U
#define HEADROOM_YIELD_TICKS 2U

static THD_FUNCTION(thread_func, arg);

static stkalign_t m_wa[THD_WORKING_AREA_SIZE(1024) / sizeof(stkalign_t)];
static thread_t *m_thd = NULL;
static imu_device_t *m_dev;
static drdy_t *m_drdy;
static volatile uint32_t m_read_fails;
static volatile uint32_t m_frozen_streak;
static volatile uint32_t m_headroom_yields;
static float m_prev_sample[6];
static bool m_drdy_active = false;
static void (*m_cb)(float *accel, float *gyro, float *mag, float dt);
static bool m_cmds_registered = false;

static void terminal_read_reg(int argc, const char **argv) {
	if (argc != 2) {
		commands_printf("This command requires one argument.");
		return;
	}

	if (!m_dev) {
		commands_printf("No active IMU.");
		return;
	}

	int reg = -1;
	sscanf(argv[1], "%i", &reg); // %i auto-detects base: 0x.. hex, else decimal
	if (reg < 0 || reg > 0xFF) {
		commands_printf("Invalid argument(s).");
		return;
	}

	uint8_t val = 0;
	if (transport_read_reg(m_dev->transport, m_dev->dev_addr, reg, &val, 1)) {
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

	if (!m_dev) {
		commands_printf("No active IMU.");
		return;
	}

	commands_printf("Model         : %s", m_dev->interface->name);
	if (m_dev->variant) {
		commands_printf("Variant       : %s", m_dev->variant);
	}
	const char *running = m_thd ? "yes" : "no";
	if (m_thd && m_frozen_streak >= FROZEN_SAMPLES_LIMIT) {
		running = "frozen";
	}

	commands_printf(
			"Transport     : %s\n"
			"Running       : %s\n"
			"Sample Rate   : %d Hz\n"
			"Read fails    : %u",
			m_dev->transport->interface->name,
			running,
			m_dev->sample_rate_hz,
			m_read_fails);

	if (m_drdy_active) {
		commands_printf(
				"DRDY ints     : %u\n"
				"DRDY timeouts : %u\n",
				drdy_interrupt_count(m_drdy),
				drdy_timeout_count(m_drdy));
	}
	if (!m_dev->transport->interface->cpu_bound) {
		commands_printf("Headroom ylds : %u", m_headroom_yields);
	}
}

// The timed loop period, rounded down to whole ticks so the rate is at least the requested one.
static systime_t loop_interval(uint16_t rate_hz) {
	return MAX(CH_CFG_ST_FREQUENCY / rate_hz, 1);
}

void imu_thread_set_device(imu_device_t *dev, uint16_t rate_hz, drdy_t *drdy) {
	m_dev = dev;
	m_drdy = drdy;
	m_read_fails = 0;
	m_frozen_streak = 0;
	m_headroom_yields = 0;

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
}

void imu_thread_start(void (*cb)(float *accel, float *gyro, float *mag, float dt)) {
	m_cb = cb;

	m_drdy_active = m_dev->use_drdy;
	if (m_drdy_active) {
		drdy_init(m_drdy);
		m_dev->interface->enable_drdy_output(m_dev, true);
	}

	// Run above NORMALPRIO threads, CAN read (NORMALPRIO + 1), and timeout_thread
	// (NORMALPRIO + 2) when the transport allows it (is not CPU-heavy).
	tprio_t prio = m_dev->transport->interface->cpu_bound ? NORMALPRIO : NORMALPRIO + 3;
	m_thd = chThdCreateStatic(m_wa, sizeof(m_wa), prio, thread_func, NULL);
}

void imu_thread_stop(void) {
	if (m_thd) {
		chThdTerminate(m_thd);
		if (m_drdy_active) {
			drdy_signal(m_drdy); // unblock a DRDY wait so the thread sees the terminate flag
		}
		chThdWait(m_thd);
		m_thd = NULL;
	}

	if (m_dev && m_drdy_active) {
		m_dev->interface->enable_drdy_output(m_dev, false);
		drdy_deinit(m_drdy);
	}

	m_dev = NULL;
	m_drdy = NULL;
	m_drdy_active = false;
}

static bool maybe_yield_headroom(
		bool elevated, systime_t *window_start, float *idle_s, uint32_t *idle_ticks) {
	if (!elevated) {
		return false;
	}
	if (chVTTimeElapsedSinceX(*window_start) < MS2ST(HEADROOM_WINDOW_MS)) {
		return false;
	}
	bool yielded = false;
	if (*idle_s < HEADROOM_MIN_IDLE_S || *idle_ticks < HEADROOM_MIN_IDLE_TICKS) {
		chThdSleep(HEADROOM_YIELD_TICKS);
		m_headroom_yields++;
		yielded = true;
	}
	*window_start = chVTGetSystemTimeX();
	*idle_s = 0.0f;
	*idle_ticks = 0;
	return yielded;
}

static THD_FUNCTION(thread_func, arg) {
	(void)arg;
	chRegSetThreadName("IMU");

	const systime_t period = US2ST(1000000 / m_dev->sample_rate_hz);
	const systime_t interval = loop_interval(m_dev->sample_rate_hz);
	const bool elevated = !m_dev->transport->interface->cpu_bound;

	uint32_t last_ts = timer_time_now();
	uint32_t yield_end_ts = 0;
	bool after_yield = false;
	systime_t deadline = chVTGetSystemTimeX();
	systime_t window_start = deadline;
	float idle_s = 0.0f;
	uint32_t idle_ticks = 0;
	bool first_sample = true;

	while (!chThdShouldTerminateX()) {
		bool drdy = false;
		if (m_drdy_active) {
			uint32_t wait_start = timer_time_now();
			systime_t wait_start_st = chVTGetSystemTimeX();
			drdy = drdy_wait(m_drdy, DRDY_TIMEOUT_PERIODS * period);
			idle_s += timer_calc_diff(wait_start, timer_time_now());
			idle_ticks += chVTTimeElapsedSinceX(wait_start_st);
			if (chThdShouldTerminateX()) {
				break;
			}
		}

		uint32_t ts = drdy ? drdy_timestamp(m_drdy) : timer_time_now();
		// If a latched DRDY edge fired before/during a forced headroom yield, the
		// registers read now hold the latest overwritten sample, not that older edge.
		if (after_yield) {
			if (drdy && (int32_t)(ts - yield_end_ts) < 0) {
				ts = timer_time_now();
			}
			after_yield = false;
		}

		float accel[3], gyro[3], mag[3];
		if (!m_dev->interface->read_sample(m_dev, accel, gyro, mag)) {
			m_read_fails++;
			if (m_dev->interface->on_read_fail) {
				m_dev->interface->on_read_fail(m_dev);
			}
			// Yield across full SysTicks so a lightweight on_read_fail can't busy-spin.
			uint32_t sleep_start = timer_time_now();
			systime_t sleep_start_st = chVTGetSystemTimeX();
			chThdSleep(HEADROOM_YIELD_TICKS);
			idle_s += timer_calc_diff(sleep_start, timer_time_now());
			idle_ticks += chVTTimeElapsedSinceX(sleep_start_st);
			maybe_yield_headroom(elevated, &window_start, &idle_s, &idle_ticks);
			continue;
		}

		// Detect a dead bus by a run of bit-identical samples and calling the
		// callback until it changes again (mag is left out of the comparison).
		if (memcmp(m_prev_sample, accel, sizeof(accel)) == 0 &&
				memcmp(m_prev_sample + 3, gyro, sizeof(gyro)) == 0) {
			if (m_frozen_streak < FROZEN_SAMPLES_LIMIT) {
				m_frozen_streak++;
			}
		} else {
			m_frozen_streak = 0;
			memcpy(m_prev_sample, accel, sizeof(accel));
			memcpy(m_prev_sample + 3, gyro, sizeof(gyro));
		}
		bool frozen = m_frozen_streak >= FROZEN_SAMPLES_LIMIT;

		// An edge stamp can be older than the previous iteration's timeout-fallback stamp
		// (edge fired right after the timeout expired), keep dt from wrapping to negative.
		if ((int32_t)(ts - last_ts) <= 0) {
			ts = timer_time_now();
		}

		if (m_cb && !frozen) {
			float dt = first_sample ? 1.0f / m_dev->sample_rate_hz : timer_calc_diff(last_ts, ts);
			m_cb(accel, gyro, mag, dt);
		}
		first_sample = false;
		last_ts = ts;

		// In DRDY mode the next edge wakes the loop, we only sleep in timed mode
		if (m_drdy_active) {
			if (maybe_yield_headroom(elevated, &window_start, &idle_s, &idle_ticks)) {
				yield_end_ts = timer_time_now();
				after_yield = true;
			}
		} else {
			systime_t now = chVTGetSystemTimeX();
			deadline += interval;
			systime_t remaining = deadline - now;
			if (remaining == 0 || remaining > interval) {
				// Too late for this deadline, restart the schedule
				deadline = now + 1;
				remaining = 1;
			}
			uint32_t sleep_start = timer_time_now();
			systime_t sleep_start_st = chVTGetSystemTimeX();
			chThdSleep(remaining);
			idle_s += timer_calc_diff(sleep_start, timer_time_now());
			idle_ticks += chVTTimeElapsedSinceX(sleep_start_st);
			if (maybe_yield_headroom(elevated, &window_start, &idle_s, &idle_ticks)) {
				deadline = chVTGetSystemTimeX();
			}
		}
	}
}
