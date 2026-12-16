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

#include "drdy.h"
#include "timer.h"
#include "stm32f4xx_conf.h"

#include <stddef.h>

// Concurrently armed instances the ISR dispatch scans. An instance that doesn't get a slot is
// never signalled and its waiter always times out into the timed fallback.
#define DRDY_SLOTS 2

static drdy_t *volatile m_armed[DRDY_SLOTS];
// OR of the armed instances' EXTI lines for a cheap early-out in the ISR dispatch.
static volatile uint32_t m_lines_mask;

static uint32_t recompute_lines_mask(void) {
	uint32_t mask = 0;
	for (int i = 0; i < DRDY_SLOTS; i++) {
		if (m_armed[i]) {
			mask |= m_armed[i]->exti_line;
		}
	}
	return mask;
}

void drdy_bind(drdy_t *drdy, stm32_gpio_t *gpio, uint32_t pin) {
	chBSemObjectInit(&drdy->sem, true); // start taken
	drdy->gpio = gpio;
	drdy->pin = pin;
	drdy->exti_line = pin <= 15 ? (1U << pin) : 0;
	drdy->timestamp = 0;
	drdy->int_count = 0;
	drdy->timeout_count = 0;
}

void drdy_init(drdy_t *drdy) {
	if (!drdy || drdy->pin > 15) {
		return;
	}

	// Configure pad mode and peripheral clock unlocked so PRIMASK is not held across HAL/RCC work.
	palSetPadMode(drdy->gpio, drdy->pin, PAL_MODE_INPUT_PULLDOWN);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

	const uint32_t line = drdy->exti_line;
	// GPIO ports are 0x400 apart starting from GPIOA, making the EXTI port source their index.
	const uint32_t port = (uint32_t)(((uintptr_t)drdy->gpio - (uintptr_t)GPIOA_BASE) / 0x400U);
	const uint32_t exticr_idx = drdy->pin >> 2;
	const uint32_t exticr_shift = 4U * (drdy->pin & 3U);

	chSysLock();
	int slot = -1;
	for (int i = 0; i < DRDY_SLOTS; i++) {
		if (m_armed[i] == drdy) {
			slot = i;
			break;
		}
		if (!m_armed[i] && slot < 0) {
			slot = i;
		}
	}
	if (slot < 0) {
		chSysUnlock();
		return;
	}

	// Keep the line masked while routing SYSCFG->EXTICR and enabling the rising trigger, then
	// clear any pending edge latched before or during setup before unmasking IMR.
	EXTI->IMR &= ~line;
	EXTI->EMR &= ~line;
	SYSCFG->EXTICR[exticr_idx] =
			(SYSCFG->EXTICR[exticr_idx] & ~(0xFU << exticr_shift)) | (port << exticr_shift);
	EXTI->FTSR &= ~line;
	EXTI->RTSR |= line;
	EXTI_ClearITPendingBit(line);
	(void)EXTI->PR;
	__DSB();

	m_armed[slot] = drdy;
	m_lines_mask = recompute_lines_mask();
	chBSemResetI(&drdy->sem, true);
	EXTI->IMR |= line;
	chSchRescheduleS();
	chSysUnlock();
}

void drdy_deinit(drdy_t *drdy) {
	if (!drdy) {
		return;
	}

	chSysLock();
	bool found = false;
	for (int i = 0; i < DRDY_SLOTS; i++) {
		if (m_armed[i] == drdy) {
			m_armed[i] = NULL;
			found = true;
		}
	}
	m_lines_mask = recompute_lines_mask();
	if (found && !(m_lines_mask & drdy->exti_line)) {
		EXTI->IMR &= ~drdy->exti_line;
		EXTI_ClearITPendingBit(drdy->exti_line);
		(void)EXTI->PR;
		__DSB();
	}
	chSysUnlock();
}

bool drdy_wait(drdy_t *drdy, systime_t timeout, uint32_t *ts_out) {
	chSysLock();
	msg_t msg = chBSemWaitTimeoutS(&drdy->sem, timeout);
	if (msg == MSG_OK) {
		if (ts_out) {
			*ts_out = drdy->timestamp;
		}
		// Drain any extra edge that arrived while this thread was becoming
		// runnable so the next wait cannot return this same timestamp twice.
		chBSemResetI(&drdy->sem, true);
		chSysUnlock();
		return true;
	}
	if (msg == MSG_TIMEOUT) {
		drdy->timeout_count++;
	}
	chSysUnlock();
	return false;
}

void drdy_signal(drdy_t *drdy) {
	chBSemSignal(&drdy->sem);
}

void drdy_exti_dispatch(void) {
	uint32_t pending = EXTI->PR & EXTI->IMR & m_lines_mask;
	if (!pending) {
		return;
	}

	for (int i = 0; i < DRDY_SLOTS; i++) {
		drdy_t *drdy = m_armed[i];
		if (drdy && (pending & drdy->exti_line)) {
			EXTI_ClearITPendingBit(drdy->exti_line);
			(void)EXTI->PR;
			__DSB();
			drdy->timestamp = timer_time_now();
			drdy->int_count++;
			chSysLockFromISR();
			chBSemSignalI(&drdy->sem);
			chSysUnlockFromISR();
		}
	}
}

uint32_t drdy_interrupt_count(const drdy_t *drdy) {
	return drdy->int_count;
}

uint32_t drdy_timeout_count(const drdy_t *drdy) {
	return drdy->timeout_count;
}
