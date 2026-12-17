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

#include "i2c_bb.h"
#include "timer.h"

// This is based on https://en.wikipedia.org/wiki/I%C2%B2C

// Macros
#define SDA_LOW()				palClearPad(s->sda_gpio, s->sda_pin)
#define SDA_HIGH()				palSetPad(s->sda_gpio, s->sda_pin)
#define SCL_LOW()				palClearPad(s->scl_gpio, s->scl_pin)
#define SCL_HIGH()				palSetPad(s->scl_gpio, s->scl_pin)
#define READ_SDA()				palReadPad(s->sda_gpio, s->sda_pin)
#define READ_SCL()				palReadPad(s->scl_gpio, s->scl_pin)

// Round up so integer cycle counts never undercut the minimum nanosecond spec.
#define NS_TO_CYC(ns) ((uint32_t)(((uint64_t)STM32_HCLK * (ns) + 999999999ULL) / 1000000000ULL))

typedef struct {
	uint16_t low;		// t_LOW: min SCL low duration (SCL_LOW -> SCL_HIGH)
	uint16_t high;		// t_HIGH: min SCL high duration (observed READ_SCL() == 1 -> SCL_LOW)
	uint16_t period;	// t_PERIOD: min full SCL cycle (SCL_LOW -> next SCL_LOW)
	uint16_t setup_dat;	// t_SU;DAT: min SDA stable before SCL_HIGH
	uint16_t setup_sta;	// t_SU;STA / t_HD;STA / t_SU;STO: START/Sr/STOP setup & hold
	uint16_t buf;		// t_BUF: bus-free time after STOP
} i2c_timing;

typedef struct {
	const i2c_timing *t;
	uint32_t scl_low_ts;
} i2c_ctx;

// Private functions
static bool i2c_write_byte_ctx(i2c_bb_state *s, i2c_ctx *ctx, bool send_start, bool send_stop, unsigned char byte);
static unsigned char i2c_read_byte_ctx(i2c_bb_state *s, i2c_ctx *ctx, bool nack, bool send_stop);
static void i2c_start_cond(i2c_bb_state *s, i2c_ctx *ctx);
static void i2c_stop_cond(i2c_bb_state *s, i2c_ctx *ctx);
static __attribute__((noinline)) void i2c_stop_recover_sda(i2c_bb_state *s, i2c_ctx *ctx);
static void i2c_write_bit(i2c_bb_state *s, i2c_ctx *ctx, bool bit);
static bool i2c_read_bit(i2c_bb_state *s, i2c_ctx *ctx);
static __attribute__((noinline)) bool wait_for_scl_slow(i2c_bb_state *s);

static inline const i2c_timing *timing_for_rate(I2C_BB_RATE rate) {
	static const i2c_timing timings[] = {
		// Standard-mode (<=100 kHz): t_LOW=4.7us, t_HIGH=4.0us, T=10.0us.
		[I2C_BB_RATE_100K] = {
			.low = NS_TO_CYC(4700),
			.high = NS_TO_CYC(4000),
			.period = NS_TO_CYC(10000),
			.setup_dat = NS_TO_CYC(250),
			.setup_sta = NS_TO_CYC(4700),
			.buf = NS_TO_CYC(4700),
		},
		// <=200 kHz conservative Fast-mode timing.
		[I2C_BB_RATE_200K] = {
			.low = NS_TO_CYC(2500),
			.high = NS_TO_CYC(2000),
			.period = NS_TO_CYC(5000),
			.setup_dat = NS_TO_CYC(250),
			.setup_sta = NS_TO_CYC(2000),
			.buf = NS_TO_CYC(2500),
		},
		// Fast-mode (<=400 kHz): t_LOW=1.3us, t_HIGH=0.6us, T=2.5us;
		// setup_sta=1.3us also satisfies TPL0401 repeated-START setup.
		[I2C_BB_RATE_400K] = {
			.low = NS_TO_CYC(1300),
			.high = NS_TO_CYC(600),
			.period = NS_TO_CYC(2500),
			.setup_dat = NS_TO_CYC(150),
			.setup_sta = NS_TO_CYC(1300),
			.buf = NS_TO_CYC(1300),
		},
		// BMI160 Table 28 Fast-mode phase minima without 2.5us period cap (<=526 kHz).
		[I2C_BB_RATE_700K] = {
			.low = NS_TO_CYC(1300),
			.high = NS_TO_CYC(600),
			.period = NS_TO_CYC(1900),
			.setup_dat = NS_TO_CYC(150),
			.setup_sta = NS_TO_CYC(600),
			.buf = NS_TO_CYC(1300),
		},
	};

	return &timings[(unsigned)rate <= I2C_BB_RATE_700K ? rate : I2C_BB_RATE_200K];
}

static inline uint32_t dwt_now(void) {
	return chSysGetRealtimeCounterX();
}

static inline void dwt_wait_since(uint32_t start, uint32_t cycles) {
	while ((uint32_t)(dwt_now() - start) < cycles) {
	}
}

static inline i2c_ctx ctx_init(const i2c_bb_state *s) {
	return (i2c_ctx){
		.t = timing_for_rate(s->rate),
		.scl_low_ts = dwt_now(),
	};
}

static inline bool scl_release(i2c_bb_state *s) {
	SCL_HIGH();
	if (READ_SCL()) {
		return true;
	}
	return wait_for_scl_slow(s);
}

void i2c_bb_init(i2c_bb_state *s) {
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	chMtxObjectInit(&s->mutex);
	palSetPadMode(s->sda_gpio, s->sda_pin, PAL_MODE_OUTPUT_OPENDRAIN | PAL_STM32_PUDR_PULLUP);
	palSetPadMode(s->scl_gpio, s->scl_pin, PAL_MODE_OUTPUT_OPENDRAIN | PAL_STM32_PUDR_PULLUP);
	s->has_started = false;
	s->has_error = false;
	s->reading = false;
}

void i2c_bb_restore_bus(i2c_bb_state *s) {
	chMtxLock(&s->mutex);

	SCL_HIGH();
	SDA_HIGH();

	chThdSleep(1);

	for (int i = 0; i < 16; i++) {
		SCL_LOW();
		chThdSleep(1);
		SCL_HIGH();
		chThdSleep(1);
	}

	s->has_started = false;
	s->has_error = false;
	s->reading = false;

	i2c_ctx ctx = ctx_init(s);
	i2c_start_cond(s, &ctx);
	i2c_stop_cond(s, &ctx);

	s->has_error = false;

	chMtxUnlock(&s->mutex);
}

bool i2c_bb_tx_rx(i2c_bb_state *s, uint16_t addr, uint8_t *txbuf, size_t txbytes, uint8_t *rxbuf, size_t rxbytes) {
	chMtxLock(&s->mutex);

	s->has_error = false;
	bool nack = false;
	i2c_ctx ctx = ctx_init(s);

	if (txbytes > 0 && txbuf) {
		nack |= i2c_write_byte_ctx(s, &ctx, true, false, addr << 1);

		if (s->has_error) {
			goto done;
		}

		for (unsigned int i = 0; i < txbytes; i++) {
			nack |= i2c_write_byte_ctx(s, &ctx, false, false, txbuf[i]);

			if (s->has_error) {
				goto done;
			}
		}
	}

	if (rxbytes > 0) {
		nack |= i2c_write_byte_ctx(s, &ctx, true, false, addr << 1 | 1);

		if (s->has_error) {
			goto done;
		}

		for (unsigned int i = 0; i < rxbytes; i++) {
			rxbuf[i] = i2c_read_byte_ctx(s, &ctx, i == (rxbytes - 1), false);
			if (s->has_error) {
				goto done;
			}
		}
	}

done:
	i2c_stop_cond(s, &ctx);

	bool ok = !s->has_error && !nack;

	chMtxUnlock(&s->mutex);

	return ok;
}

static bool i2c_write_byte_ctx(i2c_bb_state *s, i2c_ctx *ctx, bool send_start, bool send_stop, unsigned char byte) {
	unsigned bit;
	bool nack = true;

	if (s->has_error) {
		goto stop;
	}

	if (send_start) {
		i2c_start_cond(s, ctx);
		if (s->has_error) {
			goto stop;
		}
		s->reading = (byte & 1) != 0;
	}

	for (bit = 0; bit < 8; bit++) {
		i2c_write_bit(s, ctx, (byte & 0x80) != 0);
		if (s->has_error) {
			goto stop;
		}
		byte <<= 1;
	}

	nack = i2c_read_bit(s, ctx);

stop:
	if (send_stop) {
		i2c_stop_cond(s, ctx);
	}

	return s->has_error ? true : nack;
}

bool i2c_bb_write_byte(i2c_bb_state *s, bool send_start, bool send_stop, unsigned char byte) {
	i2c_ctx ctx = ctx_init(s);
	return i2c_write_byte_ctx(s, &ctx, send_start, send_stop, byte);
}

static __attribute__((noinline)) unsigned char i2c_read_byte_ctx(i2c_bb_state *s, i2c_ctx *ctx, bool nack, bool send_stop) {
	unsigned char byte = 0;
	unsigned char bit;

	if (s->has_error) {
		goto stop;
	}

	for (bit = 0; bit < 8; bit++) {
		byte = (byte << 1) | i2c_read_bit(s, ctx);
		if (s->has_error) {
			byte = 0;
			goto stop;
		}
	}

	i2c_write_bit(s, ctx, nack);

stop:
	if (send_stop) {
		i2c_stop_cond(s, ctx);
	}

	return byte;
}

unsigned char i2c_bb_read_byte(i2c_bb_state *s, bool nack, bool send_stop) {
	i2c_ctx ctx = ctx_init(s);
	return i2c_read_byte_ctx(s, &ctx, nack, send_stop);
}

static void i2c_start_cond(i2c_bb_state *s, i2c_ctx *ctx) {
	if (s->has_error) {
		return;
	}

	if (s->has_started) {
		// Repeated START: release SDA while SCL is low and satisfy t_LOW + t_SU;DAT.
		SDA_HIGH();
		uint32_t sda_ts = dwt_now();
		dwt_wait_since(ctx->scl_low_ts, ctx->t->low);
		dwt_wait_since(sda_ts, ctx->t->setup_dat);
	}

	// SCL can still be held low after a timed-out STOP.
	if (!scl_release(s)) {
		return;
	}
	uint32_t scl_high_ts = dwt_now();
	dwt_wait_since(scl_high_ts, ctx->t->setup_sta);

	if (READ_SDA() == 0) {
//		arbitration_lost();
		s->has_error = true;
		return;
	}

	// SCL is high, set SDA from 1 to 0 and satisfy START hold (t_HD;STA).
	SDA_LOW();
	uint32_t sda_ts = dwt_now();
	dwt_wait_since(sda_ts, ctx->t->setup_sta);

	SCL_LOW();
	ctx->scl_low_ts = dwt_now();
	s->has_started = true;
}

static void i2c_stop_cond(i2c_bb_state *s, i2c_ctx *ctx) {
	SDA_LOW();
	uint32_t sda_ts = dwt_now();
	dwt_wait_since(ctx->scl_low_ts, ctx->t->low);
	dwt_wait_since(sda_ts, ctx->t->setup_dat);

	if (!scl_release(s)) {
		SDA_HIGH();
		s->has_started = false;
		return;
	}
	uint32_t scl_high_ts = dwt_now();
	dwt_wait_since(scl_high_ts, ctx->t->setup_sta);
	dwt_wait_since(ctx->scl_low_ts, ctx->t->period);

	SDA_HIGH();
	uint32_t stop_ts = dwt_now();
	dwt_wait_since(stop_ts, ctx->t->buf);

	if (READ_SDA() == 0) {
		i2c_stop_recover_sda(s, ctx);
		return;
	}

	s->has_started = false;
	s->reading = false;
}

static __attribute__((noinline)) void i2c_stop_recover_sda(i2c_bb_state *s, i2c_ctx *ctx) {
	// A slave transmitting data may need the remaining bits and a NACK.
	// A receiver holding ACK would treat nine more clocks as a write of 0xff.
	s->has_error = true;
	for (int i = 0; s->reading && i < 9; i++) {
		SCL_LOW();
		ctx->scl_low_ts = dwt_now();
		dwt_wait_since(ctx->scl_low_ts, ctx->t->low);
		if (!scl_release(s)) {
			s->has_started = false;
			return;
		}
		uint32_t hi_ts = dwt_now();
		dwt_wait_since(hi_ts, ctx->t->high);
		dwt_wait_since(ctx->scl_low_ts, ctx->t->period);
	}
	// The falling edge also lets a receiver release its ACK before STOP.
	SCL_LOW();
	ctx->scl_low_ts = dwt_now();
	SDA_LOW();
	uint32_t r_sda_ts = dwt_now();
	dwt_wait_since(ctx->scl_low_ts, ctx->t->low);
	dwt_wait_since(r_sda_ts, ctx->t->setup_dat);
	if (!scl_release(s)) {
		SDA_HIGH();
		s->has_started = false;
		return;
	}
	uint32_t r_hi_ts = dwt_now();
	dwt_wait_since(r_hi_ts, ctx->t->setup_sta);
	dwt_wait_since(ctx->scl_low_ts, ctx->t->period);
	SDA_HIGH();
	uint32_t r_stop_ts = dwt_now();
	dwt_wait_since(r_stop_ts, ctx->t->buf);

	s->has_started = false;
	s->reading = false;
}

static void i2c_write_bit(i2c_bb_state *s, i2c_ctx *ctx, bool bit) {
	if (bit) {
		SDA_HIGH();
	} else {
		SDA_LOW();
	}
	uint32_t sda_ts = dwt_now();

	// Satisfy minimum SCL low time and SDA setup time before raising SCL.
	dwt_wait_since(ctx->scl_low_ts, ctx->t->low);
	dwt_wait_since(sda_ts, ctx->t->setup_dat);

	if (!scl_release(s)) {
		SDA_HIGH();
		return;
	}
	uint32_t scl_high_ts = dwt_now();

	// Satisfy full SCL high time after physical SCL readback and minimum period.
	dwt_wait_since(scl_high_ts, ctx->t->high);
	dwt_wait_since(ctx->scl_low_ts, ctx->t->period);

	// If SDA is high, check that nobody else is driving SDA.
	if (bit && (READ_SDA() == 0)) {
//		arbitration_lost();
		s->has_error = true;
	}

	// Clear SCL to low in preparation for next change.
	SCL_LOW();
	ctx->scl_low_ts = dwt_now();
}

static bool i2c_read_bit(i2c_bb_state *s, i2c_ctx *ctx) {
	// Let the slave drive data.
	SDA_HIGH();
	uint32_t sda_ts = dwt_now();

	// Satisfy minimum SCL low time and SDA release setup before raising SCL.
	dwt_wait_since(ctx->scl_low_ts, ctx->t->low);
	dwt_wait_since(sda_ts, ctx->t->setup_dat);

	if (!scl_release(s)) {
		return false;
	}
	uint32_t scl_high_ts = dwt_now();

	// Satisfy full SCL high time after physical SCL readback and minimum period.
	dwt_wait_since(scl_high_ts, ctx->t->high);
	dwt_wait_since(ctx->scl_low_ts, ctx->t->period);

	// SCL is high, read out bit.
	bool bit = READ_SDA();

	// Set SCL low in preparation for next operation.
	SCL_LOW();
	ctx->scl_low_ts = dwt_now();

	return bit;
}

static __attribute__((noinline)) bool wait_for_scl_slow(i2c_bb_state *s) {
	uint32_t start = timer_time_now();

	while (!READ_SCL()) {
		uint32_t elapsed = timer_time_now() - start;
		if (elapsed > TIM5_TICK_HZ / 100U) { // 10 ms
			s->has_error = true;
			return false;
		}

		// Avoid excessive CPU usage if clock stretching takes too long. This lets other
		// tasks run in-between.
		if (elapsed > TIM5_TICK_HZ / 5000U) { // 200 us
			chThdSleep(1);
		}
	}

	return true;
}
