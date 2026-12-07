#include "ch.h"
#include "hal.h"
#include "stm32f4xx_conf.h"
#include "timer.h"
#include "transport.h"
#include "transport_spi_bb.h"
#include "transport_spi_hw.h"
#include "transport_i2c_bb.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

test_tim_t test_tim5 = {0};

static int test_mtx_init_count = 0;
static const mutex_t *test_last_init_mtx = NULL;
static int test_mtx_lock_count = 0;
static int test_mtx_unlock_count = 0;
static int test_pad_mode_count = 0;
static int test_spi_stop_count = 0;

static void reset_counters(void) {
	test_mtx_init_count = 0;
	test_last_init_mtx = NULL;
	test_mtx_lock_count = 0;
	test_mtx_unlock_count = 0;
	test_pad_mode_count = 0;
	test_spi_stop_count = 0;
}

void chMtxObjectInit(mutex_t *mp) {
	assert(mp != NULL);
	mp->magic = TEST_MUTEX_MAGIC;
	mp->locked = 0;
	test_mtx_init_count++;
	test_last_init_mtx = mp;
}

void chMtxLock(mutex_t *mp) {
	assert(mp != NULL);
	if (mp->magic != TEST_MUTEX_MAGIC) {
		fprintf(stderr, "FATAL: chMtxLock called on uninitialized mutex (magic=0x%08x)\n",
				mp->magic);
		abort();
	}
	assert(mp->locked == 0);
	mp->locked++;
	test_mtx_lock_count++;
}

void chMtxUnlock(mutex_t *mp) {
	assert(mp != NULL);
	if (mp->magic != TEST_MUTEX_MAGIC) {
		fprintf(stderr, "FATAL: chMtxUnlock called on uninitialized mutex (magic=0x%08x)\n",
				mp->magic);
		abort();
	}
	assert(mp->locked == 1);
	mp->locked--;
	test_mtx_unlock_count++;
}

void chThdSleep(uint32_t ticks) {
	(void)ticks;
}

void palSetPadMode(stm32_gpio_t *port, int pad, uint32_t mode) {
	assert(port != NULL);
	assert(pad >= 0 && pad < 16);
	port->mode[pad] = mode;
	test_pad_mode_count++;
}

void palSetPad(stm32_gpio_t *port, int pad) {
	assert(port != NULL);
	assert(pad >= 0 && pad < 16);
	port->out[pad] = 1;
}

void palClearPad(stm32_gpio_t *port, int pad) {
	assert(port != NULL);
	assert(pad >= 0 && pad < 16);
	port->out[pad] = 0;
}

void palWritePad(stm32_gpio_t *port, int pad, int bit) {
	assert(port != NULL);
	assert(pad >= 0 && pad < 16);
	port->out[pad] = (uint8_t)(bit ? 1 : 0);
}

int palReadPad(stm32_gpio_t *port, int pad) {
	assert(port != NULL);
	assert(pad >= 0 && pad < 16);
	return port->in[pad] ? 1 : 0;
}

void spiStart(SPIDriver *spip, const SPIConfig *config) {
	assert(spip != NULL);
	assert(config != NULL);
	spip->config = config;
	spip->started = true;
}

void spiStop(SPIDriver *spip) {
	assert(spip != NULL);
	spip->started = false;
	test_spi_stop_count++;
}

void spiAcquireBus(SPIDriver *spip) {
	assert(spip != NULL);
	assert(spip->started);
	assert(!spip->bus_acquired);
	spip->bus_acquired = true;
}

void spiReleaseBus(SPIDriver *spip) {
	assert(spip != NULL);
	assert(spip->bus_acquired);
	spip->bus_acquired = false;
}

void spiSelect(SPIDriver *spip) {
	assert(spip != NULL);
	assert(spip->bus_acquired);
	spip->selected = true;
}

void spiUnselect(SPIDriver *spip) {
	assert(spip != NULL);
	assert(spip->selected);
	spip->selected = false;
}

void spiExchange(SPIDriver *spip, size_t n, const void *txbuf, void *rxbuf) {
	assert(spip != NULL);
	assert(spip->selected);
	const uint8_t *tx = (const uint8_t *)txbuf;
	uint8_t *rx = (uint8_t *)rxbuf;
	for (size_t i = 0; i < n; i++) {
		rx[i] = (uint8_t)(tx[i] ^ 0x5Au);
	}
}

void spiSend(SPIDriver *spip, size_t n, const void *txbuf) {
	assert(spip != NULL);
	assert(spip->selected);
	(void)n;
	(void)txbuf;
}

float timer_seconds_elapsed_since(uint32_t time) {
	(void)time;
	return 0.0f;
}

void timer_sleep(float seconds) {
	(void)seconds;
}

static void init_gpio_idle_high(stm32_gpio_t *g) {
	memset(g, 0, sizeof(*g));
	for (int i = 0; i < 16; i++) {
		g->in[i] = 1;
	}
}

static void test_dirty_union_bytes_zeroed_and_mutex_init(void) {
	transport_t t;
	stm32_gpio_t nss, sck, mosi, miso;
	init_gpio_idle_high(&nss);
	init_gpio_idle_high(&sck);
	init_gpio_idle_high(&mosi);
	init_gpio_idle_high(&miso);

	/* Fill the entire transport_t (including union bytes overlapping
	 * spi_bb.mutex and spi_bb.mutex_init_done) with dirty non-zero bytes. */
	memset(&t, 0xA5, sizeof(t));
	reset_counters();

	transport_spi_bb_init(&t, &nss, 1, &sck, 2, &mosi, 3, &miso, 4);

	assert(t.interface != NULL);
	assert(strcmp(t.interface->name, "spi-bb") == 0);
	assert(t.interface->deinit != NULL);
	assert(test_mtx_init_count == 1);
	assert(test_last_init_mtx == &t.bus.spi_bb.mutex);
	assert(t.bus.spi_bb.mutex_init_done == true);
	assert(t.bus.spi_bb.mutex.magic == TEST_MUTEX_MAGIC);
	assert(t.bus.spi_bb.mutex.locked == 0);

	assert(miso.mode[4] == PAL_MODE_INPUT_PULLUP);
	assert(sck.mode[2] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(nss.mode[1] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(mosi.mode[3] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(nss.out[1] == 1);
	assert(mosi.out[3] == 1);

	uint8_t rx[2] = {0, 0};
	uint8_t tx[2] = {0x12, 0x34};
	assert(transport_read_reg(&t, 0, 0x75, rx, sizeof(rx)));
	assert(rx[0] == 0xFF && rx[1] == 0xFF);
	assert(transport_write_reg(&t, 0, 0x6B, tx, sizeof(tx)));
	assert(test_mtx_lock_count == 2);
	assert(test_mtx_unlock_count == 2);
	assert(t.bus.spi_bb.mutex.locked == 0);

	transport_deinit(&t);
	assert(t.interface == NULL);
}

static void test_switch_from_spi_hw_to_spi_bb(void) {
	transport_t t;
	memset(&t, 0, sizeof(t));

	SPIDriver spid;
	memset(&spid, 0, sizeof(spid));
	stm32_gpio_t nss, sck, mosi, miso;
	init_gpio_idle_high(&nss);
	init_gpio_idle_high(&sck);
	init_gpio_idle_high(&mosi);
	init_gpio_idle_high(&miso);

	reset_counters();
	transport_spi_hw_init(&t, &spid, 5, &nss, 1, &sck, 2, &mosi, 3, &miso, 4, 1000000);
	assert(spid.started);

	/* Populate spi_hw.txd and spi_hw.rxd with non-zero bytes overlapping spi_bb.mutex
	 * and spi_bb.mutex_init_done inside transport_t.bus. */
	uint8_t payload[IMU_MAX_BURST];
	memset(payload, 0xCD, sizeof(payload));
	assert(transport_write_reg(&t, 0, 0x20, payload, sizeof(payload)));
	uint8_t rx_hw[IMU_MAX_BURST];
	assert(transport_read_reg(&t, 0, 0x20, rx_hw, sizeof(rx_hw)));

	transport_deinit(&t);
	assert(test_spi_stop_count == 1);
	assert(!spid.started);
	assert(t.interface == NULL);

	/* Now switch the same transport_t to spi_bb. */
	reset_counters();
	transport_spi_bb_init(&t, &nss, 1, &sck, 2, &mosi, 3, &miso, 4);

	assert(test_mtx_init_count == 1);
	assert(test_last_init_mtx == &t.bus.spi_bb.mutex);
	assert(t.bus.spi_bb.mutex_init_done == true);
	assert(t.bus.spi_bb.mutex.magic == TEST_MUTEX_MAGIC);
	assert(t.bus.spi_bb.mutex.locked == 0);

	uint8_t rx_bb = 0;
	uint8_t tx_bb = 0x55;
	assert(transport_read_reg(&t, 0, 0x0F, &rx_bb, 1));
	assert(rx_bb == 0xFF);
	assert(transport_write_reg(&t, 0, 0x10, &tx_bb, 1));
	assert(test_mtx_lock_count == 2);
	assert(test_mtx_unlock_count == 2);

	transport_deinit(&t);
	assert(t.interface == NULL);
}

static void test_switch_from_i2c_bb_to_spi_bb(void) {
	transport_t t;
	memset(&t, 0, sizeof(t));

	stm32_gpio_t sda, scl, nss, sck, mosi, miso;
	init_gpio_idle_high(&sda);
	init_gpio_idle_high(&scl);
	init_gpio_idle_high(&nss);
	init_gpio_idle_high(&sck);
	init_gpio_idle_high(&mosi);
	init_gpio_idle_high(&miso);

	reset_counters();
	transport_i2c_bb_init(&t, &sda, 6, &scl, 7, 400000);
	assert(test_mtx_init_count == 1);
	uint8_t rx_i2c = 0;
	assert(transport_read_reg(&t, 0x68, 0x75, &rx_i2c, 1));
	/* Dirty the trailing union bytes after i2c_bb_state to cover mutex_init_done. */
	memset((uint8_t *)&t.bus + sizeof(i2c_bb_state), 0x7E,
			sizeof(t.bus) - sizeof(i2c_bb_state));

	transport_deinit(&t);
	assert(t.interface == NULL);

	reset_counters();
	transport_spi_bb_init(&t, &nss, 1, &sck, 2, &mosi, 3, &miso, 4);

	assert(test_mtx_init_count == 1);
	assert(test_last_init_mtx == &t.bus.spi_bb.mutex);
	assert(t.bus.spi_bb.mutex_init_done == true);
	assert(t.bus.spi_bb.mutex.magic == TEST_MUTEX_MAGIC);
	assert(t.bus.spi_bb.mutex.locked == 0);

	uint8_t rx_bb = 0;
	uint8_t tx_bb = 0xAA;
	assert(transport_read_reg(&t, 0, 0x75, &rx_bb, 1));
	assert(transport_write_reg(&t, 0, 0x6B, &tx_bb, 1));
	assert(test_mtx_lock_count == 2);
	assert(test_mtx_unlock_count == 2);

	transport_deinit(&t);
	assert(t.interface == NULL);
}

static void test_spi_bb_deinit_and_idempotency(void) {
	transport_t t;
	memset(&t, 0, sizeof(t));

	stm32_gpio_t nss, sck, mosi, miso;
	init_gpio_idle_high(&nss);
	init_gpio_idle_high(&sck);
	init_gpio_idle_high(&mosi);
	init_gpio_idle_high(&miso);

	transport_spi_bb_init(&t, &nss, 1, &sck, 2, &mosi, 3, &miso, 4);
	assert(sck.mode[2] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(nss.mode[1] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(mosi.mode[3] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));

	reset_counters();
	transport_deinit(&t);
	assert(t.interface == NULL);
	assert(test_pad_mode_count == 4);
	assert(miso.mode[4] == PAL_MODE_INPUT_PULLUP);
	assert(sck.mode[2] == PAL_MODE_INPUT_PULLUP);
	assert(nss.mode[1] == PAL_MODE_INPUT_PULLUP);
	assert(mosi.mode[3] == PAL_MODE_INPUT_PULLUP);

	/* Second deinit must be a no-op since t.interface was cleared. */
	reset_counters();
	transport_deinit(&t);
	assert(t.interface == NULL);
	assert(test_pad_mode_count == 0);

	/* Also verify 3-wire (mosi_gpio == NULL) init and deinit. */
	transport_spi_bb_init(&t, &nss, 1, &sck, 2, NULL, 0, &miso, 4);
	reset_counters();
	transport_deinit(&t);
	assert(t.interface == NULL);
	assert(test_pad_mode_count == 3);

	/* Re-init after deinit re-initializes mutex and pin modes cleanly. */
	reset_counters();
	transport_spi_bb_init(&t, &nss, 1, &sck, 2, &mosi, 3, &miso, 4);
	assert(test_mtx_init_count == 1);
	assert(sck.mode[2] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(nss.mode[1] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	assert(mosi.mode[3] == (PAL_MODE_OUTPUT_PUSHPULL | PAL_STM32_OSPEED_HIGHEST));
	uint8_t rx = 0;
	assert(transport_read_reg(&t, 0, 0x01, &rx, 1));
	assert(test_mtx_lock_count == 1);
	assert(test_mtx_unlock_count == 1);
	transport_deinit(&t);
	assert(t.interface == NULL);
}

int main(void) {
	test_dirty_union_bytes_zeroed_and_mutex_init();
	test_switch_from_spi_hw_to_spi_bb();
	test_switch_from_i2c_bb_to_spi_bb();
	test_spi_bb_deinit_and_idempotency();

	printf("All transport_spi_bb tests passed.\n");
	return 0;
}
