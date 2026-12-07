#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <setjmp.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "hal.h"
#include "transport_spi_hw.h"

/*---------------------------------------------------------------------------
 * Host HAL/OSAL/DMA simulation state
 *---------------------------------------------------------------------------*/

stm32_dma_stream_t host_dma_streams[4] = {
	{ .id = 0 },
	{ .id = 1 },
	{ .id = 2 },
	{ .id = 3 },
};

SPI_TypeDef *host_spi1_regs = NULL;
SPI_TypeDef *host_spi3_regs = NULL;
#define g_spi1_regs host_spi1_regs
#define g_spi3_regs host_spi3_regs
static size_t g_spi_regs_map_size = 0;

/* Track PAL calls to assert NSS is driven high before push-pull mode */
typedef enum {
	PAL_OP_SET_PAD = 1,
	PAL_OP_CLEAR_PAD = 2,
	PAL_OP_SET_MODE = 3,
} pal_op_kind_t;

typedef struct {
	pal_op_kind_t kind;
	ioportid_t port;
	uint8_t pad;
	uint32_t mode;
} pal_event_t;

#define MAX_PAL_EVENTS 64
static pal_event_t g_pal_events[MAX_PAL_EVENTS];
static size_t g_pal_event_count = 0;

static void reset_pal_log(void) {
	g_pal_event_count = 0;
}

void host_pal_set_pad(ioportid_t port, uint8_t pad) {
	port->odr |= (1U << pad);
	if (g_pal_event_count < MAX_PAL_EVENTS) {
		g_pal_events[g_pal_event_count++] = (pal_event_t){
			.kind = PAL_OP_SET_PAD,
			.port = port,
			.pad = pad,
			.mode = port->mode[pad],
		};
	}
}

void host_pal_clear_pad(ioportid_t port, uint8_t pad) {
	port->odr &= ~(1U << pad);
	if (g_pal_event_count < MAX_PAL_EVENTS) {
		g_pal_events[g_pal_event_count++] = (pal_event_t){
			.kind = PAL_OP_CLEAR_PAD,
			.port = port,
			.pad = pad,
			.mode = port->mode[pad],
		};
	}
}

void host_pal_set_pad_mode(ioportid_t port, uint8_t pad, uint32_t mode) {
	port->mode[pad] = mode;
	if (g_pal_event_count < MAX_PAL_EVENTS) {
		g_pal_events[g_pal_event_count++] = (pal_event_t){
			.kind = PAL_OP_SET_MODE,
			.port = port,
			.pad = pad,
			.mode = mode,
		};
	}
}

/* Kernel lock & ISR nesting model */
static pthread_mutex_t g_sys_lock = PTHREAD_MUTEX_INITIALIZER;
static bool g_in_isr = false;
static bool g_isr_held_sys_lock = false;

static bool g_allow_sys_halt = false;
static int g_sys_halt_count = 0;
static bool g_suspend_timed_out = false;

/* Mutex lock/unlock spy hooks for deterministic race testing */
typedef void (*mutex_hook_fn)(mutex_t *mp, void *ctx);
static mutex_hook_fn g_on_mutex_lock = NULL;
static void *g_on_mutex_lock_ctx = NULL;
static mutex_hook_fn g_on_mutex_unlock = NULL;
static void *g_on_mutex_unlock_ctx = NULL;
static int g_mutex_held_depth = 0;
static pthread_mutex_t g_spy_mtx = PTHREAD_MUTEX_INITIALIZER;
static int g_stop_while_bus_locked = 0;
static int g_stop_calls = 0;

void host_osal_dbg_check(bool cond, const char *msg) {
	if (!cond) {
		fprintf(stderr, "osalDbgCheck failed: %s\n", msg);
		abort();
	}
}

void host_osal_dbg_assert(bool cond, const char *msg) {
	if (!cond) {
		fprintf(stderr, "osalDbgAssert failed: %s\n", msg);
		abort();
	}
}

void host_osal_sys_halt(const char *reason) {
	if (g_allow_sys_halt) {
		g_sys_halt_count++;
		return;
	}
	fprintf(stderr, "osalSysHalt: %s\n", reason);
	abort();
}

void host_osal_sys_lock(void) {
	pthread_mutex_lock(&g_sys_lock);
}

void host_osal_sys_unlock(void) {
	pthread_mutex_unlock(&g_sys_lock);
}

void host_osal_sys_lock_from_isr(void) {
	if (!g_in_isr) {
		pthread_mutex_lock(&g_sys_lock);
		g_isr_held_sys_lock = true;
	}
}

void host_osal_sys_unlock_from_isr(void) {
	if (!g_in_isr && g_isr_held_sys_lock) {
		g_isr_held_sys_lock = false;
		pthread_mutex_unlock(&g_sys_lock);
	}
}

msg_t host_osal_thread_suspend_s(thread_reference_t *trp) {
	host_waiter_t waiter;
	pthread_mutex_init(&waiter.mtx, NULL);
	pthread_cond_init(&waiter.cond, NULL);
	waiter.woken = false;
	waiter.initialized = true;

	*trp = &waiter;
	pthread_mutex_unlock(&g_sys_lock);

	pthread_mutex_lock(&waiter.mtx);
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	ts.tv_sec += 1;
	int rc = 0;
	while (!waiter.woken && rc == 0) {
		rc = pthread_cond_timedwait(&waiter.cond, &waiter.mtx, &ts);
	}
	bool woken = waiter.woken;
	pthread_mutex_unlock(&waiter.mtx);

	pthread_mutex_lock(&g_sys_lock);
	if (!woken) {
		if (*trp == &waiter) {
			*trp = NULL;
		}
		g_suspend_timed_out = true;
	}
	pthread_cond_destroy(&waiter.cond);
	pthread_mutex_destroy(&waiter.mtx);
	return MSG_OK;
}

void host_osal_thread_resume_i(thread_reference_t *trp, msg_t msg) {
	(void)msg;
	host_waiter_t *w = *trp;
	if (w != NULL) {
		*trp = NULL;
		pthread_mutex_lock(&w->mtx);
		w->woken = true;
		pthread_cond_signal(&w->cond);
		pthread_mutex_unlock(&w->mtx);
	}
}

void host_osal_mutex_init(mutex_t *mp) {
	if (mp->initialized) {
		pthread_mutex_destroy(&mp->mtx);
	}
	pthread_mutex_init(&mp->mtx, NULL);
	mp->initialized = true;
}

void host_osal_mutex_lock(mutex_t *mp) {
	assert(mp->initialized);
	pthread_mutex_lock(&mp->mtx);
	pthread_mutex_lock(&g_spy_mtx);
	g_mutex_held_depth++;
	mutex_hook_fn hook = g_on_mutex_lock;
	void *ctx = g_on_mutex_lock_ctx;
	pthread_mutex_unlock(&g_spy_mtx);
	if (hook) {
		hook(mp, ctx);
	}
}

void host_osal_mutex_unlock(mutex_t *mp) {
	assert(mp->initialized);
	pthread_mutex_lock(&g_spy_mtx);
	assert(g_mutex_held_depth > 0);
	g_mutex_held_depth--;
	mutex_hook_fn hook = g_on_mutex_unlock;
	void *ctx = g_on_mutex_unlock_ctx;
	pthread_mutex_unlock(&g_spy_mtx);
	pthread_mutex_unlock(&mp->mtx);
	if (hook) {
		hook(mp, ctx);
	}
}

/*---------------------------------------------------------------------------
 * Simulated DMA engine + STM32 OVR register mprotect fault handler
 *---------------------------------------------------------------------------*/

typedef enum {
	DMA_SIM_OFF = 0,
	DMA_SIM_COMPLETE_OK,
	DMA_SIM_TX_TEIF,
	DMA_SIM_TX_DMEIF,
	DMA_SIM_RX_TEIF,
	DMA_SIM_RX_DMEIF,
	DMA_SIM_HOLD_HANG, /* do not fire any completion/error (for testing timeout/non-completion) */
} dma_sim_mode_t;

static pthread_mutex_t g_dma_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_dma_cond = PTHREAD_COND_INITIALIZER;
static bool g_dma_worker_stop = false;
static bool g_dma_pending = false;
static dma_sim_mode_t g_dma_sim_mode = DMA_SIM_OFF;
static uint32_t g_dma_inject_sr = 0;
static uint8_t g_dma_rx_fill_base = 0x10;
static bool g_dma_echo_tx = false;
static uint32_t g_last_tx_count = 0;
static uint8_t g_last_tx_bytes[1 + IMU_MAX_BURST];
static bool g_arm_ovr_segv_before_error = false;

/* OVR / DR / SR read-sequence spy */
static void *g_ovr_page0 = NULL;
static void *g_ovr_page1 = NULL;
static size_t g_page_size = 4096;
static bool g_ovr_saw_dr_read = false;
static int g_ovr_dr_reads = 0;
static int g_ovr_sr_reads = 0;
static bool g_ovr_cleared_by_seq = false;

static void ovr_segv_handler(int sig, siginfo_t *si, void *uctx) {
	(void)sig;
	(void)uctx;
	uintptr_t addr = (uintptr_t)si->si_addr;
	uintptr_t p0 = (uintptr_t)g_ovr_page0;
	uintptr_t p1 = (uintptr_t)g_ovr_page1;

	if (g_ovr_page0 != NULL && addr >= p0 && addr < p0 + g_page_size) {
		mprotect(g_ovr_page0, g_page_size, PROT_READ | PROT_WRITE);
		g_ovr_sr_reads++;
		if (g_ovr_saw_dr_read) {
			/* Reading DR followed by SR clears OVR and RXNE in STM32 SPI hardware */
			g_spi1_regs->SR &= ~(SPI_SR_OVR | SPI_SR_RXNE);
			g_ovr_cleared_by_seq = true;
			g_ovr_saw_dr_read = false;
		}
		return;
	}
	if (g_ovr_page1 != NULL && addr >= p1 && addr < p1 + g_page_size) {
		mprotect(g_ovr_page1, g_page_size, PROT_READ | PROT_WRITE);
		g_ovr_dr_reads++;
		g_ovr_saw_dr_read = true;
		/* Re-arm page0 so the subsequent SR read traps and clears OVR */
		mprotect(g_ovr_page0, g_page_size, PROT_NONE);
		return;
	}
	_exit(99);
}

static void arm_ovr_watch(SPI_TypeDef *regs, uint32_t initial_sr) {
	g_ovr_saw_dr_read = false;
	g_ovr_dr_reads = 0;
	g_ovr_sr_reads = 0;
	g_ovr_cleared_by_seq = false;
	regs->SR = initial_sr;
	regs->DR = 0x5A;
	g_ovr_page0 = (void *)regs;
	g_ovr_page1 = (void *)((uint8_t *)regs + g_page_size);
	assert(mprotect(g_ovr_page0, g_page_size, PROT_NONE) == 0);
	assert(mprotect(g_ovr_page1, g_page_size, PROT_NONE) == 0);
}

static void disarm_ovr_watch(SPI_TypeDef *regs) {
	if (g_ovr_page0 != NULL) {
		mprotect(regs, g_spi_regs_map_size, PROT_READ | PROT_WRITE);
		g_ovr_page0 = NULL;
		g_ovr_page1 = NULL;
	}
}

void host_rcc_enable_spi(int unit) {
	if (unit == 1) {
		SPID1.spi = g_spi1_regs;
	} else if (unit == 3) {
		SPID3.spi = g_spi3_regs;
	}
}

void host_rcc_disable_spi(int unit) {
	(void)unit;
	pthread_mutex_lock(&g_spy_mtx);
	g_stop_calls++;
	if (g_mutex_held_depth > 0) {
		g_stop_while_bus_locked++;
	}
	pthread_mutex_unlock(&g_spy_mtx);
}

bool host_dma_stream_allocate(const stm32_dma_stream_t *dmastp,
		uint32_t priority, stm32_dmaisr_t func, void *param) {
	(void)priority;
	stm32_dma_stream_t *s = (stm32_dma_stream_t *)dmastp;
	if (s->allocated) {
		return true;
	}
	s->allocated = true;
	s->enabled = false;
	s->isr = func;
	s->isr_param = param;
	return false;
}

void host_dma_stream_release(const stm32_dma_stream_t *dmastp) {
	stm32_dma_stream_t *s = (stm32_dma_stream_t *)dmastp;
	s->allocated = false;
	s->enabled = false;
	s->isr = NULL;
	s->isr_param = NULL;
}

void host_dma_stream_set_peripheral(const stm32_dma_stream_t *dmastp, volatile void *addr) {
	((stm32_dma_stream_t *)dmastp)->periph = addr;
}

void host_dma_stream_set_memory0(const stm32_dma_stream_t *dmastp, const void *addr) {
	((stm32_dma_stream_t *)dmastp)->mem0 = addr;
}

void host_dma_stream_set_transaction_size(const stm32_dma_stream_t *dmastp, size_t n) {
	((stm32_dma_stream_t *)dmastp)->ndtr = n;
}

void host_dma_stream_set_mode(const stm32_dma_stream_t *dmastp, uint32_t mode) {
	((stm32_dma_stream_t *)dmastp)->mode = mode;
}

void host_dma_stream_enable(const stm32_dma_stream_t *dmastp) {
	stm32_dma_stream_t *s = (stm32_dma_stream_t *)dmastp;
	s->enabled = true;

	/* Trigger DMA completion on TX stream enable (which spi_lld always enables second) */
	if ((s->id == STM32_SPI_SPI1_TX_DMA_STREAM || s->id == STM32_SPI_SPI3_TX_DMA_STREAM) &&
			g_dma_sim_mode != DMA_SIM_OFF && g_dma_sim_mode != DMA_SIM_HOLD_HANG) {
		pthread_mutex_lock(&g_dma_mtx);
		g_dma_pending = true;
		pthread_cond_signal(&g_dma_cond);
		pthread_mutex_unlock(&g_dma_mtx);
	}
}

void host_dma_stream_disable(const stm32_dma_stream_t *dmastp) {
	stm32_dma_stream_t *s = (stm32_dma_stream_t *)dmastp;
	s->enabled = false;
	s->disable_count++;
}

static void invoke_isr_under_sys_lock(stm32_dmaisr_t isr, void *param, uint32_t flags) {
	pthread_mutex_lock(&g_sys_lock);
	g_in_isr = true;
	isr(param, flags);
	g_in_isr = false;
	pthread_mutex_unlock(&g_sys_lock);
}

static void *dma_worker_thread(void *arg) {
	(void)arg;
	for (;;) {
		pthread_mutex_lock(&g_dma_mtx);
		while (!g_dma_pending && !g_dma_worker_stop) {
			pthread_cond_wait(&g_dma_cond, &g_dma_mtx);
		}
		if (g_dma_worker_stop) {
			pthread_mutex_unlock(&g_dma_mtx);
			break;
		}
		g_dma_pending = false;
		dma_sim_mode_t mode = g_dma_sim_mode;
		uint32_t inject_sr = g_dma_inject_sr;
		bool arm_segv = g_arm_ovr_segv_before_error;
		pthread_mutex_unlock(&g_dma_mtx);

		SPIDriver *spid = &SPID1;
		const stm32_dma_stream_t *rx = spid->dmarx;
		const stm32_dma_stream_t *tx = spid->dmatx;

		if (mode == DMA_SIM_COMPLETE_OK) {
			if (tx->mem0 && tx->ndtr <= sizeof(g_last_tx_bytes)) {
				g_last_tx_count = (uint32_t)tx->ndtr;
				memcpy(g_last_tx_bytes, tx->mem0, tx->ndtr);
			}
			if ((rx->mode & STM32_DMA_CR_MINC) != 0 && rx->mem0 != NULL) {
				uint8_t *dst = (uint8_t *)(uintptr_t)rx->mem0;
				for (size_t i = 0; i < rx->ndtr; i++) {
					dst[i] = g_dma_echo_tx && i < g_last_tx_count
						? (uint8_t)(g_last_tx_bytes[0] ^ g_last_tx_bytes[i] ^ 0x3CU ^ i)
						: (uint8_t)(g_dma_rx_fill_base + i);
				}
			}
			invoke_isr_under_sys_lock(rx->isr, rx->isr_param, STM32_DMA_ISR_TCIF);
		} else if (mode == DMA_SIM_TX_TEIF || mode == DMA_SIM_TX_DMEIF) {
			if (arm_segv) {
				arm_ovr_watch(spid->spi, inject_sr);
			} else if (inject_sr != 0) {
				spid->spi->SR = inject_sr;
			}
			uint32_t fl = (mode == DMA_SIM_TX_TEIF) ? STM32_DMA_ISR_TEIF : STM32_DMA_ISR_DMEIF;
			invoke_isr_under_sys_lock(tx->isr, tx->isr_param, fl);
		} else if (mode == DMA_SIM_RX_TEIF || mode == DMA_SIM_RX_DMEIF) {
			if (arm_segv) {
				arm_ovr_watch(spid->spi, inject_sr);
			} else if (inject_sr != 0) {
				spid->spi->SR = inject_sr;
			}
			uint32_t fl = (mode == DMA_SIM_RX_TEIF) ? STM32_DMA_ISR_TEIF : STM32_DMA_ISR_DMEIF;
			invoke_isr_under_sys_lock(rx->isr, rx->isr_param, fl);
		}
	}
	return NULL;
}

/*---------------------------------------------------------------------------
 * Test helpers & fixture setup
 *---------------------------------------------------------------------------*/

static stm32_gpio_t g_nss_gpio = { .name = "NSS" };
static stm32_gpio_t g_sck_gpio = { .name = "SCK" };
static stm32_gpio_t g_mosi_gpio = { .name = "MOSI" };
static stm32_gpio_t g_miso_gpio = { .name = "MISO" };

static void reset_driver_fixture(void) {
	disarm_ovr_watch(g_spi1_regs);
	disarm_ovr_watch(g_spi3_regs);
	memset(g_spi1_regs, 0, sizeof(SPI_TypeDef));
	memset(g_spi3_regs, 0, sizeof(SPI_TypeDef));
	memset(host_dma_streams, 0, sizeof(host_dma_streams));
	for (int i = 0; i < 4; i++) {
		host_dma_streams[i].id = i;
	}
	spiInit();
	SPID1.spi = g_spi1_regs;
	SPID3.spi = g_spi3_regs;
	memset(&g_nss_gpio, 0, sizeof(g_nss_gpio));
	memset(&g_sck_gpio, 0, sizeof(g_sck_gpio));
	memset(&g_mosi_gpio, 0, sizeof(g_mosi_gpio));
	memset(&g_miso_gpio, 0, sizeof(g_miso_gpio));
	reset_pal_log();
	g_on_mutex_lock = NULL;
	g_on_mutex_lock_ctx = NULL;
	g_on_mutex_unlock = NULL;
	g_on_mutex_unlock_ctx = NULL;
	g_mutex_held_depth = 0;
	g_stop_while_bus_locked = 0;
	g_stop_calls = 0;
	g_allow_sys_halt = false;
	g_sys_halt_count = 0;
	g_suspend_timed_out = false;
	g_dma_inject_sr = 0;
	g_dma_echo_tx = false;
	g_arm_ovr_segv_before_error = false;
	g_dma_sim_mode = DMA_SIM_COMPLETE_OK;
}

static void init_spid1(transport_t *t) {
	transport_spi_hw_init(t, &SPID1, 5,
			&g_nss_gpio, 15,
			&g_sck_gpio, 3,
			&g_mosi_gpio, 5,
			&g_miso_gpio, 4,
			10500000);
}

/*---------------------------------------------------------------------------
 * Test 1: NSS driven high before push-pull output init
 *---------------------------------------------------------------------------*/
static void test_nss_high_before_pushpull_init(void) {
	reset_driver_fixture();
	transport_t t;
	memset(&t, 0, sizeof(t));

	init_spid1(&t);

	int set_pad_idx = -1;
	int set_mode_idx = -1;
	for (size_t i = 0; i < g_pal_event_count; i++) {
		if (g_pal_events[i].port == &g_nss_gpio && g_pal_events[i].pad == 15) {
			assert(g_pal_events[i].kind != PAL_OP_CLEAR_PAD);
			if (g_pal_events[i].kind == PAL_OP_SET_PAD && set_pad_idx < 0) {
				set_pad_idx = (int)i;
			}
			if (g_pal_events[i].kind == PAL_OP_SET_MODE && set_mode_idx < 0) {
				set_mode_idx = (int)i;
				assert((g_pal_events[i].mode & PAL_MODE_OUTPUT_PUSHPULL) != 0);
			}
		}
	}
	assert(set_pad_idx >= 0);
	assert(set_mode_idx > set_pad_idx);
	assert((g_nss_gpio.odr & (1U << 15)) != 0);
	assert(SPID1.state == SPI_READY);
	assert(SPID1.err_cb != NULL);
	assert(SPID1.app_arg == NULL);

	transport_deinit(&t);
	printf("PASS: test_nss_high_before_pushpull_init\n");
}

/*---------------------------------------------------------------------------
 * Test 2: Shared DMA buffer access strictly inside spiAcquireBus/spiReleaseBus
 *---------------------------------------------------------------------------*/
static void clobber_txd_on_lock(mutex_t *mp, void *ctx) {
	(void)mp;
	transport_t *t = (transport_t *)ctx;
	/* Simulate another caller overwriting txd while we waited for spiAcquireBus */
	memset(t->bus.spi_hw.txd, 0xA5, sizeof(t->bus.spi_hw.txd));
}

static void clobber_rxd_on_unlock(mutex_t *mp, void *ctx) {
	(void)mp;
	transport_t *t = (transport_t *)ctx;
	/* Simulate next caller overwriting rxd immediately after spiReleaseBus */
	memset(t->bus.spi_hw.rxd, 0xEE, sizeof(t->bus.spi_hw.rxd));
}

typedef struct {
	transport_t *t;
	int iters;
	uint8_t tag;
} stress_args_t;

static void *stress_reader_thread(void *arg) {
	stress_args_t *a = (stress_args_t *)arg;
	uint8_t rx[12];
	for (int i = 0; i < a->iters; i++) {
		uint8_t reg = (uint8_t)(0x20 + ((i + a->tag) & 0x1F));
		bool ok = transport_read_reg(a->t, 0, reg, rx, sizeof(rx));
		assert(ok);
		for (size_t k = 0; k < sizeof(rx); k++) {
			uint8_t expected = (uint8_t)((reg | 0x80U) ^ 0x00U ^ 0x3CU ^ (1U + k));
			assert(rx[k] == expected);
		}
	}
	return NULL;
}

static void *stress_writer_thread(void *arg) {
	stress_args_t *a = (stress_args_t *)arg;
	uint8_t tx[4];
	for (int i = 0; i < a->iters; i++) {
		uint8_t reg = (uint8_t)(0x10 + (i & 0x0F));
		for (size_t k = 0; k < sizeof(tx); k++) {
			tx[k] = (uint8_t)(a->tag + i + k);
		}
		bool ok = transport_write_reg(a->t, 0, reg, tx, sizeof(tx));
		assert(ok);
	}
	return NULL;
}

static void test_buffer_access_strictly_inside_bus_lock(void) {
	reset_driver_fixture();
	transport_t t;
	memset(&t, 0, sizeof(t));
	init_spid1(&t);

	/* Part A: deterministic mutex-boundary clobbering */
	g_on_mutex_lock = clobber_txd_on_lock;
	g_on_mutex_lock_ctx = &t;
	g_on_mutex_unlock = clobber_rxd_on_unlock;
	g_on_mutex_unlock_ctx = &t;
	g_dma_rx_fill_base = 0x30;

	uint8_t rx[6] = {0};
	assert(transport_read_reg(&t, 0, 0x0F, rx, sizeof(rx)));
	assert(g_last_tx_count == 1 + sizeof(rx));
	assert(g_last_tx_bytes[0] == (0x0F | 0x80));
	for (size_t i = 1; i < 1 + sizeof(rx); i++) {
		assert(g_last_tx_bytes[i] == 0x00);
	}
	for (size_t i = 0; i < sizeof(rx); i++) {
		assert(rx[i] == (uint8_t)(0x31 + i));
	}

	uint8_t tx[4] = { 0x11, 0x22, 0x33, 0x44 };
	assert(transport_write_reg(&t, 0, 0x9A, tx, sizeof(tx)));
	assert(g_last_tx_count == 1 + sizeof(tx));
	assert(g_last_tx_bytes[0] == (0x9A & ~0x80));
	for (size_t i = 0; i < sizeof(tx); i++) {
		assert(g_last_tx_bytes[1 + i] == tx[i]);
	}

	/* Part B: multi-threaded concurrent burst reads + writes */
	g_on_mutex_lock = NULL;
	g_on_mutex_unlock = NULL;
	g_dma_echo_tx = true;

	pthread_t th_r1, th_r2, th_w;
	stress_args_t a_r1 = { .t = &t, .iters = 600, .tag = 1 };
	stress_args_t a_r2 = { .t = &t, .iters = 600, .tag = 7 };
	stress_args_t a_w  = { .t = &t, .iters = 600, .tag = 0x40 };
	assert(pthread_create(&th_r1, NULL, stress_reader_thread, &a_r1) == 0);
	assert(pthread_create(&th_r2, NULL, stress_reader_thread, &a_r2) == 0);
	assert(pthread_create(&th_w,  NULL, stress_writer_thread, &a_w) == 0);
	pthread_join(th_r1, NULL);
	pthread_join(th_r2, NULL);
	pthread_join(th_w,  NULL);

	assert(g_mutex_held_depth == 0);
	transport_deinit(&t);
	printf("PASS: test_buffer_access_strictly_inside_bus_lock\n");
}

/*---------------------------------------------------------------------------
 * Test 3: deinit acquires bus, stops SPI, and clears err_cb / app_arg
 *---------------------------------------------------------------------------*/
typedef struct {
	transport_t *t;
	bool done;
} deinit_thread_args_t;

static void *deinit_worker(void *arg) {
	deinit_thread_args_t *a = (deinit_thread_args_t *)arg;
	transport_deinit(a->t);
	a->done = true;
	return NULL;
}

static void test_deinit_acquires_bus_and_clears_callbacks(void) {
	reset_driver_fixture();
	transport_t t;
	memset(&t, 0, sizeof(t));
	init_spid1(&t);

	/* Seed stale app_arg to verify deinit clears it */
	volatile bool dummy_flag = false;
	SPID1.app_arg = (void *)&dummy_flag;

	/* Hold the bus lock before spawning deinit to prove deinit waits on spiAcquireBus */
	spiAcquireBus(&SPID1);
	deinit_thread_args_t args = { .t = &t, .done = false };
	pthread_t th;
	assert(pthread_create(&th, NULL, deinit_worker, &args) == 0);

	struct timespec pause = { .tv_sec = 0, .tv_nsec = 20 * 1000 * 1000 };
	nanosleep(&pause, NULL);
	assert(g_stop_calls == 0);

	spiReleaseBus(&SPID1);
	pthread_join(th, NULL);

	assert(args.done);
	assert(g_stop_calls == 1);
	assert(g_stop_while_bus_locked == 1);
	assert(g_mutex_held_depth == 0);
	assert(SPID1.state == SPI_STOP);
	assert(SPID1.err_cb == NULL);
	assert(SPID1.app_arg == NULL);

	/* Calling error hook after deinit must hit osalSysHalt, not dangling spi_err_cb */
	g_allow_sys_halt = true;
	SPIDriver *spid = &SPID1;
	STM32_SPI_DMA_ERROR_HOOK(spid);
	assert(g_sys_halt_count == 1);
	assert(!dummy_flag);
	g_allow_sys_halt = false;

	/* read_reg / write_reg after deinit must fail safely without hanging or leaking lock */
	uint8_t buf[2] = { 0x55, 0x66 };
	assert(!transport_read_reg(&t, 0, 0x0F, buf, 2));
	assert(!transport_write_reg(&t, 0, 0x0F, buf, 2));
	assert(g_mutex_held_depth == 0);
	assert(SPID1.app_arg == NULL);

	printf("PASS: test_deinit_acquires_bus_and_clears_callbacks\n");
}

/*---------------------------------------------------------------------------
 * Test 4: TX DMA error unblocks spiExchange / spiSend without hanging
 *---------------------------------------------------------------------------*/
static int g_end_cb_count = 0;
static int g_err_cb_count = 0;
static void spy_end_cb(SPIDriver *spip) {
	(void)spip;
	g_end_cb_count++;
}
static void spy_err_cb(SPIDriver *spip) {
	(void)spip;
	g_err_cb_count++;
}

static void test_tx_dma_error_unblocks_exchange_and_send(void) {
	reset_driver_fixture();
	transport_t t;
	memset(&t, 0, sizeof(t));
	init_spid1(&t);

	/* TX TEIF during read_reg (spiExchange) */
	g_dma_sim_mode = DMA_SIM_TX_TEIF;
	uint8_t rx[6] = { 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA };
	bool ok = transport_read_reg(&t, 0, 0x22, rx, sizeof(rx));
	assert(!ok);
	assert(!g_suspend_timed_out);
	assert(SPID1.state == SPI_READY);
	assert(SPID1.app_arg == NULL);
	assert(g_mutex_held_depth == 0);
	assert(!SPID1.dmarx->enabled);
	assert(!SPID1.dmatx->enabled);
	/* rx caller buffer untouched on error */
	for (size_t i = 0; i < sizeof(rx); i++) {
		assert(rx[i] == 0xAA);
	}

	/* TX DMEIF during write_reg (spiSend) */
	g_dma_sim_mode = DMA_SIM_TX_DMEIF;
	uint8_t tx[4] = { 1, 2, 3, 4 };
	ok = transport_write_reg(&t, 0, 0x23, tx, sizeof(tx));
	assert(!ok);
	assert(!g_suspend_timed_out);
	assert(SPID1.state == SPI_READY);
	assert(SPID1.app_arg == NULL);
	assert(g_mutex_held_depth == 0);
	assert(!SPID1.dmarx->enabled);
	assert(!SPID1.dmatx->enabled);

	/* Subsequent transfer succeeds cleanly */
	g_dma_sim_mode = DMA_SIM_COMPLETE_OK;
	g_dma_rx_fill_base = 0x70;
	ok = transport_read_reg(&t, 0, 0x24, rx, sizeof(rx));
	assert(ok);
	for (size_t i = 0; i < sizeof(rx); i++) {
		assert(rx[i] == (uint8_t)(0x71 + i));
	}

	/* Stale RX IRQ arriving with flags == 0 after TX error must not fire end_cb twice */
	transport_deinit(&t);
	SPIConfig async_cfg = {
		.end_cb = spy_end_cb,
		.ssport = &g_nss_gpio,
		.sspad = 15,
		.cr1 = 0,
	};
	g_end_cb_count = 0;
	g_err_cb_count = 0;
	g_dma_sim_mode = DMA_SIM_OFF;
	SPID1.err_cb = spy_err_cb;
	spiStart(&SPID1, &async_cfg);
	spiStartExchange(&SPID1, 4, tx, rx);
	assert(SPID1.state == SPI_ACTIVE);
	invoke_isr_under_sys_lock(SPID1.dmatx->isr, SPID1.dmatx->isr_param, STM32_DMA_ISR_TEIF);
	assert(g_err_cb_count == 1);
	assert(g_end_cb_count == 1);
	assert(SPID1.state == SPI_READY);
	invoke_isr_under_sys_lock(SPID1.dmarx->isr, SPID1.dmarx->isr_param, 0);
	assert(g_err_cb_count == 1);
	assert(g_end_cb_count == 1);
	spiStop(&SPID1);

	printf("PASS: test_tx_dma_error_unblocks_exchange_and_send\n");
}

/*---------------------------------------------------------------------------
 * Test 5: RX and TX DMA errors clear SPI_SR_OVR / SPI_SR_RXNE via DR then SR
 *---------------------------------------------------------------------------*/
static void test_rx_and_tx_dma_error_clears_spi_sr_ovr_and_dr(void) {
	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_sigaction = ovr_segv_handler;
	sa.sa_flags = SA_SIGINFO;
	struct sigaction old_sa;
	assert(sigaction(SIGSEGV, &sa, &old_sa) == 0);

	reset_driver_fixture();
	transport_t t;
	memset(&t, 0, sizeof(t));
	init_spid1(&t);

	uint8_t rx[4] = {0};

	/* RX DMA TEIF with SPI_SR_OVR | SPI_SR_RXNE set */
	g_arm_ovr_segv_before_error = true;
	g_dma_inject_sr = SPI_SR_OVR | SPI_SR_RXNE;
	g_dma_sim_mode = DMA_SIM_RX_TEIF;
	assert(!transport_read_reg(&t, 0, 0x0F, rx, sizeof(rx)));
	disarm_ovr_watch(g_spi1_regs);
	assert(g_ovr_dr_reads >= 1);
	assert(g_ovr_sr_reads >= 2);
	assert(g_ovr_cleared_by_seq);
	assert((g_spi1_regs->SR & (SPI_SR_OVR | SPI_SR_RXNE)) == 0);

	/* RX DMA DMEIF with only SPI_SR_OVR set */
	g_dma_inject_sr = SPI_SR_OVR;
	g_dma_sim_mode = DMA_SIM_RX_DMEIF;
	assert(!transport_read_reg(&t, 0, 0x0F, rx, sizeof(rx)));
	disarm_ovr_watch(g_spi1_regs);
	assert(g_ovr_dr_reads >= 1);
	assert(g_ovr_cleared_by_seq);
	assert((g_spi1_regs->SR & (SPI_SR_OVR | SPI_SR_RXNE)) == 0);

	/* TX DMA TEIF with SPI_SR_OVR | SPI_SR_RXNE set */
	g_dma_inject_sr = SPI_SR_OVR | SPI_SR_RXNE;
	g_dma_sim_mode = DMA_SIM_TX_TEIF;
	assert(!transport_read_reg(&t, 0, 0x0F, rx, sizeof(rx)));
	disarm_ovr_watch(g_spi1_regs);
	assert(g_ovr_dr_reads >= 1);
	assert(g_ovr_cleared_by_seq);
	assert((g_spi1_regs->SR & (SPI_SR_OVR | SPI_SR_RXNE)) == 0);

	/* Subsequent normal transfer succeeds */
	g_arm_ovr_segv_before_error = false;
	g_dma_inject_sr = 0;
	g_dma_sim_mode = DMA_SIM_COMPLETE_OK;
	g_dma_rx_fill_base = 0x40;
	assert(transport_read_reg(&t, 0, 0x0F, rx, sizeof(rx)));
	assert(rx[0] == 0x41 && rx[3] == 0x44);

	transport_deinit(&t);
	assert(sigaction(SIGSEGV, &old_sa, NULL) == 0);
	printf("PASS: test_rx_and_tx_dma_error_clears_spi_sr_ovr_and_dr\n");
}

int main(void) {
	g_page_size = (size_t)sysconf(_SC_PAGESIZE);
	g_spi_regs_map_size = 2 * g_page_size;
	assert(sizeof(SPI_TypeDef) <= g_spi_regs_map_size);
	assert(offsetof(SPI_TypeDef, DR) >= g_page_size);

	g_spi1_regs = mmap(NULL, g_spi_regs_map_size, PROT_READ | PROT_WRITE,
			MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	g_spi3_regs = mmap(NULL, g_spi_regs_map_size, PROT_READ | PROT_WRITE,
			MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	assert(g_spi1_regs != MAP_FAILED && g_spi3_regs != MAP_FAILED);

	pthread_t dma_th;
	assert(pthread_create(&dma_th, NULL, dma_worker_thread, NULL) == 0);

	test_nss_high_before_pushpull_init();
	test_buffer_access_strictly_inside_bus_lock();
	test_deinit_acquires_bus_and_clears_callbacks();
	test_tx_dma_error_unblocks_exchange_and_send();
	test_rx_and_tx_dma_error_clears_spi_sr_ovr_and_dr();

	pthread_mutex_lock(&g_dma_mtx);
	g_dma_worker_stop = true;
	pthread_cond_signal(&g_dma_cond);
	pthread_mutex_unlock(&g_dma_mtx);
	pthread_join(dma_th, NULL);

	munmap(g_spi1_regs, g_spi_regs_map_size);
	munmap(g_spi3_regs, g_spi_regs_map_size);

	printf("ALL SPI HW TRANSPORT TESTS PASSED\n");
	return 0;
}
