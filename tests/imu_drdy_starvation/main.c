#include "ch.h"
#include "drdy.h"
#include "hal.h"
#include "imu_thread.h"
#include "stm32f4xx_conf.h"
#include "timer.h"
#include "utils_math.h"

#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

stm32_gpio_t sim_gpioa;
EXTI_TypeDef sim_exti;

struct thread { pthread_t pt; tfunc_t fn; void *arg; bool started; };
static thread_t g_thd;
static drdy_t g_drdy;

typedef struct {
	uint16_t rate_hz;
	bool use_drdy, cpu_bound, fail_reads;
	uint64_t dma_us, work_us, alt_work_us, drdy_period_us, initial_phase_us;
	uint32_t spike_iter;
	uint64_t spike_work_us;
	uint32_t phase2_iter, phase2_settle_iter;
	uint64_t phase2_work_us;
	uint32_t target_iters;
} case_cfg_t;

static struct {
	pthread_mutex_t mu;
	pthread_cond_t main_cv, thd_cv;
	uint64_t time_us, next_drdy_us, non_dma_idle_us;
	uint64_t last_full_yield_us, max_starve_gap_us;
	uint64_t last_systick_yield_us, max_systick_starve_gap_us;
	uint64_t systick_idle_ticks;
	uint32_t sleeps, long_sleeps, iters, seq, sleeps_settled;
	tprio_t created_prio;
	float min_dt_s, max_dt_s, sum_dt_s;
	bool drdy_armed, drdy_pin_high, reached, terminate;
	case_cfg_t cfg;
} sim;

void utils_byte_to_binary(int x, char *b) {
	for (int i = 0; i < 8; i++) b[7 - i] = ((x >> i) & 1) ? '1' : '0';
	b[8] = '\0';
}

uint32_t timer_time_now(void) { return (uint32_t)(sim.time_us * 14ULL); }
float timer_calc_diff(uint32_t a, uint32_t b) { return (float)(b - a) / 14000000.0f; }
systime_t chVTGetSystemTimeX(void) { return (systime_t)(sim.time_us / 100ULL); }
systime_t chVTTimeElapsedSinceX(systime_t s) { return chVTGetSystemTimeX() - s; }

static void service_drdy_edge_locked(void) {
	// Model latched DRDY (LSM6DS3TR-C / LSM6DSV32X default): rising edge only fires
	// if INT1 is low; once high it stays latched until read_sample() reads the sensor.
	if (sim.drdy_armed && sim.cfg.drdy_period_us && sim.time_us >= sim.next_drdy_us) {
		while (sim.next_drdy_us <= sim.time_us) sim.next_drdy_us += sim.cfg.drdy_period_us;
		if (!sim.drdy_pin_high) {
			sim.drdy_pin_high = true;
			g_drdy.timestamp = (uint32_t)(sim.time_us * 14ULL);
			g_drdy.int_count++;
			if (g_drdy.sem.sem.s_cnt <= 0) g_drdy.sem.sem.s_cnt = 1;
		}
	}
}

static void record_sleep_stats_locked(uint64_t start_us) {
	uint64_t dur = sim.time_us - start_us;
	sim.non_dma_idle_us += dur;
	uint64_t ticks_crossed = (sim.time_us / 100ULL) - (start_us / 100ULL);
	if (ticks_crossed > 0) {
		sim.systick_idle_ticks += ticks_crossed;
		uint64_t st_gap = start_us - sim.last_systick_yield_us;
		if (st_gap > sim.max_systick_starve_gap_us) sim.max_systick_starve_gap_us = st_gap;
		sim.last_systick_yield_us = sim.time_us;
	}
	if (dur >= 100ULL) {
		uint64_t gap = start_us - sim.last_full_yield_us;
		if (gap > sim.max_starve_gap_us) sim.max_starve_gap_us = gap;
		sim.last_full_yield_us = sim.time_us;
	}
}

static void advance_locked(uint64_t target_us, bool non_dma_sleep) {
	uint64_t start_us = sim.time_us;
	while (sim.time_us < target_us) {
		uint64_t next = target_us;
		if (sim.drdy_armed && sim.cfg.drdy_period_us && sim.next_drdy_us < next)
			next = sim.next_drdy_us;
		sim.time_us = next;
		service_drdy_edge_locked();
	}
	if (non_dma_sleep) record_sleep_stats_locked(start_us);
}

void chBSemObjectInit(binary_semaphore_t *b, bool taken) { b->sem.s_cnt = taken ? 0 : 1; }
void chBSemSignalI(binary_semaphore_t *b) { if (b->sem.s_cnt <= 0) b->sem.s_cnt = 1; }
void chBSemSignal(binary_semaphore_t *b) {
	pthread_mutex_lock(&sim.mu);
	if (b->sem.s_cnt <= 0) b->sem.s_cnt = 1;
	pthread_cond_broadcast(&sim.thd_cv);
	pthread_mutex_unlock(&sim.mu);
}

msg_t chBSemWaitTimeout(binary_semaphore_t *b, systime_t time) {
	pthread_mutex_lock(&sim.mu);
	if (b->sem.s_cnt > 0) { b->sem.s_cnt--; pthread_mutex_unlock(&sim.mu); return MSG_OK; }
	// Quantize semaphore timeout to SysTick boundaries matching ChibiOS virtual timers.
	uint64_t end = ((sim.time_us / 100ULL) + (uint64_t)time) * 100ULL;
	uint64_t wake = (sim.drdy_armed && !sim.drdy_pin_high && b == &g_drdy.sem &&
		sim.cfg.drdy_period_us && sim.next_drdy_us < end) ? sim.next_drdy_us : end;
	advance_locked(wake, true);
	msg_t r = (b->sem.s_cnt > 0) ? (b->sem.s_cnt--, MSG_OK) : MSG_TIMEOUT;
	pthread_mutex_unlock(&sim.mu);
	return r;
}

static void *trampoline(void *p) { ((thread_t *)p)->fn(((thread_t *)p)->arg); return NULL; }
thread_t *chThdCreateStatic(void *w, size_t sz, tprio_t prio, tfunc_t fn, void *arg) {
	(void)w; (void)sz;
	pthread_mutex_lock(&sim.mu);
	sim.created_prio = prio;
	pthread_mutex_unlock(&sim.mu);
	g_thd = (thread_t){ .fn = fn, .arg = arg, .started = true };
	assert(pthread_create(&g_thd.pt, NULL, trampoline, &g_thd) == 0);
	return &g_thd;
}
void chThdTerminate(thread_t *t) {
	(void)t; pthread_mutex_lock(&sim.mu); sim.terminate = true;
	pthread_cond_broadcast(&sim.thd_cv); pthread_mutex_unlock(&sim.mu);
}
msg_t chThdWait(thread_t *t) {
	if (t && t->started) { pthread_join(t->pt, NULL); t->started = false; }
	return MSG_OK;
}
bool chThdShouldTerminateX(void) {
	pthread_mutex_lock(&sim.mu); bool r = sim.terminate; pthread_mutex_unlock(&sim.mu); return r;
}
void chThdSleep(systime_t ticks) {
	if (!ticks) return;
	pthread_mutex_lock(&sim.mu);
	uint64_t end = ((sim.time_us / 100ULL) + ticks) * 100ULL;
	sim.sleeps++;
	if (end - sim.time_us >= 100ULL) sim.long_sleeps++;
	advance_locked(end, true);
	pthread_mutex_unlock(&sim.mu);
}

static uint16_t max_rate(transport_t *t) { (void)t; return 10000; }
static bool tr_read(transport_t *t, uint8_t a, uint8_t r, uint8_t *x, size_t n) {
	(void)t; (void)a; (void)r; (void)x; (void)n; return true;
}
static const transport_interface_t spi_hw_iface = {
	.name = "spi-hw", .cpu_bound = false, .max_sample_rate = max_rate, .read_reg = tr_read,
};
static const transport_interface_t bb_iface = {
	.name = "i2c-bb", .cpu_bound = true, .max_sample_rate = max_rate, .read_reg = tr_read,
};

static void checkpoint_locked(void) {
	sim.iters++;
	if (sim.cfg.phase2_iter && sim.iters == sim.cfg.phase2_iter)
		sim.cfg.work_us = sim.cfg.phase2_work_us;
	if (sim.cfg.phase2_settle_iter && sim.iters == sim.cfg.phase2_settle_iter)
		sim.sleeps_settled = sim.sleeps;
	if (sim.iters >= sim.cfg.target_iters) {
		sim.reached = true;
		pthread_cond_signal(&sim.main_cv);
		while (!sim.terminate && sim.iters >= sim.cfg.target_iters)
			pthread_cond_wait(&sim.thd_cv, &sim.mu);
	}
}

static bool dev_read(imu_device_t *d, float a[3], float g[3], float m[3]) {
	(void)d; pthread_mutex_lock(&sim.mu);
	if (sim.cfg.dma_us) advance_locked(sim.time_us + sim.cfg.dma_us, false);
	if (sim.cfg.fail_reads) {
		uint64_t rem = 100ULL - (sim.time_us % 100ULL);
		if (rem > 5ULL) advance_locked(sim.time_us + (rem - 5ULL), false);
		checkpoint_locked();
		pthread_mutex_unlock(&sim.mu);
		return false;
	}
	// Reading the sensor registers deasserts latched INT1.
	sim.drdy_pin_high = false;
	float v = (float)(++sim.seq);
	a[0] = v; a[1] = v + 0.1f; a[2] = v + 0.2f;
	g[0] = -v; g[1] = v * 0.5f; g[2] = v * 0.25f;
	m[0] = m[1] = m[2] = 0.0f;
	pthread_mutex_unlock(&sim.mu);
	return true;
}
static void dev_drdy(imu_device_t *d, bool en) {
	(void)d; pthread_mutex_lock(&sim.mu);
	sim.drdy_armed = en; sim.drdy_pin_high = false;
	if (en && sim.cfg.drdy_period_us) {
		sim.next_drdy_us = sim.time_us +
			(sim.cfg.initial_phase_us ? sim.cfg.initial_phase_us : sim.cfg.drdy_period_us);
	}
	pthread_mutex_unlock(&sim.mu);
}
static const imu_device_interface_t imu_iface = {
	.name = "sim-imu", .read_sample = dev_read, .enable_drdy_output = dev_drdy,
};

static void sample_cb(float *a, float *g, float *m, float dt) {
	(void)a; (void)g; (void)m;
	pthread_mutex_lock(&sim.mu);
	assert(dt > 0.0f);
	if (sim.iters > 0) {
		if (dt < sim.min_dt_s) sim.min_dt_s = dt;
		if (dt > sim.max_dt_s) sim.max_dt_s = dt;
		sim.sum_dt_s += dt;
	}
	uint64_t w = sim.cfg.work_us;
	if (sim.cfg.alt_work_us && (sim.iters & 1U)) w = sim.cfg.alt_work_us;
	if (sim.cfg.spike_iter && sim.iters == sim.cfg.spike_iter) w = sim.cfg.spike_work_us;
	if (w) advance_locked(sim.time_us + w, false);
	checkpoint_locked();
	pthread_mutex_unlock(&sim.mu);
}

static void run_case(const case_cfg_t *c) {
	pthread_mutex_lock(&sim.mu);
	sim.time_us = sim.next_drdy_us = sim.non_dma_idle_us = 0;
	sim.last_full_yield_us = sim.max_starve_gap_us = 0;
	sim.last_systick_yield_us = sim.max_systick_starve_gap_us = sim.systick_idle_ticks = 0;
	sim.sleeps = sim.long_sleeps = sim.iters = sim.seq = sim.sleeps_settled = 0;
	sim.created_prio = 0;
	sim.min_dt_s = 1e9f; sim.max_dt_s = 0.0f; sim.sum_dt_s = 0.0f;
	sim.drdy_armed = sim.drdy_pin_high = sim.reached = sim.terminate = false;
	sim.cfg = *c;
	pthread_mutex_unlock(&sim.mu);

	transport_t tr = { .interface = c->cpu_bound ? &bb_iface : &spi_hw_iface };
	imu_device_t dev = { .interface = &imu_iface, .transport = &tr };
	drdy_bind(&g_drdy, &sim_gpioa, 5);
	imu_thread_set_device(&dev, c->rate_hz, c->use_drdy ? &g_drdy : NULL);
	imu_thread_start(sample_cb);
	pthread_mutex_lock(&sim.mu);
	while (!sim.reached) pthread_cond_wait(&sim.main_cv, &sim.mu);
	uint64_t tail_gap = sim.time_us - sim.last_full_yield_us;
	if (tail_gap > sim.max_starve_gap_us) sim.max_starve_gap_us = tail_gap;
	uint64_t st_tail = sim.time_us - sim.last_systick_yield_us;
	if (st_tail > sim.max_systick_starve_gap_us) sim.max_systick_starve_gap_us = st_tail;
	pthread_mutex_unlock(&sim.mu);
	imu_thread_stop();
}

int main(void) {
	pthread_mutex_init(&sim.mu, NULL);
	pthread_cond_init(&sim.main_cv, NULL);
	pthread_cond_init(&sim.thd_cv, NULL);

	// 1. 6.66 kHz normal latched DRDY (40% idle): zero forced sleeps, zero timeouts, NORMALPRIO + 2
	run_case(&(case_cfg_t){ .rate_hz = 6667, .use_drdy = true, .dma_us = 10, .work_us = 80, .drdy_period_us = 150, .target_iters = 200 });
	assert(sim.created_prio == NORMALPRIO + 2 && sim.sleeps == 0 && drdy_timeout_count(&g_drdy) == 0);

	// 2. 8 kHz latched DRDY single spike: absorbed with zero forced sleeps and zero timeouts
	run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 60, .spike_iter = 20, .spike_work_us = 150, .drdy_period_us = 125, .target_iters = 200 });
	assert(sim.sleeps == 0 && drdy_timeout_count(&g_drdy) == 0);

	// 3. 8 kHz sustained latched DRDY overrun: bounded starvation (<= 2.2 ms incl. startup window),
	//    >= 10% idle, monotonic dt integrating to total elapsed wall time, zero DRDY timeouts
	run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 160, .drdy_period_us = 125, .target_iters = 300 });
	assert(sim.long_sleeps >= 20 && sim.max_starve_gap_us <= 2200ULL &&
		sim.max_systick_starve_gap_us <= 2200ULL &&
		sim.non_dma_idle_us * 100ULL >= sim.time_us * 10ULL &&
		sim.min_dt_s > 0.0f && sim.max_dt_s <= 0.0006f &&
		sim.sum_dt_s >= (float)sim.time_us * 0.95e-6f &&
		sim.sum_dt_s <= (float)sim.time_us * 1.05e-6f &&
		drdy_timeout_count(&g_drdy) == 0);

	// 4. 8 kHz transient latched DRDY overrun: recovers cleanly without latching or timeouts
	run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 160, .phase2_iter = 60, .phase2_work_us = 50, .phase2_settle_iter = 80, .drdy_period_us = 125, .target_iters = 250 });
	assert(sim.sleeps_settled > 0 && sim.sleeps == sim.sleeps_settled && drdy_timeout_count(&g_drdy) == 0);

	// 5. 8 kHz alternating latched DRDY overruns (130 us / 110 us): bounded starvation (<= 2.2 ms)
	run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 120, .alt_work_us = 100, .drdy_period_us = 125, .target_iters = 300 });
	assert(sim.long_sleeps >= 20 && sim.max_starve_gap_us <= 2200ULL &&
		sim.max_systick_starve_gap_us <= 2200ULL && drdy_timeout_count(&g_drdy) == 0);

	// 6. 10 kHz timed 95 us (meets every deadline, only 5 us sleep): bounded starvation (<= 2 ms)
	run_case(&(case_cfg_t){ .rate_hz = 10000, .use_drdy = false, .dma_us = 10, .work_us = 85, .target_iters = 300 });
	assert(sim.long_sleeps >= 20 && sim.max_starve_gap_us <= 2000ULL);

	// 7. 10 kHz timed 105 us (already sleeps 95 us per 200 us = 5 kHz): keeps full 5 kHz, no extra yield
	run_case(&(case_cfg_t){ .rate_hz = 10000, .use_drdy = false, .dma_us = 10, .work_us = 95, .target_iters = 200 });
	assert(sim.sleeps == 200 && sim.time_us <= 41000ULL);

	// 8. 10 kHz timed 195 us (phase-locked missed deadline, 5 us sleep): bounded starvation (<= 2 ms)
	run_case(&(case_cfg_t){ .rate_hz = 10000, .use_drdy = false, .dma_us = 10, .work_us = 185, .target_iters = 200 });
	assert(sim.long_sleeps >= 20 && sim.max_starve_gap_us <= 2000ULL);

	// 9. Persistent read failures near SysTick edge: chThdSleep(2) yields >= 100 us every time
	run_case(&(case_cfg_t){ .rate_hz = 1000, .use_drdy = false, .fail_reads = true, .dma_us = 10, .target_iters = 100 });
	assert(sim.long_sleeps == 100 && sim.max_starve_gap_us <= 300ULL && sim.max_systick_starve_gap_us <= 300ULL);

	// 10. cpu_bound == true (NORMALPRIO): unaffected by elevated headroom yield
	run_case(&(case_cfg_t){ .rate_hz = 1000, .use_drdy = true, .cpu_bound = true, .dma_us = 0, .work_us = 160, .drdy_period_us = 125, .target_iters = 100 });
	assert(sim.created_prio == NORMALPRIO && sim.sleeps == 0 && drdy_timeout_count(&g_drdy) == 0);

	// 11. 100 Hz slow callback (2.5 ms) in both DRDY and timed modes: no extra yields, zero timeouts
	for (int m = 0; m < 2; m++) {
		run_case(&(case_cfg_t){ .rate_hz = 100, .use_drdy = (m == 0), .dma_us = 10, .work_us = 2500, .drdy_period_us = 10000, .target_iters = 30 });
		assert(drdy_timeout_count(&g_drdy) == 0 && (m != 0 || sim.sleeps == 0));
	}

	// 12. 8 kHz DRDY SysTick phase-lock (10 us DMA + 102 us work, 13 us wait @ 14 us phase):
	//     8 * 13 us = 104 us/1 ms exceeds idle_s, but 0 SysTick edges cross without idle_ticks check.
	run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 102, .drdy_period_us = 125, .initial_phase_us = 14, .target_iters = 300 });
	assert(sim.long_sleeps >= 20 && sim.max_systick_starve_gap_us <= 2200ULL &&
		sim.max_starve_gap_us <= 2200ULL && drdy_timeout_count(&g_drdy) == 0);

	// 13. Full 100-phase sweep (1..100 us) of the 8 kHz / 112 us active / 13 us wait case
	for (uint64_t ph = 1; ph <= 100; ph++) {
		run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 102, .drdy_period_us = 125, .initial_phase_us = ph, .target_iters = 160 });
		assert(sim.max_systick_starve_gap_us <= 2200ULL &&
			sim.non_dma_idle_us * 100ULL >= sim.time_us * 8ULL &&
			drdy_timeout_count(&g_drdy) == 0);
	}

	// 14. Late-onset starvation: normal 60 us work for 100 iters, then 160 us overrun for 200 iters.
	//     With a 1 ms window, worst-case transition spans <= 2 windows (~2.2 ms).
	run_case(&(case_cfg_t){ .rate_hz = 8000, .use_drdy = true, .dma_us = 10, .work_us = 60, .phase2_iter = 100, .phase2_work_us = 160, .drdy_period_us = 125, .target_iters = 300 });
	assert(sim.long_sleeps >= 20 && sim.max_systick_starve_gap_us <= 2500ULL &&
		drdy_timeout_count(&g_drdy) == 0);

	printf("ALL 14 TESTS PASSED (incl. 100-phase SysTick sweep)\n");
	return 0;
}
