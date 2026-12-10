#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>

#include "mempools.h"

static pthread_mutex_t g_sys_mutex = PTHREAD_MUTEX_INITIALIZER;
static int g_sys_lock_depth = 0;
static unsigned long g_sys_lock_calls = 0;
static unsigned long g_sys_unlock_calls = 0;

void chMtxObjectInit(mutex_t *mp) {
	mp->locked = 0;
}

void chMtxLock(mutex_t *mp) {
	assert(mp->locked == 0);
	mp->locked = 1;
}

void chMtxUnlock(mutex_t *mp) {
	assert(mp->locked == 1);
	mp->locked = 0;
}

void chSysLock(void) {
	assert(pthread_mutex_lock(&g_sys_mutex) == 0);
	assert(g_sys_lock_depth == 0);
	g_sys_lock_depth = 1;
	g_sys_lock_calls++;
}

void chSysUnlock(void) {
	assert(g_sys_lock_depth == 1);
	g_sys_lock_depth = 0;
	g_sys_unlock_calls++;
	assert(pthread_mutex_unlock(&g_sys_mutex) == 0);
}

static void test_exhaustion_and_reuse(void) {
	mc_configuration *mcs[MEMPOOLS_MCCONF_NUM];
	app_configuration *apps[MEMPOOLS_APPCONF_NUM];
	unsigned long locks_before = g_sys_lock_calls;

	for (int i = 0; i < MEMPOOLS_MCCONF_NUM; i++) {
		mcs[i] = mempools_alloc_mcconf();
		assert(mcs[i] != NULL);
		for (int j = 0; j < i; j++) {
			assert(mcs[i] != mcs[j]);
		}
	}
	assert(g_sys_lock_calls > locks_before);
	assert(g_sys_lock_calls == g_sys_unlock_calls);
	assert(mempools_mcconf_allocated_num() == MEMPOOLS_MCCONF_NUM);
	assert(mempools_alloc_mcconf() == NULL);
	assert(mempools_mcconf_highest() == MEMPOOLS_MCCONF_NUM);
	assert(g_sys_lock_calls == g_sys_unlock_calls);

	mempools_free_mcconf(NULL);
	mempools_free_mcconf(mcs[3]);
	assert(mempools_mcconf_allocated_num() == MEMPOOLS_MCCONF_NUM - 1);
	mcs[3] = mempools_alloc_mcconf();
	assert(mcs[3] != NULL);
	assert(mempools_alloc_mcconf() == NULL);
	for (int i = 0; i < MEMPOOLS_MCCONF_NUM; i++) {
		mempools_free_mcconf(mcs[i]);
	}
	assert(mempools_mcconf_allocated_num() == 0);

	for (int i = 0; i < MEMPOOLS_APPCONF_NUM; i++) {
		apps[i] = mempools_alloc_appconf();
		assert(apps[i] != NULL);
		for (int j = 0; j < i; j++) {
			assert(apps[i] != apps[j]);
		}
	}
	assert(mempools_appconf_allocated_num() == MEMPOOLS_APPCONF_NUM);
	assert(mempools_alloc_appconf() == NULL);
	assert(mempools_appconf_highest() == MEMPOOLS_APPCONF_NUM);

	mempools_free_appconf(NULL);
	mempools_free_appconf(apps[1]);
	assert(mempools_appconf_allocated_num() == MEMPOOLS_APPCONF_NUM - 1);
	apps[1] = mempools_alloc_appconf();
	assert(apps[1] != NULL);
	assert(mempools_alloc_appconf() == NULL);
	for (int i = 0; i < MEMPOOLS_APPCONF_NUM; i++) {
		mempools_free_appconf(apps[i]);
	}
	assert(mempools_appconf_allocated_num() == 0);
	assert(g_sys_lock_calls == g_sys_unlock_calls);
}

typedef struct {
	unsigned int tid;
	unsigned long exhaustions;
} worker_ctx_t;

static void *worker_fn(void *arg) {
	worker_ctx_t *ctx = (worker_ctx_t *)arg;
	for (int iter = 0; iter < 5000; iter++) {
		mc_configuration *mc = mempools_alloc_mcconf();
		if (mc) {
			mc->l_current_max = (float)ctx->tid;
			assert(mc->l_current_max == (float)ctx->tid);
			mempools_free_mcconf(mc);
		} else {
			ctx->exhaustions++;
		}

		app_configuration *app = mempools_alloc_appconf();
		if (app) {
			app->controller_id = (uint8_t)ctx->tid;
			assert(app->controller_id == (uint8_t)ctx->tid);
			mempools_free_appconf(app);
		} else {
			ctx->exhaustions++;
		}
	}
	return NULL;
}

static void test_concurrent_contention(void) {
	enum { NTHREADS = 12 };
	pthread_t threads[NTHREADS];
	worker_ctx_t ctx[NTHREADS];

	for (unsigned int i = 0; i < NTHREADS; i++) {
		ctx[i].tid = i + 1;
		ctx[i].exhaustions = 0;
		assert(pthread_create(&threads[i], NULL, worker_fn, &ctx[i]) == 0);
	}
	for (unsigned int i = 0; i < NTHREADS; i++) {
		assert(pthread_join(threads[i], NULL) == 0);
	}

	assert(mempools_mcconf_allocated_num() == 0);
	assert(mempools_appconf_allocated_num() == 0);
	assert(g_sys_lock_calls == g_sys_unlock_calls);
	assert(g_sys_lock_depth == 0);
}

int main(void) {
	mempools_init();
	test_exhaustion_and_reuse();
	test_concurrent_contention();
	printf("mempools host test passed (sys_lock_calls=%lu)\n", g_sys_lock_calls);
	return 0;
}
