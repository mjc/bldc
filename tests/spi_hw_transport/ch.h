#ifndef CH_H_
#define CH_H_

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>

typedef uint32_t msg_t;
#define MSG_OK ((msg_t)0)

typedef struct {
	pthread_mutex_t mtx;
	bool initialized;
} mutex_t;

typedef struct {
	pthread_mutex_t mtx;
	pthread_cond_t cond;
	bool woken;
	bool initialized;
} host_waiter_t;

typedef host_waiter_t *thread_reference_t;

#endif /* CH_H_ */
