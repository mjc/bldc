#ifndef CH_H_
#define CH_H_

#include <stdbool.h>
#include <stdint.h>

typedef uint32_t systime_t;
typedef int32_t msg_t;
typedef int32_t cnt_t;

#define MSG_OK       ((msg_t)0)
#define MSG_TIMEOUT  ((msg_t)-1)
#define MSG_RESET    ((msg_t)-2)

#define TIME_IMMEDIATE ((systime_t)0)
#define TIME_INFINITE  ((systime_t)-1)

#define CH_CFG_ST_FREQUENCY 10000U

#define CH_IRQ_HANDLER(name) void name(void)
void test_irq_prologue(void);
void test_irq_epilogue(void);
#define CH_IRQ_PROLOGUE() test_irq_prologue()
#define CH_IRQ_EPILOGUE() test_irq_epilogue()

typedef struct {
	cnt_t cnt;
	bool has_waiter;
} binary_semaphore_t;

void chBSemObjectInit(binary_semaphore_t *bsp, bool taken);
void chBSemResetI(binary_semaphore_t *bsp, bool taken);
msg_t chBSemWaitTimeoutS(binary_semaphore_t *bsp, systime_t timeout);
void chBSemSignalI(binary_semaphore_t *bsp);
void chBSemSignal(binary_semaphore_t *bsp);

void chSysLock(void);
void chSysUnlock(void);
void chSysLockFromISR(void);
void chSysUnlockFromISR(void);
void chSchRescheduleS(void);
systime_t chVTGetSystemTimeX(void);

#endif /* CH_H_ */
