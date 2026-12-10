#ifndef SHUTDOWN_TEST_HW_H_
#define SHUTDOWN_TEST_HW_H_

#include <stdbool.h>

#define HW_SHUTDOWN_HOLD_ON() ((void)0)
#define HW_SHUTDOWN_HOLD_OFF() test_hw_shutdown_hold_off()
#define HW_SAMPLE_SHUTDOWN() test_hw_sample_shutdown()
#define ENABLE_GATE() ((void)0)
#define DISABLE_GATE() test_hw_disable_gate()

void test_hw_shutdown_hold_off(void);
bool test_hw_sample_shutdown(void);
void test_hw_disable_gate(void);

#endif
