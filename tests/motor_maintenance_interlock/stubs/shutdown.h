#ifndef TEST_STUB_SHUTDOWN_H_
#define TEST_STUB_SHUTDOWN_H_

#include <stdbool.h>

#define SHUTDOWN_RESET() ((void)0)
void shutdown_set_sampling_disabled_stub(bool disabled);
#define SHUTDOWN_SET_SAMPLING_DISABLED(d) shutdown_set_sampling_disabled_stub(d)

#endif
