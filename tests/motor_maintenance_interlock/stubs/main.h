#ifndef MAIN_H_
#define MAIN_H_

#include <stdint.h>

typedef struct {
	uint32_t reset_flags;
} crash_info_t;

extern crash_info_t crash_info;

#endif
