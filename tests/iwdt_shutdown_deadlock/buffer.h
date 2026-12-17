#ifndef TEST_BUFFER_H_
#define TEST_BUFFER_H_
#include <stdint.h>
uint32_t buffer_get_uint32(const uint8_t *buffer, int32_t *index);
uint16_t buffer_get_uint16(const uint8_t *buffer, int32_t *index);
#endif
