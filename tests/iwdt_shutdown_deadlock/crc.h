#ifndef TEST_CRC_H_
#define TEST_CRC_H_
#include <stdint.h>
uint16_t crc16(uint8_t *buf, unsigned int len);
void crc32_reset(void);
uint32_t crc32(const uint32_t *buf, uint32_t len);
#endif
