#ifndef TEST_STUB_COMMANDS_H_
#define TEST_STUB_COMMANDS_H_

#include <stdbool.h>
#include <stdint.h>
#include "datatypes.h"

void commands_send_samples(uint8_t *data, unsigned int len);
void commands_send_packet(unsigned char *data, unsigned int len);
void commands_printf(const char *format, ...);
void commands_send_mcconf(COMM_PACKET_ID packet_id, mc_configuration *mcconf, void (*reply_func)(unsigned char *data, unsigned int len));

#endif
