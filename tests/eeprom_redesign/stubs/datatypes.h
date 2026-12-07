#ifndef TEST_STUB_DATATYPES_H_
#define TEST_STUB_DATATYPES_H_

#include <stdint.h>

#define EEPROM_VARS_HW      32
#define EEPROM_VARS_CUSTOM  256

typedef struct {
	uint8_t raw[64];
} mc_configuration;

typedef struct {
	uint8_t raw[32];
} app_configuration;

typedef struct {
	uint8_t raw[16];
} backup_data;

#endif
