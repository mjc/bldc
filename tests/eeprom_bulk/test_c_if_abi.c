#include <assert.h>
#include <string.h>

#define IS_VESC_LIB
#include "vesc_c_if.h"

// Pointers are 8 bytes on 64-bit host builds, so the 2048-byte .libif limit
// only applies on 32-bit targets (it is always asserted in lispif_c_lib.c).
#if defined(__SIZEOF_POINTER__) && __SIZEOF_POINTER__ <= 4
_Static_assert(sizeof(vesc_c_if) <= 2048,
		"vesc_c_if exceeds 2048-byte .libif region");
#endif
_Static_assert(offsetof(vesc_c_if, store_eeprom_vars) ==
		offsetof(vesc_c_if, mc_get_input_voltage) + sizeof(((vesc_c_if *)0)->mc_get_input_voltage),
		"store_eeprom_vars must be appended immediately after mc_get_input_voltage");

bool test_host_store_single_u32(uint32_t raw, int address);
bool test_host_store_bulk_u32(const uint32_t *raw_vals, int start_address, size_t count);

static bool dummy_set_command_handler(void (*func)(unsigned char *data, unsigned int len,
		void (*reply_func)(unsigned char *data, unsigned int len))) {
	(void)func;
	return true;
}

static bool lib_store_single_shim(eeprom_var *v, int address) {
	assert(v != NULL);
	return test_host_store_single_u32(v->as_u32, address);
}

static bool lib_store_bulk_shim(const eeprom_var *values, int start_address, size_t count) {
	assert(values != NULL);
	assert(count <= 256U);
	uint32_t raw[256];
	for (size_t i = 0; i < count; i++) {
		raw[i] = values[i].as_u32;
	}
	return test_host_store_bulk_u32(raw, start_address, count);
}

size_t test_c_if_size(void) {
	return sizeof(vesc_c_if);
}

size_t test_c_if_store_eeprom_vars_offset(void) {
	return offsetof(vesc_c_if, store_eeprom_vars);
}

bool test_c_if_native_capability_store(bool populate_bulk, const uint32_t *raw_vals,
		int start_address, size_t count) {
	assert(count <= 256U);

	union {
		vesc_c_if cif;
		unsigned char pad[sizeof(vesc_c_if) > 2048 ? sizeof(vesc_c_if) : 2048];
	} libif_tbl;

	memset(libif_tbl.pad, 0, sizeof(libif_tbl.pad));
	libif_tbl.cif.store_eeprom_var = lib_store_single_shim;
	libif_tbl.cif.set_command_handler = dummy_set_command_handler;
	if (populate_bulk) {
		libif_tbl.cif.store_eeprom_vars = lib_store_bulk_shim;
	}

	assert((libif_tbl.cif.store_eeprom_vars != NULL) == populate_bulk);

	eeprom_var vars[256];
	for (size_t i = 0; i < count; i++) {
		vars[i].as_u32 = raw_vals[i];
	}

	if (libif_tbl.cif.store_eeprom_vars != NULL) {
		return libif_tbl.cif.store_eeprom_vars(vars, start_address, count);
	}

	for (size_t i = 0; i < count; i++) {
		eeprom_var single = vars[i];
		if (!libif_tbl.cif.store_eeprom_var(&single, start_address + (int)i)) {
			return false;
		}
	}
	return true;
}
