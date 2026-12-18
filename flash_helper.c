/*
	Copyright 2016 - 2022 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#pragma GCC optimize ("Os")

#include "flash_helper.h"
#include "ch.h"
#include "hal.h"
#include "stm32f4xx_conf.h"
#include "utils_sys.h"
#include "mc_interface.h"
#include "timeout.h"
#include "hw.h"
#include "crc.h"
#include "buffer.h"
#include <string.h>

#ifdef USE_LISPBM
#include "lispif.h"
#endif

/*
 * Defines
 */
#define FLASH_SECTORS							12
#define BOOTLOADER_BASE							11
#define APP_BASE								0
#define NEW_APP_BASE							8
#define NEW_APP_SECTORS							3
#define APP_FLASH_SIZE							(ADDR_FLASH_SECTOR_8 - ADDR_FLASH_SECTOR_0)
#define NEW_APP_MAX_SIZE						(ADDR_FLASH_SECTOR_11 - ADDR_FLASH_SECTOR_8)
#define BOOTLOADER_SECTOR_SIZE					(ADDR_FLASH_END - ADDR_FLASH_SECTOR_11)
#define APP_MAX_SIZE							(1024 * 128 * 4 - 8) // Note that the bootloader needs 8 extra bytes
#define QMLUI_BASE								9
#define LISP_BASE								10
#define LISP_CONST_BASE							8
#define CODE_SECTOR_SIZE						(1024U * 128U)
#define QMLUI_MAX_SIZE							(1024 * 128 - 8)
#define LISP_MAX_SIZE							(1024 * 128 - 8)

// Base address of the Flash sectors
#define ADDR_FLASH_SECTOR_0    					((uint32_t)0x08000000) // Base @ of Sector 0, 16 Kbytes
#define ADDR_FLASH_SECTOR_1    					((uint32_t)0x08004000) // Base @ of Sector 1, 16 Kbytes
#define ADDR_FLASH_SECTOR_2    					((uint32_t)0x08008000) // Base @ of Sector 2, 16 Kbytes
#define ADDR_FLASH_SECTOR_3						((uint32_t)0x0800C000) // Base @ of Sector 3, 16 Kbytes
#define ADDR_FLASH_SECTOR_4    					((uint32_t)0x08010000) // Base @ of Sector 4, 64 Kbytes
#define ADDR_FLASH_SECTOR_5    					((uint32_t)0x08020000) // Base @ of Sector 5, 128 Kbytes
#define ADDR_FLASH_SECTOR_6     				((uint32_t)0x08040000) // Base @ of Sector 6, 128 Kbytes
#define ADDR_FLASH_SECTOR_7     				((uint32_t)0x08060000) // Base @ of Sector 7, 128 Kbytes
#define ADDR_FLASH_SECTOR_8     				((uint32_t)0x08080000) // Base @ of Sector 8, 128 Kbytes
#define ADDR_FLASH_SECTOR_9 				    ((uint32_t)0x080A0000) // Base @ of Sector 9, 128 Kbytes
#define ADDR_FLASH_SECTOR_10				    ((uint32_t)0x080C0000) // Base @ of Sector 10, 128 Kbytes
#define ADDR_FLASH_SECTOR_11				    ((uint32_t)0x080E0000) // Base @ of Sector 11, 128 Kbytes
#define ADDR_FLASH_END						    ((uint32_t)0x08100000)

#define VECTOR_TABLE_ADDRESS					((uint32_t*)ADDR_FLASH_SECTOR_0)
#define VECTOR_TABLE_SIZE						((uint32_t)(ADDR_FLASH_SECTOR_1 - ADDR_FLASH_SECTOR_0))
#define EEPROM_EMULATION_SIZE					((uint32_t)(ADDR_FLASH_SECTOR_4 - ADDR_FLASH_SECTOR_2))

#define APP_START_ADDRESS						((uint32_t*)(ADDR_FLASH_SECTOR_3))
#define APP_SIZE								((uint32_t)(APP_MAX_SIZE - VECTOR_TABLE_SIZE - EEPROM_EMULATION_SIZE))

#define	APP_CRC_WAS_CALCULATED_FLAG				((uint32_t)0x00000000)
#define	APP_CRC_WAS_CALCULATED_FLAG_ADDRESS		((uint32_t*)(ADDR_FLASH_SECTOR_0 + APP_MAX_SIZE - 8))
#define APP_CRC_ADDRESS							((uint32_t*)(ADDR_FLASH_SECTOR_0 + APP_MAX_SIZE - 4))

#define ERASE_VOLTAGE_RANGE						(uint8_t)((PWR->CSR & PWR_CSR_PVDO) ? VoltageRange_2 : VoltageRange_3)

typedef struct {
	uint32_t crc_flag;
	uint32_t crc;
} crc_info_t;

// Make sure the app image has the CRC bits set to '1' to later write the flag and CRC.
const crc_info_t __attribute__((section (".crcinfo"))) crc_info = {0xFFFFFFFF, 0xFFFFFFFF};

// Private functions
typedef enum {
	FLASH_REGION_LISP_CONST = 0, // Sector 8, 128 KiB
	FLASH_REGION_QMLUI      = 1, // Sector 9, 128 KiB
	FLASH_REGION_LISP       = 2, // Sector 10, 128 KiB
	FLASH_REGION_NVM        = 3, // Sector 11, 128 KiB (package NVM)
	FLASH_REGION_NEW_APP    = 4, // Sectors 8-10, 384 KiB
	FLASH_REGION_BOOTLOADER = 7, // Sector 11, 128 KiB (bootloader)
} flash_region_t;

typedef enum {
	FLASH_OP_NORMAL = 0,
	FLASH_OP_BL_WRITE,
	FLASH_OP_NVM,
} flash_op_mode_t;

static bool range_in_bounds(uint32_t offset, uint32_t len, uint32_t limit, const void *buf);
static uint16_t erase_sectors(uint32_t first_idx, uint32_t count, bool arm_bl);
static uint16_t write_region(flash_region_t region, uint32_t offset, uint8_t *data, uint32_t len);
static void qmlui_check(int ind);

// Private variables
typedef struct {
	bool check_done;
	bool ok;
} _code_checks;

static _code_checks code_checks[3] = {0};
static const uint8_t code_sectors[3] = {QMLUI_BASE, LISP_BASE, LISP_CONST_BASE};
static bool bootloader_write_armed = false;

// Private constants
static const uint32_t flash_addr[FLASH_SECTORS] = {
		ADDR_FLASH_SECTOR_0,
		ADDR_FLASH_SECTOR_1,
		ADDR_FLASH_SECTOR_2,
		ADDR_FLASH_SECTOR_3,
		ADDR_FLASH_SECTOR_4,
		ADDR_FLASH_SECTOR_5,
		ADDR_FLASH_SECTOR_6,
		ADDR_FLASH_SECTOR_7,
		ADDR_FLASH_SECTOR_8,
		ADDR_FLASH_SECTOR_9,
		ADDR_FLASH_SECTOR_10,
		ADDR_FLASH_SECTOR_11
};
static const uint16_t flash_sector[FLASH_SECTORS] = {
		FLASH_Sector_0,
		FLASH_Sector_1,
		FLASH_Sector_2,
		FLASH_Sector_3,
		FLASH_Sector_4,
		FLASH_Sector_5,
		FLASH_Sector_6,
		FLASH_Sector_7,
		FLASH_Sector_8,
		FLASH_Sector_9,
		FLASH_Sector_10,
		FLASH_Sector_11
};

uint16_t flash_helper_erase_new_app(uint32_t new_app_size) {
#ifdef USE_LISPBM
	lispif_stop();
#endif
	uint32_t count = 0U;
	if (new_app_size > 0U) {
		uint32_t total = (new_app_size > NEW_APP_MAX_SIZE - 6U) ? NEW_APP_MAX_SIZE : (new_app_size + 6U);
		count = (total + CODE_SECTOR_SIZE - 1U) / CODE_SECTOR_SIZE;
	}
	return erase_sectors(NEW_APP_BASE, count, false);
}

uint16_t flash_helper_erase_bootloader(void) {
	return erase_sectors(BOOTLOADER_BASE, 1U, true);
}

uint16_t flash_helper_write_new_app_data(uint32_t offset, uint8_t *data, uint32_t len) {
	if (offset >= NEW_APP_MAX_SIZE) {
		return write_region(FLASH_REGION_BOOTLOADER, offset - NEW_APP_MAX_SIZE, data, len);
	}
	return write_region(FLASH_REGION_NEW_APP, offset, data, len);
}

uint16_t flash_helper_erase_code(int ind) {
	if ((unsigned int)ind >= 3U) {
		return FLASH_ERROR_OPERATION;
	}
#ifdef USE_LISPBM
	if (ind != CODE_IND_QML) {
		lispif_stop();
	}
#endif

	const uint32_t *ptr = (const uint32_t *)flash_helper_code_data_raw(ind);
	const uint32_t *end = ptr + (1024 * 128 / 4);

	do {
		if (*ptr++ != 0xFFFFFFFFU) {
			code_checks[ind].check_done = false;
			code_checks[ind].ok = false;
			return erase_sectors(code_sectors[ind], 1U, false);
		}
	} while (ptr != end);

	return FLASH_COMPLETE;
}

uint16_t flash_helper_write_code(int ind, uint32_t offset, uint8_t *data, uint32_t len) {
	if ((unsigned int)ind >= 3U) {
		return FLASH_ERROR_OPERATION;
	}
	code_checks[ind].check_done = false;
	code_checks[ind].ok = false;
	return write_region((flash_region_t)(code_sectors[ind] - NEW_APP_BASE), offset, data, len);
}

uint8_t* flash_helper_code_data(int ind) {
	qmlui_check(ind);

	if (code_checks[ind].check_done && code_checks[ind].ok) {
		return (uint8_t*)(flash_addr[code_sectors[ind]]) + 8;
	} else {
		return 0;
	}
}

uint8_t* flash_helper_code_data_raw(int ind) {
	return (uint8_t*)flash_addr[code_sectors[ind]];
}

uint32_t flash_helper_code_size(int ind) {
	qmlui_check(ind);

	if (code_checks[ind].check_done && code_checks[ind].ok) {
		uint8_t *base = (uint8_t*)(flash_addr[code_sectors[ind]]);
		int32_t index = 0;
		return buffer_get_uint32(base, &index);
	} else {
		return 0;
	}
}

uint16_t flash_helper_code_flags(int ind) {
	qmlui_check(ind);

	if (code_checks[ind].check_done && code_checks[ind].ok) {
		uint8_t *base = (uint8_t*)(flash_addr[code_sectors[ind]]);
		int32_t index = 6;
		return buffer_get_uint16(base, &index);
	} else {
		return 0;
	}
}

/**
 * Stop the system and jump to the bootloader.
 */
static bool valid_vectors(const void *vec, uint32_t base, uint32_t size) {
	uint32_t msp, reset;
	memcpy(&msp, vec, sizeof(msp));
	memcpy(&reset, (const uint8_t *)vec + 4U, sizeof(reset));
	if ((msp & 3U) != 0U || ((msp - 0x20000001U) >= 0x20000U && (msp - 0x10000001U) >= 0x10000U)) {
		return false;
	}
	uint32_t reset_off = reset - base;
	return (reset & 1U) != 0U && reset_off >= 9U && reset_off < size;
}

static __attribute__((noinline)) bool bootloader_present(void) {
	return valid_vectors((const void *)ADDR_FLASH_SECTOR_11, ADDR_FLASH_SECTOR_11, BOOTLOADER_SECTOR_SIZE);
}

static uint32_t read_bits_msb(const uint8_t *in, uint32_t *bit_pos, uint32_t n) {
	uint32_t pos = *bit_pos;
	*bit_pos = pos + n;
	uint32_t val = 0U;
	while (n--) {
		val = (val << 1) | ((in[pos >> 3] >> (7U - (pos & 7U))) & 1U);
		pos++;
	}
	return val;
}

static bool valid_heatshrink_app(const uint8_t *in, uint32_t in_len) {
	uint8_t vec[8] = {0};
	uint32_t bit_pos = 0U;
	uint32_t total_bits = in_len << 3;
	uint32_t polled = 0U;

	while (bit_pos < total_bits) {
		if (read_bits_msb(in, &bit_pos, 1U)) {
			if (total_bits - bit_pos < 8U) {
				break;
			}
			uint8_t c = (uint8_t)read_bits_msb(in, &bit_pos, 8U);
			if (polled >= APP_FLASH_SIZE) {
				return false;
			}
			if (polled < 8U) {
				vec[polled] = c;
			}
			polled++;
		} else {
			if (total_bits - bit_pos < 18U) {
				break;
			}
			uint32_t br = read_bits_msb(in, &bit_pos, 18U);
			uint32_t neg_offset = (br >> 5) + 1U;
			uint32_t count = (br & 31U) + 1U;
			if (count > APP_FLASH_SIZE - polled) {
				return false;
			}
			while (polled < 8U && count > 0U) {
				vec[polled] = (neg_offset <= polled) ? vec[polled - neg_offset] : 0U;
				polled++;
				count--;
			}
			polled += count;
		}
	}

	return valid_vectors(vec, ADDR_FLASH_SECTOR_0, polled);
}

static bool new_app_ready_for_bootloader(void) {
	if (!bootloader_present()) {
		return false;
	}

	const uint8_t *staged = (const uint8_t *)ADDR_FLASH_SECTOR_8;
	uint32_t raw;
	uint16_t crc;
	memcpy(&raw, staged, sizeof(raw));
	memcpy(&crc, staged + 4U, sizeof(crc));
	raw = __builtin_bswap32(raw);
	crc = __builtin_bswap16(crc);

	uint8_t tag = (uint8_t)(raw >> 24);
	uint32_t sz = raw & 0x00FFFFFFU;
	if ((tag != 0U && tag != 0xCCU) || sz == 0U || sz > (NEW_APP_MAX_SIZE - 6U)) {
		return false;
	}

	staged += 6U;
	if (crc16((unsigned char *)staged, sz) != crc) {
		return false;
	}

	return (tag == 0U) ? valid_vectors(staged, ADDR_FLASH_SECTOR_0, sz) :
			valid_heatshrink_app(staged, sz);
}

void flash_helper_jump_to_bootloader(void) {
	typedef void (*pFunction)(void);

	if (!new_app_ready_for_bootloader()) {
		return;
	}

	mc_interface_release_motor_override();
	usbDisconnectBus(&USBD1);
	usbStop(&USBD1);

	sdStop(&HW_UART_DEV);
	palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN, PAL_MODE_INPUT);
	palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN, PAL_MODE_INPUT);

	// Disable watchdog
	timeout_configure_IWDT_slowest();

	chSysDisable();

	if (!new_app_ready_for_bootloader()) {
		NVIC_SystemReset();
	}

	const volatile uint32_t *bl = (const volatile uint32_t *)ADDR_FLASH_SECTOR_11;
	pFunction jump_to_bootloader = (pFunction)bl[1];

	// Clear pending interrupts
	SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk;

	// Disable all interrupts
	for (int i = 0; i < 8; i++) {
		NVIC->ICER[i] = NVIC->IABR[i];
	}

	// Set stack pointer
	__set_MSP(bl[0]);

	// Jump to the bootloader
	jump_to_bootloader();
}

uint8_t* flash_helper_get_sector_address(uint32_t fsector) {
	uint8_t *res = 0;

	for (int i = 0;i < FLASH_SECTORS;i++) {
		if (flash_sector[i] == fsector) {
			res = (uint8_t *)flash_addr[i];
			break;
		}
	}

	return res;
}

/**
  * @brief  Compute the CRC of the application code to verify its integrity
  * @retval FAULT_CODE_NONE or FAULT_CODE_FLASH_CORRUPTION
  */
uint32_t flash_helper_verify_flash_memory(void) {
	uint32_t crc;
	// Look for a flag indicating that the CRC was previously computed.
	// If it is blank (0xFFFFFFFF), calculate and store the CRC.
	if(APP_CRC_WAS_CALCULATED_FLAG_ADDRESS[0] == APP_CRC_WAS_CALCULATED_FLAG) {
		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_CRC, ENABLE);
		crc32_reset();

		// compute vector table (sector 0)
		crc32(VECTOR_TABLE_ADDRESS, (VECTOR_TABLE_SIZE) / 4);

		// skip emulated EEPROM (sector 1 and 2)

		// compute application code
		crc = crc32(APP_START_ADDRESS, (APP_SIZE) / 4);

		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_CRC, DISABLE);

		// A CRC over the full image should return zero.
		return (crc == 0) ? FAULT_CODE_NONE : FAULT_CODE_FLASH_CORRUPTION;
	} else {
		FLASH_Unlock();
		FLASH_ClearFlag(FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
				FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

		// Write the flag to indicate CRC has been computed.
		uint16_t res = FLASH_ProgramWord((uint32_t)APP_CRC_WAS_CALCULATED_FLAG_ADDRESS, APP_CRC_WAS_CALCULATED_FLAG);
		if (res != FLASH_COMPLETE) {
			FLASH_Lock();
			return FAULT_CODE_FLASH_CORRUPTION;
		}

		// Compute flash crc including the new flag
		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_CRC, ENABLE);
		crc32_reset();

		// compute vector table (sector 0)
		crc32(VECTOR_TABLE_ADDRESS, (VECTOR_TABLE_SIZE) / 4);

		// skip emulated EEPROM (sector 1 and 2)

		// compute application code
		crc = crc32(APP_START_ADDRESS, (APP_SIZE - 4) / 4);

		RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_CRC, DISABLE);

		//Store CRC
		res = FLASH_ProgramWord((uint32_t)APP_CRC_ADDRESS, crc);
		if (res != FLASH_COMPLETE) {
			FLASH_Lock();
			return FAULT_CODE_FLASH_CORRUPTION;
		}
		FLASH_Lock();

		// reboot
		NVIC_SystemReset();
		return FAULT_CODE_NONE;
	}
}

uint32_t flash_helper_verify_flash_memory_chunk(void) {
	static uint32_t index = 0;
	uint32_t chunk_size = 1024;
	uint32_t res = FAULT_CODE_NONE;
	uint32_t crc = 0;
	uint32_t tot_bytes = VECTOR_TABLE_SIZE + APP_SIZE;

	// Make sure RCC_AHB1Periph_CRC is enabled
	if (index == 0) {
		crc32_reset();
	}

	if ((index + chunk_size) >= tot_bytes) {
		chunk_size = tot_bytes - index;
	}

	if (index < VECTOR_TABLE_SIZE) {
		crc32(VECTOR_TABLE_ADDRESS + index / 4, chunk_size / 4);
	} else {
		crc = crc32(APP_START_ADDRESS + (index - VECTOR_TABLE_SIZE) / 4, chunk_size / 4);
	}

	index += chunk_size;
	if (index >= tot_bytes) {
		index = 0;
		if (crc != 0) {
			res = FAULT_CODE_FLASH_CORRUPTION;
		}
	}

	return res;
}

uint32_t flash_helper_app_crc(void) {
	return *APP_CRC_ADDRESS;
}

static bool range_in_bounds(uint32_t offset, uint32_t len, uint32_t limit, const void *buf) {
	return !(len && !buf) && offset <= limit && len <= limit - offset;
}

static bool flash_op_allowed(flash_op_mode_t mode) {
	if (mode == FLASH_OP_BL_WRITE) {
		return bootloader_write_armed;
	}
	bootloader_write_armed = false;
	return mode != FLASH_OP_NVM || !bootloader_present();
}

static uint16_t flash_op_begin(flash_op_mode_t mode) {
	if (!flash_op_allowed(mode)) {
		return FLASH_ERROR_OPERATION;
	}

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();

	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return 100;
	}

	utils_sys_lock_cnt();
	if (!flash_op_allowed(mode)) {
		utils_sys_unlock_cnt();
		return FLASH_ERROR_OPERATION;
	}

	timeout_configure_IWDT_slowest();
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
			FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	return 0;
}

static __attribute__((noinline)) uint16_t flash_op_end(uint16_t res) {
	FLASH_Lock();
	timeout_configure_IWDT();
	mc_interface_ignore_input_both(res == FLASH_COMPLETE ? 100 : 5000);
	utils_sys_unlock_cnt();
	return res;
}

static uint16_t erase_sectors(uint32_t first_idx, uint32_t count, bool arm_bl) {
	uint16_t err = flash_op_begin((!arm_bl && first_idx == BOOTLOADER_BASE) ? FLASH_OP_NVM : FLASH_OP_NORMAL);
	if (err) {
		return err;
	}
	if (first_idx == NEW_APP_BASE && count > 0U) {
		memset(code_checks, 0, sizeof(code_checks));
	}
	uint16_t res = FLASH_COMPLETE;
	for (uint32_t i = 0; i < count; i++) {
		res = FLASH_EraseSector(flash_sector[first_idx + i], ERASE_VOLTAGE_RANGE);
		if (res != FLASH_COMPLETE) {
			break;
		}
	}
	uint32_t acr = FLASH->ACR;
	if (acr & (FLASH_ACR_ICEN | FLASH_ACR_DCEN)) {
		uint32_t dis = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
		FLASH->ACR = dis;
		FLASH->ACR = dis | FLASH_ACR_ICRST | FLASH_ACR_DCRST;
		FLASH->ACR = dis;
		FLASH->ACR = acr;
		__DSB();
		__ISB();
	}
	if (arm_bl) {
		bootloader_write_armed = (res == FLASH_COMPLETE);
	}
	return flash_op_end(res);
}

static uint16_t write_region(flash_region_t region, uint32_t offset, uint8_t *data, uint32_t len) {
	uint32_t limit = (region == FLASH_REGION_NEW_APP) ? NEW_APP_MAX_SIZE : CODE_SECTOR_SIZE;
	if (!range_in_bounds(offset, len, limit, data)) {
		return FLASH_ERROR_OPERATION;
	}
	bool bl_write = (region == FLASH_REGION_BOOTLOADER);
	uint16_t err = flash_op_begin(bl_write ? FLASH_OP_BL_WRITE : (region == FLASH_REGION_NVM ? FLASH_OP_NVM : FLASH_OP_NORMAL));
	if (err) {
		return err;
	}
	if (region == FLASH_REGION_NEW_APP && len > 0U) {
		memset(code_checks, 0, sizeof(code_checks));
	}
	uint32_t addr = ADDR_FLASH_SECTOR_8 + (((uint32_t)region & 3U) << 17) + offset;
	uint16_t res = FLASH_COMPLETE;
	if (bl_write) {
		for (uint32_t i = 0; i < len; i++) {
			uint8_t cur = *(const uint8_t *)(addr + i);
			if (cur != 0xFF && cur != data[i]) {
				res = FLASH_ERROR_OPERATION;
				break;
			}
		}
	}
	if (res == FLASH_COMPLETE) {
		for (uint32_t i = 0; i < len; i++) {
			if (bl_write && *(const uint8_t *)(addr + i) == data[i]) {
				continue;
			}
			res = FLASH_ProgramByte(addr + i, data[i]);
			if (res != FLASH_COMPLETE) {
				break;
			}
		}
	}
	return flash_op_end(res);
}

static void qmlui_check(int ind) {
	if (code_checks[ind].check_done) {
		return;
	}

	uint8_t *base = (uint8_t*)(flash_addr[code_sectors[ind]]);
	int32_t index = 0;
	uint32_t qmlui_len = buffer_get_uint32(base, &index);
	uint16_t qmlui_crc = buffer_get_uint16(base, &index);

	if (qmlui_len <= QMLUI_MAX_SIZE) {
		uint16_t crc_calc = crc16(base + index, qmlui_len + 2); // CRC includes the 2 byte flags
		code_checks[ind].ok = crc_calc == qmlui_crc;
	} else {
		code_checks[ind].ok = false;
	}

	code_checks[ind].check_done = true;
}

#define VESC_IF_NVM_REGION_SIZE	(ADDR_FLASH_SECTOR_11 - ADDR_FLASH_SECTOR_10)

/**
  * @brief  Reads len bytes to v from nvm at address
  * @param	v: array of bytes to which the result will be written
  * @param	len: number of bytes to read
  * @param	address: address of the first byte
  * @retval Boolean indicating success or failure
  */
bool flash_helper_read_nvm(uint8_t *v, unsigned int len, unsigned int address) {
	if (!range_in_bounds(address, len, VESC_IF_NVM_REGION_SIZE, v)) {
		return false;
	}

	if (len) {
		memcpy(v, (uint8_t*)(ADDR_FLASH_SECTOR_11 + address), len);
	}

	return true;
}

/**
  * @brief  Writes len bytes from v to nvm at address
  * @param	v: array of bytes to write
  * @param	len: number of bytes to write
  * @param	address: address of the first byte
  * @retval Boolean indicating success or failure
  */
bool flash_helper_write_nvm(uint8_t *v, unsigned int len, unsigned int address) {
	return write_region(FLASH_REGION_NVM, address, v, len) == FLASH_COMPLETE;
}

/**
  * @brief  Erase region of NVM used by packages.
  * @retval Boolean indicating success or failure
  */
bool flash_helper_wipe_nvm(void) {
	return erase_sectors(BOOTLOADER_BASE, 1U, false) == FLASH_COMPLETE;
}
