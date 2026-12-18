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

// Low 2 bits = sector offset from Sector 8 (0..3).
// Bit 2 distinguishes STAGE (4) / NVM (7) from code slots (0..2) / BOOT (3).
// Bit 3 (8) marks an erase operation.
#define FLASH_OP_ERASE							8U
typedef enum {
	OP_WRITE_CONST = 0,
	OP_WRITE_QML   = 1,
	OP_WRITE_LISP  = 2,
	OP_WRITE_BOOT  = 3,
	OP_WRITE_STAGE = 4,
	OP_WRITE_NVM   = 7,
	OP_ERASE_BOOT  = FLASH_OP_ERASE | OP_WRITE_BOOT,
	OP_ERASE_STAGE = FLASH_OP_ERASE | OP_WRITE_STAGE,
	OP_ERASE_NVM   = FLASH_OP_ERASE | OP_WRITE_NVM,
} flash_op_t;

// Private functions
static inline uint32_t code_sector_off(int ind) {
	return (ind == CODE_IND_LISP_CONST) ? 0U : (uint32_t)(ind + 1);
}
static uint16_t flash_op(flash_op_t op, uint32_t offset, uint8_t *data, uint32_t len);

// Private variables
// 0 = unchecked, 1 = invalid, 2 = valid
static uint8_t code_checks[3] = {0};
static volatile bool bootloader_write_armed = false;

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

	if (new_app_size > 2U * CODE_SECTOR_SIZE) {
		new_app_size = 2U * CODE_SECTOR_SIZE;
	}
	uint32_t count = 0U;
	if (new_app_size > 0U) {
		count = ((new_app_size + 5U) >> 17) + 1U;
	}

	return flash_op(OP_ERASE_STAGE, 0U, NULL, count);
}

uint16_t flash_helper_erase_bootloader(void) {
	return flash_op(OP_ERASE_BOOT, 0U, NULL, 1U);
}

uint16_t flash_helper_write_new_app_data(uint32_t offset, uint8_t *data, uint32_t len) {
	if (offset >= NEW_APP_MAX_SIZE) {
		return flash_op(OP_WRITE_BOOT, offset - NEW_APP_MAX_SIZE, data, len);
	}
	return flash_op(OP_WRITE_STAGE, offset, data, len);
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
			return flash_op((flash_op_t)(FLASH_OP_ERASE | code_sector_off(ind)), 0U, NULL, 1U);
		}
	} while (ptr != end);

	return FLASH_COMPLETE;
}

uint16_t flash_helper_write_code(int ind, uint32_t offset, uint8_t *data, uint32_t len) {
	if ((unsigned int)ind >= 3U) {
		return FLASH_ERROR_OPERATION;
	}
	return flash_op((flash_op_t)code_sector_off(ind), offset, data, len);
}

static uint8_t* code_base_checked(int ind) {
	uint8_t *base = flash_helper_code_data_raw(ind);
	if (!base) {
		return 0;
	}
	if (!code_checks[ind]) {
		uint32_t len;
		uint16_t crc;
		memcpy(&len, base, sizeof(len));
		memcpy(&crc, base + 4, sizeof(crc));
		len = __builtin_bswap32(len);
		crc = __builtin_bswap16(crc);
		code_checks[ind] = (len <= QMLUI_MAX_SIZE && crc16(base + 6, len + 2) == crc) ? 2U : 1U;
	}
	return (code_checks[ind] == 2U) ? base : 0;
}

uint8_t* flash_helper_code_data(int ind) {
	uint8_t *base = code_base_checked(ind);
	return base ? base + 8 : 0;
}

uint8_t* flash_helper_code_data_raw(int ind) {
	if ((unsigned int)ind >= 3U) {
		return 0;
	}
	return (uint8_t *)(ADDR_FLASH_SECTOR_8 + (code_sector_off(ind) << 17));
}

uint32_t flash_helper_code_size(int ind) {
	uint8_t *base = code_base_checked(ind);
	if (!base) {
		return 0;
	}
	uint32_t sz;
	memcpy(&sz, base, sizeof(sz));
	return __builtin_bswap32(sz);
}

uint16_t flash_helper_code_flags(int ind) {
	uint8_t *base = code_base_checked(ind);
	if (!base) {
		return 0;
	}
	uint16_t flags;
	memcpy(&flags, base + 6, sizeof(flags));
	return __builtin_bswap16(flags);
}

static uint32_t valid_vectors(const void *vec, uint32_t base, uint32_t size) {
	uint32_t msp, pc;
	memcpy(&msp, vec, sizeof(msp));
	memcpy(&pc, (const uint8_t *)vec + 4U, sizeof(pc));
	uint32_t msp4 = msp - 4U;
	if ((msp4 & 3U) != 0U ||
			!((msp4 >> 17) == 0x1000U || (msp4 >> 16) == 0x1000U)) {
		return 0U;
	}
	uint32_t off = pc - base;
	return ((off & 1U) != 0U && off >= 9U && off < size) ? pc : 0U;
}

static __attribute__((noinline)) bool bootloader_present(void) {
	uint32_t pc = valid_vectors((const void *)ADDR_FLASH_SECTOR_11, ADDR_FLASH_SECTOR_11, BOOTLOADER_SECTOR_SIZE);
	return pc != 0U && *(const volatile uint16_t *)(pc - 1U) != 0xFFFFU;
}

static uint32_t new_app_ready_for_bootloader(void) {
	if (!bootloader_present()) {
		return 0U;
	}

	const uint8_t *staged = (const uint8_t *)ADDR_FLASH_SECTOR_8;
	uint32_t raw = __builtin_bswap32(*(const uint32_t *)staged);
	uint16_t crc = __builtin_bswap16(*(const uint16_t *)(staged + 4U));

	uint8_t tag = (uint8_t)(raw >> 24);
	uint32_t sz = raw & 0x00FFFFFFU;
	if ((tag != 0U && tag != 0xCCU) || sz == 0U || (sz + 6U) > NEW_APP_MAX_SIZE) {
		return 0U;
	}

	staged += 6U;
	if (crc16((unsigned char *)staged, sz) != crc) {
		return 0U;
	}

	uint8_t vec[8];
	const void *vec_ptr = staged;
	if (tag != 0U) {
		const uint8_t *in = staged;
		const uint8_t *end = staged + sz;
		uint32_t acc = 0U;
		int32_t shift = 24;
		sz = 0U;

		for (;;) {
			while (shift > 5 && in < end) {
				acc |= (uint32_t)(*in++) << shift;
				shift -= 8;
			}
			uint32_t need = 9U, count = 1U;
			if ((int32_t)acc >= 0) {
				need = 19U;
				count = ((acc >> 13) & 31U) + 1U;
			}
			shift += (int32_t)need;
			if (shift > 24) {
				break;
			}
			uint32_t end_sz = sz + count;
			if (end_sz > APP_FLASH_SIZE) {
				return 0U;
			}
			uint32_t d = (acc >> 18) + 1U;
			while (sz < 8U && sz < end_sz) {
				vec[sz] = (need == 9U) ? (uint8_t)(acc >> 23) : ((d <= sz) ? vec[sz - d] : 0U);
				sz++;
			}
			sz = end_sz;
			acc <<= need;
		}
		if (sz < 10U) {
			return 0U;
		}
		vec_ptr = vec;
	}

	return valid_vectors(vec_ptr, ADDR_FLASH_SECTOR_0, sz);
}

/**
 * Stop the system and jump to the bootloader.
 */
void flash_helper_jump_to_bootloader(void) {
	typedef void (*pFunction)(void);

	if (!new_app_ready_for_bootloader()) {
		return;
	}

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();
	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return;
	}

	usbDisconnectBus(&USBD1);
	usbStop(&USBD1);

	sdStop(&HW_UART_DEV);
	palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN, PAL_MODE_INPUT);
	palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN, PAL_MODE_INPUT);

	// Disable watchdog
	timeout_configure_IWDT_slowest();

	chSysDisable();

	// Map the flash back to address 0, see foc_memory_init in main.c
	SYSCFG_MemoryRemapConfig(SYSCFG_MemoryRemap_Flash);
	SCB->VTOR = 0;
	__DSB();
	__ISB();

	const volatile uint32_t *bl = (const volatile uint32_t *)ADDR_FLASH_SECTOR_11;
	uint32_t msp = bl[0];
	pFunction jump_to_bootloader = (pFunction)bl[1];

	// Clear pending interrupts
	SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk | SCB_ICSR_PENDSTCLR_Msk;

	// Disable all interrupts
	for (int i = 0; i < 8; i++) {
		NVIC->ICER[i] = 0xFFFFFFFFU;
		NVIC->ICPR[i] = 0xFFFFFFFFU;
	}

	// Set stack pointer
	__set_MSP(msp);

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

static uint16_t flash_op(flash_op_t op, uint32_t offset, uint8_t *data, uint32_t len) {
	uint32_t sec_off = (uint32_t)op & 3U;

	if (((uint32_t)op & FLASH_OP_ERASE) == 0U) {
		uint32_t limit = (op == OP_WRITE_STAGE) ? NEW_APP_MAX_SIZE : CODE_SECTOR_SIZE;
		if (!range_in_bounds(offset, len, limit, data)) {
			return FLASH_ERROR_OPERATION;
		}
	}

	if ((op == OP_WRITE_BOOT && !bootloader_write_armed) ||
			(((uint32_t)op & 7U) == OP_WRITE_NVM && (bootloader_write_armed || bootloader_present()))) {
		return FLASH_ERROR_OPERATION;
	}

	if (!timeout_flash_lock()) {
		return 100;
	}

	uint16_t res = FLASH_ERROR_OPERATION;
	if (op == OP_WRITE_BOOT) {
		if (!bootloader_write_armed) {
			goto unlock;
		}
	} else if (op != OP_ERASE_BOOT) {
		if (((uint32_t)op & 7U) == OP_WRITE_NVM &&
				(bootloader_write_armed || bootloader_present())) {
			goto unlock;
		}
		bootloader_write_armed = false;
	}

	if (sec_off < 3U) {
		memset(code_checks, 0, sizeof(code_checks));
	}

	res = FLASH_COMPLETE;
	if (((uint32_t)op & FLASH_OP_ERASE) != 0U) {
		for (uint32_t i = 0; i < len; i++) {
			res = FLASH_EraseSector((uint16_t)((NEW_APP_BASE + sec_off + i) << 3), ERASE_VOLTAGE_RANGE);
			if (res != FLASH_COMPLETE) {
				break;
			}
		}
		if (op == OP_ERASE_BOOT) {
			bootloader_write_armed = (res == FLASH_COMPLETE);
		}
	} else {
		uint32_t addr = ADDR_FLASH_SECTOR_0 + ((sec_off + 4U) << 17) + offset;
		for (int pass = (op == OP_WRITE_BOOT) ? 0 : 1; pass < 2; pass++) {
			for (uint32_t i = 0; i < len; i++) {
				uint8_t cur = *(const uint8_t *)(addr + i);
				if (pass == 0) {
					if (cur != 0xFFU && cur != data[i]) {
						res = FLASH_ERROR_OPERATION;
						break;
					}
					continue;
				}
				if (cur == data[i]) {
					continue;
				}
				res = FLASH_ProgramByte(addr + i, data[i]);
				if (res != FLASH_COMPLETE) {
					break;
				}
			}
			if (res != FLASH_COMPLETE) {
				break;
			}
		}
	}

	// Flush the caches after both erases and writes (pre-write reads populate
	// the ART D-cache), see RM0090 section 3.6.4.
	uint32_t acr = FLASH->ACR;
	uint32_t dis = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
	FLASH->ACR = dis;
	FLASH->ACR = dis | FLASH_ACR_ICRST | FLASH_ACR_DCRST;
	FLASH->ACR = dis;
	FLASH->ACR = acr;
	__DSB();
	__ISB();

unlock:
	timeout_flash_unlock(res == FLASH_COMPLETE ? 100 : 5000);
	return res;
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
	return flash_op(OP_WRITE_NVM, address, v, len) == FLASH_COMPLETE;
}

/**
  * @brief  Erase region of NVM used by packages.
  * @retval Boolean indicating success or failure
  */
bool flash_helper_wipe_nvm(void) {
	return flash_op(OP_ERASE_NVM, 0U, NULL, 1U) == FLASH_COMPLETE;
}
