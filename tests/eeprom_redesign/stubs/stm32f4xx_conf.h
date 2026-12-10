#ifndef TEST_STUB_STM32F4XX_CONF_H_
#define TEST_STUB_STM32F4XX_CONF_H_

#include <stdint.h>

#define __IO volatile

typedef enum {
	DISABLE = 0,
	ENABLE = 1
} FunctionalState;

#define FLASH_ACR_DCEN  ((uint32_t)0x00000100U)
#define FLASH_ACR_DCRST ((uint32_t)0x00001000U)
typedef struct {
	volatile uint32_t ACR;
} mock_flash_regs_t;
extern mock_flash_regs_t mock_flash_regs;
#define FLASH (&mock_flash_regs)

typedef enum {
	FLASH_BUSY = 1,
	FLASH_ERROR_PGS,
	FLASH_ERROR_PGP,
	FLASH_ERROR_PGA,
	FLASH_ERROR_WRP,
	FLASH_ERROR_PROGRAM,
	FLASH_ERROR_OPERATION,
	FLASH_COMPLETE
} FLASH_Status;

#define VoltageRange_2          ((uint8_t)0x01)
#define VoltageRange_3          ((uint8_t)0x02)

#define FLASH_Sector_1          ((uint32_t)0x0008)
#define FLASH_Sector_2          ((uint32_t)0x0010)

#define PWR_CSR_PVDO            ((uint32_t)0x00000004)
typedef struct {
	volatile uint32_t CSR;
} mock_pwr_t;
extern mock_pwr_t mock_pwr;
#define PWR (&mock_pwr)

uint16_t test_flash_read16(uint32_t addr);
uint32_t test_flash_read32(uint32_t addr);
#define EE_FLASH_READ16(addr)   test_flash_read16((uint32_t)(addr))
#define EE_FLASH_READ32(addr)   test_flash_read32((uint32_t)(addr))

FLASH_Status FLASH_EraseSector(uint32_t FLASH_Sector, uint8_t VoltageRange);
FLASH_Status FLASH_ProgramHalfWord(uint32_t Address, uint16_t Data);
void FLASH_DataCacheCmd(FunctionalState NewState);
void FLASH_DataCacheReset(void);

#endif
