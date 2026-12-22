#ifndef STM32F4XX_CONF_H_
#define STM32F4XX_CONF_H_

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

#define FLASH_FLAG_OPERR        0x00000002U
#define FLASH_FLAG_WRPERR       0x00000010U
#define FLASH_FLAG_PGAERR       0x00000020U
#define FLASH_FLAG_PGPERR       0x00000040U
#define FLASH_FLAG_PGSERR       0x00000080U

#define VoltageRange_2          ((uint8_t)0x01)
#define VoltageRange_3          ((uint8_t)0x02)
#define FLASH_Sector_1          ((uint32_t)0x0008)
#define FLASH_Sector_2          ((uint32_t)0x0010)

typedef struct {
	uint32_t CSR;
} PWR_TypeDef;

#define TIM_CR1_UDIS            ((uint32_t)0x00000002U)

typedef struct {
	__IO uint32_t CR1;
	uint32_t reserved0[8];
	__IO uint32_t CNT;
	uint32_t reserved1[3];
	__IO uint32_t CCR1;
	__IO uint32_t CCR2;
	__IO uint32_t CCR3;
} TIM_TypeDef;

extern TIM_TypeDef test_tim5;
#define TIM5                    (&test_tim5)

#define assert_param(expr)      ((void)(expr))

#define PWR_CSR_PVDO            ((uint32_t)0x00000004U)
extern PWR_TypeDef test_pwr;
#define PWR                     (&test_pwr)

uint16_t test_flash_read16(uint32_t addr);
uint32_t test_flash_read32(uint32_t addr);
#define EE_FLASH_READ16(addr)   test_flash_read16((uint32_t)(addr))
#define EE_FLASH_READ32(addr)   test_flash_read32((uint32_t)(addr))

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t FLASH_FLAG);
FLASH_Status FLASH_EraseSector(uint32_t FLASH_Sector, uint8_t VoltageRange);
FLASH_Status FLASH_ProgramHalfWord(uint32_t Address, uint16_t Data);
void FLASH_DataCacheCmd(FunctionalState NewState);
void FLASH_DataCacheReset(void);

#endif /* STM32F4XX_CONF_H_ */
