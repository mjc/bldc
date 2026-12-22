#ifndef STM32F4XX_CONF_H_
#define STM32F4XX_CONF_H_

#include <stdint.h>

typedef enum {
	FLASH_BUSY = 1,
	FLASH_ERROR_RD,
	FLASH_ERROR_PGS,
	FLASH_ERROR_PGP,
	FLASH_ERROR_PGA,
	FLASH_ERROR_WRP,
	FLASH_ERROR_PROGRAM,
	FLASH_ERROR_OPERATION,
	FLASH_COMPLETE
} FLASH_Status;

#define FLASH_FLAG_OPERR		0x00000002U
#define FLASH_FLAG_WRPERR		0x00000010U
#define FLASH_FLAG_PGAERR		0x00000020U
#define FLASH_FLAG_PGPERR		0x00000040U
#define FLASH_FLAG_PGSERR		0x00000080U

#define VoltageRange_2			1
#define VoltageRange_3			2
#define FLASH_Sector_1			1
#define FLASH_Sector_2			2

typedef struct {
	uint32_t CSR;
} PWR_TypeDef;

typedef struct {
	volatile uint32_t CR1;
	uint32_t reserved0[8];
	volatile uint32_t CNT;
	uint32_t reserved1[3];
	volatile uint32_t CCR1;
	volatile uint32_t CCR2;
	volatile uint32_t CCR3;
} TIM_TypeDef;

#define TIM_CR1_UDIS			0x00000002U
extern TIM_TypeDef test_tim5;
#define TIM5					(&test_tim5)

#define assert_param(expr)		((void)(expr))

#define PWR_CSR_PVDO			0x00000004U
extern PWR_TypeDef test_pwr;
#define PWR						(&test_pwr)

typedef enum {
	DISABLE = 0,
	ENABLE = !DISABLE
} FunctionalState;

#define FLASH_ACR_DCEN			0x00000400U
#define FLASH_ACR_DCRST			0x00001000U

typedef struct {
	volatile uint32_t ACR;
} FLASH_TypeDef;

extern FLASH_TypeDef test_flash;
#define FLASH					(&test_flash)

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t FLASH_FLAG);
void FLASH_DataCacheCmd(FunctionalState NewState);
void FLASH_DataCacheReset(void);

#endif /* STM32F4XX_CONF_H_ */
