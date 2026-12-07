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
	uint32_t CR1;
} TIM_TypeDef;

#define assert_param(expr)		((void)(expr))

#define PWR_CSR_PVDO			0x00000004U
extern PWR_TypeDef test_pwr;
#define PWR						(&test_pwr)

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t FLASH_FLAG);

#endif /* STM32F4XX_CONF_H_ */
