#ifndef TEST_STUB_STM32F4XX_CONF_H_
#define TEST_STUB_STM32F4XX_CONF_H_

#include <stdint.h>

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

#define FLASH_FLAG_OPERR   0x01U
#define FLASH_FLAG_WRPERR  0x02U
#define FLASH_FLAG_PGAERR  0x04U
#define FLASH_FLAG_PGPERR  0x08U
#define FLASH_FLAG_PGSERR  0x10U

#define FLASH_Sector_0  0U
#define FLASH_Sector_1  1U
#define FLASH_Sector_2  2U
#define FLASH_Sector_3  3U
#define FLASH_Sector_4  4U
#define FLASH_Sector_5  5U
#define FLASH_Sector_6  6U
#define FLASH_Sector_7  7U
#define FLASH_Sector_8  8U
#define FLASH_Sector_9  9U
#define FLASH_Sector_10 10U
#define FLASH_Sector_11 11U

#define VoltageRange_2 1U
#define VoltageRange_3 2U

typedef struct { uint32_t CSR; } mock_pwr_t;
extern mock_pwr_t mock_pwr;
#define PWR (&mock_pwr)
#define PWR_CSR_PVDO 0x04U

typedef struct { uint32_t ICSR; } mock_scb_t;
extern mock_scb_t mock_scb;
#define SCB (&mock_scb)
#define SCB_ICSR_PENDSVCLR_Msk 1U

typedef struct { uint32_t ICER[8]; uint32_t IABR[8]; } mock_nvic_t;
extern mock_nvic_t mock_nvic;
#define NVIC (&mock_nvic)

typedef struct { uint32_t CCR1; uint32_t CCR4; uint32_t ARR; } mock_tim_t;
extern mock_tim_t mock_tim1, mock_tim8;
#define TIM1 (&mock_tim1)
#define TIM8 (&mock_tim8)

#define RCC_AHB1Periph_CRC 1U
#define ENABLE 1
#define DISABLE 0
void RCC_AHB1PeriphClockCmd(uint32_t periph, int state);
void __set_MSP(uint32_t sp);
void NVIC_SystemReset(void);

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t flag);
FLASH_Status FLASH_EraseSector(uint32_t FLASH_Sector, uint8_t VoltageRange);
FLASH_Status FLASH_ProgramByte(uint32_t Address, uint8_t Data);
FLASH_Status FLASH_ProgramWord(uint32_t Address, uint32_t Data);

#endif
