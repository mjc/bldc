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

#define FLASH_Sector_0  ((uint16_t)0x0000)
#define FLASH_Sector_1  ((uint16_t)0x0008)
#define FLASH_Sector_2  ((uint16_t)0x0010)
#define FLASH_Sector_3  ((uint16_t)0x0018)
#define FLASH_Sector_4  ((uint16_t)0x0020)
#define FLASH_Sector_5  ((uint16_t)0x0028)
#define FLASH_Sector_6  ((uint16_t)0x0030)
#define FLASH_Sector_7  ((uint16_t)0x0038)
#define FLASH_Sector_8  ((uint16_t)0x0040)
#define FLASH_Sector_9  ((uint16_t)0x0048)
#define FLASH_Sector_10 ((uint16_t)0x0050)
#define FLASH_Sector_11 ((uint16_t)0x0058)

#define FLASH_FLAG_OPERR  0x01U
#define FLASH_FLAG_WRPERR 0x02U
#define FLASH_FLAG_PGAERR 0x04U
#define FLASH_FLAG_PGPERR 0x08U
#define FLASH_FLAG_PGSERR 0x10U

#define FLASH_ACR_ICEN  (1U << 9)
#define FLASH_ACR_DCEN  (1U << 10)
#define FLASH_ACR_ICRST (1U << 11)
#define FLASH_ACR_DCRST (1U << 12)
typedef struct { volatile uint32_t ACR; } FLASH_TypeDef;
extern FLASH_TypeDef stub_flash;
#define FLASH (&stub_flash)

#define VoltageRange_2 1U
#define VoltageRange_3 2U

#define PWR_CSR_PVDO 0x04U
typedef struct { uint32_t CSR; } PWR_TypeDef;
extern PWR_TypeDef stub_pwr;
#define PWR (&stub_pwr)

#define SCB_ICSR_PENDSVCLR_Msk (1U << 27)
typedef struct { uint32_t ICSR; } SCB_TypeDef;
extern SCB_TypeDef stub_scb;
#define SCB (&stub_scb)

typedef struct { uint32_t ICER[8]; uint32_t IABR[8]; } NVIC_TypeDef;
extern NVIC_TypeDef stub_nvic;
#define NVIC (&stub_nvic)

#define RCC_AHB1Periph_CRC 1U
#define ENABLE 1
#define DISABLE 0

static inline void RCC_AHB1PeriphClockCmd(uint32_t periph, int state) {
	(void)periph;
	(void)state;
}
static inline void __set_MSP(uint32_t sp) { (void)sp; }
static inline void __DSB(void) {}
static inline void __ISB(void) {}
static inline void NVIC_SystemReset(void) {}

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t flags);
FLASH_Status FLASH_EraseSector(uint32_t sector, uint8_t voltage_range);
FLASH_Status FLASH_ProgramByte(uint32_t address, uint8_t data);
FLASH_Status FLASH_ProgramWord(uint32_t address, uint32_t data);

#endif
