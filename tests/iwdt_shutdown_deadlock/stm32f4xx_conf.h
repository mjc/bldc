#ifndef TEST_STM32F4XX_CONF_H_
#define TEST_STM32F4XX_CONF_H_

#include <stdint.h>

typedef struct {
	volatile uint32_t KR;
	volatile uint32_t PR;
	volatile uint32_t RLR;
	volatile uint32_t SR;
} IWDG_TypeDef;

typedef struct {
	volatile uint32_t IMR;
} EXTI_TypeDef;

typedef struct {
	volatile uint32_t CSR;
} PWR_TypeDef;

typedef struct {
	volatile uint32_t ICSR;
} SCB_Type;

typedef struct {
	volatile uint32_t ICER[8];
	volatile uint32_t IABR[8];
} NVIC_Type;

extern IWDG_TypeDef mock_iwdg;
extern EXTI_TypeDef mock_exti;
extern PWR_TypeDef mock_pwr;
extern SCB_Type mock_scb;
extern NVIC_Type mock_nvic;

#define IWDG (&mock_iwdg)
#define EXTI (&mock_exti)
#define PWR (&mock_pwr)
#define SCB (&mock_scb)
#define NVIC (&mock_nvic)

#define IWDG_SR_RVU (1U << 1)
#define IWDG_SR_PVU (1U << 0)
#define IWDG_WriteAccess_Enable ((uint16_t)0x5555)
#define IWDG_Prescaler_4 ((uint8_t)0x00)
#define IWDG_Prescaler_256 ((uint8_t)0x06)
#define EXTI_Line16 (1U << 16)
#define RCC_CSR_WDGRSTF (1U << 29)
#define PWR_CSR_PVDO (1U << 2)
#define SCB_ICSR_PENDSVCLR_Msk (1U << 27)
#define RCC_AHB1Periph_CRC 1U
#define ENABLE 1
#define DISABLE 0

#define FLASH_COMPLETE 4
#define FLASH_ERROR_PROGRAM 2
#define FLASH_FLAG_OPERR 1U
#define FLASH_FLAG_WRPERR 2U
#define FLASH_FLAG_PGAERR 4U
#define FLASH_FLAG_PGPERR 8U
#define FLASH_FLAG_PGSERR 16U

#define VoltageRange_2 1
#define VoltageRange_3 2

enum {
	FLASH_Sector_0 = 0,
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

void IWDG_WriteAccessCmd(uint16_t write_access);
void IWDG_SetPrescaler(uint8_t prescaler);
void IWDG_SetReload(uint16_t reload);
void IWDG_ReloadCounter(void);
void IWDG_Enable(void);

void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t flags);
uint16_t FLASH_EraseSector(uint32_t sector, uint8_t voltage_range);
uint16_t FLASH_ProgramByte(uint32_t address, uint8_t data);
uint16_t FLASH_ProgramWord(uint32_t address, uint32_t data);
void RCC_AHB1PeriphClockCmd(uint32_t periph, int state);
void NVIC_SystemReset(void);
void __set_MSP(uint32_t topOfMainStack);

#endif
