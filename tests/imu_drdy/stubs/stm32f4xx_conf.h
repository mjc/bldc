#ifndef STM32F4XX_CONF_H_
#define STM32F4XX_CONF_H_

#include <stdint.h>
#include "hal.h"

typedef enum {
	RESET = 0,
	SET = !RESET
} FlagStatus, ITStatus;

typedef enum {
	DISABLE = 0,
	ENABLE = !DISABLE
} FunctionalState;

typedef struct {
	volatile uint32_t IMR;
	volatile uint32_t EMR;
	volatile uint32_t RTSR;
	volatile uint32_t FTSR;
	volatile uint32_t SWIER;
	volatile uint32_t PR;
} EXTI_TypeDef;

typedef struct {
	volatile uint32_t MEMRMP;
	volatile uint32_t PMC;
	volatile uint32_t EXTICR[4];
	uint32_t RESERVED[2];
	volatile uint32_t CMPCR;
} SYSCFG_TypeDef;

typedef struct {
	volatile uint32_t CNT;
} TIM_TypeDef;

typedef struct {
	volatile uint32_t CR;
} PWR_TypeDef;

typedef struct {
	uint32_t EXTI_Line;
	uint32_t EXTI_Mode;
	uint32_t EXTI_Trigger;
	FunctionalState EXTI_LineCmd;
} EXTI_InitTypeDef;

#define EXTI_Mode_Interrupt    0x00U
#define EXTI_Trigger_Rising    0x08U
#define EXTI_Trigger_Falling   0x0CU
#define EXTI_Trigger_Rising_Falling 0x10U

#define EXTI_Line0  (1U << 0)
#define EXTI_Line5  (1U << 5)
#define EXTI_Line6  (1U << 6)
#define EXTI_Line7  (1U << 7)
#define EXTI_Line8  (1U << 8)
#define EXTI_Line9  (1U << 9)
#define EXTI_Line10 (1U << 10)
#define EXTI_Line11 (1U << 11)
#define EXTI_Line15 (1U << 15)
#define EXTI_Line16 (1U << 16)

#define RCC_APB2Periph_SYSCFG  0x00004000U
#define PWR_CR_PLS_LEV7        0x000000E0U
#define PWR_CR_PVDE            0x00000010U

#define ADC1        ((void *)0)
#define ADC_IT_JEOC 0x01U
#define TIM_IT_Update 0x01U
#define TIM_IT_CC2    0x04U

#define EXTI9_5_IRQn   23
#define EXTI15_10_IRQn 40
#define PVD_IRQn       1

extern EXTI_TypeDef test_exti;
extern SYSCFG_TypeDef test_syscfg;
extern TIM_TypeDef test_tim5;
extern TIM_TypeDef test_tim2;
extern PWR_TypeDef test_pwr;

stm32_gpio_t *test_gpio_bank_ptr(int idx);

#define GPIOA_BASE ((uintptr_t)test_gpio_bank_ptr(0))
#define GPIOA      test_gpio_bank_ptr(0)
#define GPIOB      test_gpio_bank_ptr(1)
#define GPIOC      test_gpio_bank_ptr(2)
#define GPIOD      test_gpio_bank_ptr(3)

#define EXTI   (&test_exti)
#define SYSCFG (&test_syscfg)
#define TIM5   (&test_tim5)
#define TIM2   (&test_tim2)
#define PWR    (&test_pwr)

void RCC_APB2PeriphClockCmd(uint32_t periph, FunctionalState state);
void SYSCFG_EXTILineConfig(uint8_t port_src, uint8_t pin_src);
void EXTI_Init(EXTI_InitTypeDef *init);
ITStatus EXTI_GetITStatus(uint32_t line);
void EXTI_ClearITPendingBit(uint32_t line);
void EXTI_ClearFlag(uint32_t line);
void ADC_ClearITPendingBit(void *adc, uint32_t it);
ITStatus TIM_GetITStatus(TIM_TypeDef *tim, uint32_t it);
void TIM_ClearITPendingBit(TIM_TypeDef *tim, uint32_t it);
void __DSB(void);

#endif /* STM32F4XX_CONF_H_ */
