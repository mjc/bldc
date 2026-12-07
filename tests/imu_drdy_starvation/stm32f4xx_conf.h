#ifndef STM32F4XX_CONF_H_
#define STM32F4XX_CONF_H_
#include <stdint.h>
typedef struct { volatile uint32_t PR; } EXTI_TypeDef;
extern EXTI_TypeDef sim_exti;
#define EXTI (&sim_exti)
#define RCC_APB2Periph_SYSCFG 1
#define ENABLE 1
#define DISABLE 0
#define RESET 0
#define EXTI_Mode_Interrupt 0
#define EXTI_Trigger_Rising 0
typedef struct { uint32_t EXTI_Line, EXTI_Mode, EXTI_Trigger, EXTI_LineCmd; } EXTI_InitTypeDef;
static inline uint32_t EXTI_GetITStatus(uint32_t line) { return EXTI->PR & line; }
static inline void EXTI_ClearITPendingBit(uint32_t line) { EXTI->PR &= ~line; }
static inline void RCC_APB2PeriphClockCmd(uint32_t p, uint32_t s) { (void)p; (void)s; }
static inline void SYSCFG_EXTILineConfig(uint32_t p, uint32_t s) { (void)p; (void)s; }
static inline void EXTI_Init(EXTI_InitTypeDef *i) { (void)i; }
#endif
