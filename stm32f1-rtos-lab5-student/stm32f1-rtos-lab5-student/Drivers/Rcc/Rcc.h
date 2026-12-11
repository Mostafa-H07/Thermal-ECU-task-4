#ifndef RCC_H
#define RCC_H

#include <stdbool.h>
#include "Std_Types.h"

#define RCC_AHB  0UL
#define RCC_APB1 1UL
#define RCC_APB2 2UL

#define RCC_AFIO   (RCC_APB2 * 32UL + 0UL)
#define RCC_GPIOA  (RCC_APB2 * 32UL + 2UL)
#define RCC_GPIOB  (RCC_APB2 * 32UL + 3UL)
#define RCC_GPIOC  (RCC_APB2 * 32UL + 4UL)
#define RCC_GPIOD  (RCC_APB2 * 32UL + 5UL)
#define RCC_USART1 (RCC_APB2 * 32UL + 14UL)
#define RCC_ADC1   (RCC_APB2 * 32UL + 9UL)
#define RCC_TIM3   (RCC_APB1 * 32UL + 1UL)
#define RCC_DMA1   (RCC_AHB * 32UL + 0UL)

#define RCC_HSI_FREQUENCY 8000000UL

/* 8 MHz system clock from the HSE crystal (falls back to the internal HSI
 * if the crystal does not start), undivided core/APB1/APB2 clocks. */
void Rcc_Init(void);
/* true if the system clock comes from the crystal. */
bool Rcc_UsingHse(void);
void Rcc_Enable(uint8 PeripheralId);
void Rcc_Disable(uint8 PeripheralId);

#endif
