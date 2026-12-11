#include "Tim.h"
#include "Rcc.h"
#include "stm32f1xx.h"

#define TIM3_COUNT_FREQUENCY_HZ 1000000UL

static uint32 RateToReload(uint32 SampleRateHz)
{
    if (SampleRateHz < 16UL) {
        SampleRateHz = 16UL;
    }
    if (SampleRateHz > 100000UL) {
        SampleRateHz = 100000UL;
    }
    return (TIM3_COUNT_FREQUENCY_HZ / SampleRateHz) - 1UL;
}

void Tim3_InitTrigger(uint32 SampleRateHz)
{
    Rcc_Enable(RCC_TIM3);

    TIM3->CR1 = 0U;                       /* Stopped, up-counting. */
    /* APB1 runs undivided at 8 MHz, so the timer clock is SystemCoreClock. */
    TIM3->PSC = (SystemCoreClock / TIM3_COUNT_FREQUENCY_HZ) - 1UL;
    TIM3->ARR = RateToReload(SampleRateHz);
    TIM3->CR2 = TIM_CR2_MMS_1;            /* MMS = 010: TRGO on update. */
    TIM3->CR1 = TIM_CR1_ARPE;             /* Buffer ARR changes. */
    /* Load PSC and ARR now. The UG pulse is generated before ADC1 is
     * enabled, so it does not start a stray conversion. */
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0U;
}

void Tim3_SetRate(uint32 SampleRateHz)
{
    TIM3->ARR = RateToReload(SampleRateHz);
}

void Tim3_Start(void)
{
    TIM3->CR1 |= TIM_CR1_CEN;
}

void Tim3_Stop(void)
{
    TIM3->CR1 &= ~TIM_CR1_CEN;
}
