#include "CycleCounter.h"
#include "stm32f1xx.h"

void CycleCounter_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; /* Power the DWT unit. */
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32 CycleCounter_Now(void)
{
    return DWT->CYCCNT;
}

uint32 CycleCounter_ToUs(uint32 Cycles)
{
    return Cycles / (SystemCoreClock / 1000000UL);
}
