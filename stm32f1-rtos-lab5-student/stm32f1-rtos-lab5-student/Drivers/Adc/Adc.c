#include "Adc.h"
#include "Gpio.h"
#include "Rcc.h"
#include "stm32f1xx.h"

/* EXTSEL values for ADC1 regular conversions (RM0008, ADC_CR2). */
#define ADC_EXTSEL_TIM3_TRGO (4UL << ADC_CR2_EXTSEL_Pos)
#define ADC_EXTSEL_SWSTART   (7UL << ADC_CR2_EXTSEL_Pos)
#define ADC_SAMPLE_55_5      5UL

static void ShortWait(uint32 Loops)
{
    for (volatile uint32 i = 0; i < Loops; ++i) { }
}

void Adc1_Init(uint8 Channel)
{
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_ADC1);
    Gpio_Init(GPIO_A, Channel, GPIO_ANALOG, 0U); /* Channels 0-7 are PA0-PA7. */

    /* RCC_CFGR.ADCPRE stays at its reset value 00: ADC clock = PCLK2 / 2. */
    ADC1->CR1 = 0U;                       /* Independent mode, no scan. */
    ADC1->CR2 = ADC_CR2_ADON;             /* Wake the ADC from power-down. */
    ShortWait(100U);                      /* tSTAB is 1 us; this is longer. */

    ADC1->CR2 |= ADC_CR2_RSTCAL;          /* Reset, then run, calibration. */
    while ((ADC1->CR2 & ADC_CR2_RSTCAL) != 0U) { }
    ADC1->CR2 |= ADC_CR2_CAL;
    while ((ADC1->CR2 & ADC_CR2_CAL) != 0U) { }

    if (Channel <= 9U) {
        ADC1->SMPR2 = ADC_SAMPLE_55_5 << (3U * Channel);
    }
    ADC1->SQR1 = 0U;                      /* L = 0: one conversion. */
    ADC1->SQR3 = Channel;                 /* First (only) conversion. */

    /* Default to software start so Adc1_ReadOnce works. */
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_EXTSEL_SWSTART;
}

uint16 Adc1_ReadOnce(void)
{
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while ((ADC1->SR & ADC_SR_EOC) == 0U) { }
    return (uint16)ADC1->DR;              /* Reading DR clears EOC. */
}

void Adc1_StartTimerTriggeredDma(void)
{
    /* ADON stays set while the other bits change, so this write does not
     * start a conversion itself. The next TRGO pulse does. */
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_EXTSEL_TIM3_TRGO | ADC_CR2_DMA;
}

volatile const void *Adc1_DataRegister(void)
{
    return &ADC1->DR;
}
