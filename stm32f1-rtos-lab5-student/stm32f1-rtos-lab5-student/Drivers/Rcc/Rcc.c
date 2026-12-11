#include "Rcc.h"
#include "Rcc_Private.h"
#include "Bit_Math.h"

static bool rccUsingHse = false;

void Rcc_Init(void)
{
    SET_BIT(RCC_CR, 0); /* HSION */
    while (READ_BIT(RCC_CR, 1) == 0U) { } /* HSIRDY */

    /* Lab 5: the Blue Pill has an 8 MHz crystal (HSE). It is far more
     * accurate than the internal HSI (which can be several % off), so the
     * sample rate and the 115200 baud UART are exact. Same 8 MHz, so every
     * other number in the lab stays the same. If the crystal does not start
     * within the timeout, we stay on HSI. */
    SET_BIT(RCC_CR, 16); /* HSEON */
    for (uint32 timeout = 200000UL; timeout > 0UL; --timeout) {
        if (READ_BIT(RCC_CR, 17) != 0U) { /* HSERDY */
            rccUsingHse = true;
            break;
        }
    }

    /* HPRE=0000, PPRE1=000, PPRE2=000: core and both APB buses = 8 MHz. */
    RCC_CFGR &= ~((0xFUL << 4U) | (0x7UL << 8U) | (0x7UL << 11U));
    if (rccUsingHse) {
        RCC_CFGR = (RCC_CFGR & ~0x3UL) | 0x1UL;        /* SW=01: select HSE */
        while ((RCC_CFGR & 0xCUL) != 0x4UL) { }        /* SWS=01: HSE selected */
    } else {
        CLEAR_BIT(RCC_CR, 16);                         /* HSEOFF */
        RCC_CFGR &= ~0x3UL;                            /* SW=00: select HSI */
        while ((RCC_CFGR & 0xCUL) != 0U) { }           /* SWS=00: HSI selected */
    }
}

bool Rcc_UsingHse(void)
{
    return rccUsingHse;
}

void Rcc_Enable(uint8 PeripheralId)
{
    uint8 BusId = PeripheralId / 32U;
    uint8 PeripheralBitPosition = PeripheralId % 32U;

    switch (BusId) {
        case RCC_AHB:
            SET_BIT(RCC_AHBENR, PeripheralBitPosition);
            (void)RCC_AHBENR;
            break;
        case RCC_APB1:
            SET_BIT(RCC_APB1ENR, PeripheralBitPosition);
            (void)RCC_APB1ENR;
            break;
        case RCC_APB2:
            SET_BIT(RCC_APB2ENR, PeripheralBitPosition);
            (void)RCC_APB2ENR;
            break;
        default:
            break;
    }
}

void Rcc_Disable(uint8 PeripheralId)
{
    uint8 BusId = PeripheralId / 32U;
    uint8 PeripheralBitPosition = PeripheralId % 32U;

    switch (BusId) {
        case RCC_AHB:
            CLEAR_BIT(RCC_AHBENR, PeripheralBitPosition);
            break;
        case RCC_APB1:
            CLEAR_BIT(RCC_APB1ENR, PeripheralBitPosition);
            break;
        case RCC_APB2:
            CLEAR_BIT(RCC_APB2ENR, PeripheralBitPosition);
            break;
        default:
            break;
    }
}
