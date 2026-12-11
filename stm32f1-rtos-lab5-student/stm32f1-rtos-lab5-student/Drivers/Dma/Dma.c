#include "Dma.h"
#include "Rcc.h"
#include "stm32f1xx.h"

static Dma1Ch1_Callback EventCallback;
static volatile uint32 TransferErrors;

void Dma1Ch1_StartCircular(volatile const void *Peripheral, volatile uint16 *Memory,
                           uint16 Count, Dma1Ch1_Callback Callback, uint8 Priority)
{
    Rcc_Enable(RCC_DMA1);

    DMA1_Channel1->CCR = 0U;              /* Disable before configuring. */
    DMA1->IFCR = DMA_IFCR_CGIF1;          /* Clear old channel 1 flags. */
    EventCallback = Callback;

    DMA1_Channel1->CPAR = (uint32)Peripheral;
    DMA1_Channel1->CMAR = (uint32)Memory;
    DMA1_Channel1->CNDTR = Count;
    DMA1_Channel1->CCR = DMA_CCR_PL_1     /* High channel priority. */
            | DMA_CCR_MSIZE_0             /* Memory: 16 bit. */
            | DMA_CCR_PSIZE_0             /* Peripheral: 16 bit. */
            | DMA_CCR_MINC                /* Advance through the array. */
            | DMA_CCR_CIRC                /* Wrap around forever. */
            | DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE;

    NVIC_SetPriority(DMA1_Channel1_IRQn, Priority);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    DMA1_Channel1->CCR |= DMA_CCR_EN;
}

uint16 Dma1Ch1_Remaining(void)
{
    return (uint16)DMA1_Channel1->CNDTR;
}

uint32 Dma1Ch1_ErrorCount(void)
{
    return TransferErrors;
}

void DMA1_Channel1_IRQHandler(void)
{
    const uint32 status = DMA1->ISR;

    if ((status & DMA_ISR_TEIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CTEIF1;
        ++TransferErrors;
    }
    /* Acknowledge each flag before reporting it. If the interrupt was late
     * and both are pending, report the first half first. */
    if ((status & DMA_ISR_HTIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CHTIF1;
        if (EventCallback != NULL) {
            EventCallback(DMA_FIRST_HALF_DONE);
        }
    }
    if ((status & DMA_ISR_TCIF1) != 0U) {
        DMA1->IFCR = DMA_IFCR_CTCIF1;
        if (EventCallback != NULL) {
            EventCallback(DMA_SECOND_HALF_DONE);
        }
    }
}
