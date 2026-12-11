#ifndef DMA_H
#define DMA_H

#include "Std_Types.h"

/* DMA1 channel 1, the channel wired to ADC1 on the STM32F103.
 *
 * Circular mode: the DMA writes Count half-words into Memory, then wraps to
 * index 0 and continues forever, without the CPU. It interrupts twice per
 * lap: HALF_TRANSFER when the first half is complete, and TRANSFER_COMPLETE
 * when the second half is complete. */
typedef enum {
    DMA_FIRST_HALF_DONE,
    DMA_SECOND_HALF_DONE
} Dma_Event;

/* Runs inside the DMA interrupt. Keep it short; only FromISR APIs. */
typedef void (*Dma1Ch1_Callback)(Dma_Event Event);

/* 16-bit peripheral to 16-bit memory, circular, both half interrupts.
 * Priority is the NVIC priority. A callback that uses FreeRTOS FromISR
 * functions needs 5 to 15 (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY). */
void Dma1Ch1_StartCircular(volatile const void *Peripheral, volatile uint16 *Memory,
                           uint16 Count, Dma1Ch1_Callback Callback, uint8 Priority);

/* Number of transfers left before the DMA wraps (the CNDTR register).
 * The index the DMA writes next is Count - Dma1Ch1_Remaining(). */
uint16 Dma1Ch1_Remaining(void);

/* Transfer errors seen by the interrupt handler (should stay 0). */
uint32 Dma1Ch1_ErrorCount(void);

#endif
