#ifndef TIM_H
#define TIM_H

#include "Std_Types.h"

/* TIM3 as a sample clock for ADC1.
 *
 * The timer counts at 1 MHz (one count per microsecond). Every time it
 * overflows it raises its "update" event, and TRGO (the timer's trigger
 * output) carries that event to ADC1, which starts one conversion.
 * Sample rate = 1 MHz / (ARR + 1): 4000 Hz -> ARR = 249, 8000 Hz -> ARR = 124.
 *
 * Call Rcc_Init and SystemCoreClockUpdate first. Rates from 16 Hz to 100 kHz. */
void Tim3_InitTrigger(uint32 SampleRateHz);

/* Takes effect at the next overflow (ARR is buffered), so no sample period
 * is ever cut short. Safe to call from a task while the timer runs. */
void Tim3_SetRate(uint32 SampleRateHz);

void Tim3_Start(void);
void Tim3_Stop(void);

#endif
