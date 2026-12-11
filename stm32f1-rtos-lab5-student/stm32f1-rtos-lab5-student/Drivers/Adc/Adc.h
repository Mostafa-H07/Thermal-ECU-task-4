#ifndef ADC_H
#define ADC_H

#include "Std_Types.h"

/* ADC1 on the Panda board's "Analog Input 0V - 3.3V" trimmer.
 * The trimmer reaches PA0 (ADC1 channel 0) through the DIP switch marked A0,
 * which must be ON. Results are 12-bit: 0 (0 V) to 4095 (3.3 V).
 *
 * The ADC clock is PCLK2 / 2 = 4 MHz (maximum 14 MHz). With a 55.5-cycle
 * sample time one conversion takes (55.5 + 12.5) / 4 MHz = 17 us, far below
 * the 125 us between samples at 8 ksample/s. */
#define ADC1_PANDA_ANALOG_CHANNEL 0U

/* Power up and calibrate ADC1 for one regular channel. Call once. */
void Adc1_Init(uint8 Channel);

/* Polling use: start one conversion in software and wait for the result
 * (about 17 us of busy waiting). */
uint16 Adc1_ReadOnce(void);

/* Hardware use: from now on, every TIM3 TRGO pulse starts one conversion,
 * and each result is handed to DMA1 channel 1. Start the DMA first. */
void Adc1_StartTimerTriggeredDma(void);

/* Address of the ADC data register, for the DMA source. */
volatile const void *Adc1_DataRegister(void);

#endif
