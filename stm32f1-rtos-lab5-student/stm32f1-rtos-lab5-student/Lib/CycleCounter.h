#ifndef CYCLE_COUNTER_H
#define CYCLE_COUNTER_H

#include "Std_Types.h"

/* The Cortex-M3 DWT cycle counter (DWT->CYCCNT) counts every CPU clock.
 * At 8 MHz one count is 0.125 us and the 32-bit counter wraps after about
 * 536 s. Subtracting two readings as uint32 stays correct across one wrap.
 * This replaces a logic analyzer: read the results in the debugger. */
void CycleCounter_Init(void);
uint32 CycleCounter_Now(void);
uint32 CycleCounter_ToUs(uint32 Cycles);

#endif
