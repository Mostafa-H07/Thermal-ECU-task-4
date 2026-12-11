/* Lab 5 + Task 4: event-driven acquisition with a ping-pong buffer and a
 * diagnostic stream.
 *
 * Task map (higher number = more urgent):
 *   3  DiagProc        block statistics -> SPSC ring              (Lab 5, Task 4)
 *      (or DiagPoll in the polling variant, which still prints itself)
 *   2  Telemetry       ring -> D lines, S line, replies -> UART   (Task 4, pipeline only)
 *   2  SensorRx        UART lines: SENSOR A B and DIAG ...        (Lab 4 + 5)
 *   1  ThermalControl  Lab 4 state machine, heartbeat on RED1     (Lab 4)
 * Interrupts: USART1 RX (Lab 4), DMA1 channel 1 (Lab 5), both priority 5. */
#include "CycleCounter.h"
#include "diag.h"
#include "sensor_demo.h"
#include "thermal_task.h"
#include "FreeRTOS.h"
#include "task.h"

int main(void)
{
    SensorDemo_init(ThermalControlTask);       /* Lab 4: clock, LEDs, UART, tasks. */
    SensorDemo_setLineHandler(DiagConsole_HandleLine);
    CycleCounter_Init();

    DiagConsole_Init();                        /* Reply queue for DIAG commands. */
    DiagAcq_Start();                           /* Variant-specific acquisition. */

    vTaskStartScheduler();
    configASSERT(0);
    for (;;) {
    }
}
