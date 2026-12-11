#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

/* Task 4 R2: the Telemetry task, consumer of the SPSC ring (diag_ring.h)
 * and the ONLY task that writes to the UART in the pipeline variants.
 * Created by DiagAcq_Start (diag_pipeline.c) before the scheduler starts. */
void Telemetry_Start(void);

/* DIAG PAUSE <ms>, called by the console (SensorRx task). Telemetry stops
 * draining the ring for ms milliseconds; 0 cancels a running pause.
 * Returns false if there is no Telemetry task (polling variant). */
bool Telemetry_RequestPause(uint32_t ms);

#endif
