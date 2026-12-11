#ifndef TELEMETRY_H
#define TELEMETRY_H

/* Task 4 R2: the Telemetry task, consumer of the SPSC ring (diag_ring.h)
 * and the ONLY task that writes to the UART in the pipeline variants.
 * Created by DiagAcq_Start (diag_pipeline.c) before the scheduler starts. */
void Telemetry_Start(void);

#endif
