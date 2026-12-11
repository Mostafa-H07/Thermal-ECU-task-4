#ifndef DIAG_CONFIG_H
#define DIAG_CONFIG_H

/* Lab 5 numbers (Module 2 guide, L3-FR1 and L3-FR2; BURST is part of Task 4). */
#define DIAG_NORMAL_RATE_HZ      4000UL   /* NORMAL: 4 ksample/s. */

#define DIAG_BLOCK_SAMPLES       64U      /* One ping-pong half.         */
#define DIAG_DMA_SAMPLES         (2U * DIAG_BLOCK_SAMPLES) /* 128 total. */

/* Limit for the fault-injection command DIAG SLOW <ms>. */
#define DIAG_MAX_SLOW_MS         50UL

/* Task 4 R6, overload commands.
 * DIAG BURST: 8 kHz (one block every 8 ms) for exactly 1250 blocks = 10 s,
 * then DiagProc switches back to NORMAL by itself.
 * DIAG PAUSE <ms>: Telemetry stops reading the ring for that long. */
#define DIAG_BURST_RATE_HZ       8000UL
#define DIAG_BURST_BLOCKS        1250UL
#define DIAG_MAX_PAUSE_MS        5000UL

/* Task priorities (higher number = more urgent). Lab 4 tasks keep theirs:
 * ThermalControl = 1, SensorRx = 2. */
#define DIAG_PRODUCER_PRIORITY   (tskIDLE_PRIORITY + 3U)

/* Telemetry (Task 4 R2) = 2, the same as SensorRx.
 * - Below DiagProc (3): taking a READY block before the DMA comes back to
 *   that half is the hard deadline (16 ms at NORMAL, 8 ms at BURST). The
 *   UART is not: the ring absorbs a late Telemetry, so the slow, busy-waiting
 *   UART output must never delay DiagProc.
 * - Above ThermalControl (1): the stream must keep flowing while the Lab 4
 *   control loop works; that loop has slack and only blinks a heartbeat.
 * - Equal to SensorRx: both handle the serial link. Time slicing shares the
 *   CPU between them, so neither a long S line nor a burst of RX bytes
 *   starves the other (SensorRx mostly sleeps on its queue anyway). */
#define DIAG_TELEMETRY_PRIORITY  (tskIDLE_PRIORITY + 2U)
#define DIAG_TELEMETRY_PERIOD_MS 5UL      /* Wake-up period: drain + replies. */
#define DIAG_STATUS_PERIOD_MS    1000UL   /* One S line per second.         */
/* Stack words. The S line (up to ~330 chars) is formatted in one buffer on
 * this stack, plus the DiagStatus snapshot and the formatter frames. */
#define DIAG_TELEMETRY_STACK_WORDS 384U

/* R4: a record older than this when Telemetry sends it is stale (2 blocks). */
#define DIAG_STALE_AGE_US        32000UL

/* NVIC priority of the DMA interrupt. It calls vTaskNotifyGiveFromISR, so it
 * must be 5..15 (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5). */
#define DIAG_DMA_IRQ_PRIORITY    5U

#endif
