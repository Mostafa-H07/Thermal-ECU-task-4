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
#define DIAG_TELEMETRY_PRIORITY_NORMAL (tskIDLE_PRIORITY + 2U)

/* ---- ordering_bug variant (LAB5_ORDERING_BUG) --------------------------
 * Ring_Push publishes head FIRST, busy-waits ORDERING_BUG_WINDOW_US on the
 * cycle counter (not vTaskDelay: DiagProc keeps the CPU, so only a task of
 * HIGHER priority can get in), and only then writes the slot. A Telemetry
 * pass that lands in that window sees head moved, pops the slot, and gets
 * the record that was left there 16 pushes ago:
 *   -> one dup (old seq <= last seq), and the real record is never read
 *      because tail has already passed its slot -> one miss.
 *
 * 3-stage experiment (edit the two values below, or override them, e.g.
 * -DCMAKE_C_FLAGS="-DORDERING_BUG_WINDOW_US=0"):
 *   stage 1: window 0, Telemetry at its normal priority (2)
 *            -> expect no dup: nothing can preempt DiagProc in the gap, a
 *               lower-priority Telemetry only runs once DiagProc blocks.
 *   stage 2: window 0, Telemetry above DiagProc (tskIDLE_PRIORITY + 4)
 *            -> expect ~0: the gap is ~1 us, a tick (every 1 ms) almost
 *               never lands in it.
 *   stage 3: the defaults (1000 us, above DiagProc)
 *            -> expect many, each one dup + one miss.
 * With Telemetry above DiagProc, its long busy-waiting UART sends (the S
 * line takes ~17 ms, longer than one 16 ms block) can also delay DiagProc
 * past the DMA's return to a READY half, so skip rises too. That is
 * expected in this build only. */
#ifndef ORDERING_BUG_WINDOW_US
#define ORDERING_BUG_WINDOW_US           1000UL
#endif
#ifndef ORDERING_BUG_TELEMETRY_PRIORITY
#define ORDERING_BUG_TELEMETRY_PRIORITY  (tskIDLE_PRIORITY + 4U)
#endif

#if defined(LAB5_ORDERING_BUG)
#define DIAG_TELEMETRY_PRIORITY  ORDERING_BUG_TELEMETRY_PRIORITY
#else
#define DIAG_TELEMETRY_PRIORITY  DIAG_TELEMETRY_PRIORITY_NORMAL
#endif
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
