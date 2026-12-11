#ifndef DIAG_H
#define DIAG_H

#include <stdbool.h>
#include <stdint.h>

#include "diag_types.h"

/* Everything worth watching in the CLion debugger (Watches: diagTrace).
 * Nothing here is printed: read it in the debugger, at the end of a run
 * or with a live watch. Pausing the CPU does NOT pause the timer, ADC and
 * DMA, so right after a pause the loss counters jump by a few blocks.
 * Each field has exactly one writer, named in the comment. */
typedef struct {
    uint32_t rateHz;               /* Current sample rate.        [processing task (BURST), polling task] */
    uint32_t blockCount;           /* Blocks captured so far.     [DMA callback or polling task] */
    uint32_t printedBlocks;        /* D lines sent to the UART.   [Telemetry, or polling task] */
    uint32_t dmaOverruns;          /* DMA re-entered a half that was not FREE.   [DMA callback] */
    uint32_t discardedBlocks;      /* Overwritten while PROCESSING, not printed. [processing task] */
    uint32_t skippedBlocks;        /* Overwritten while still READY (never read). [DMA callback] */
    uint32_t ownershipViolations;  /* Task read a half while the DMA was in it.  [processing task] */
    uint32_t illegalTransitions;   /* A state change not in the legal cycle.     [callback/task] */
    HalfState half[2];             /* Ownership of each ping-pong half.          [callback/task] */
    uint32_t lastCallbackUs;       /* Duration of the last DMA callback.         [DMA callback] */
    uint32_t maxCallbackUs;        /* Longest DMA callback (L3-QA3).             [DMA callback] */
    uint32_t maxLatencyUs;         /* Block READY -> task starts it.             [processing task] */
    uint32_t maxProcessingUs;      /* Time to compute one block's statistics.    [processing task] */
    uint32_t maxPrintUs;           /* Time to send one D line (incl. DIAG SLOW). [Telemetry, or polling task] */
    uint32_t slowMs;               /* Injected extra delay per D line.           [command] */

    /* Task 4: diagnostic stream (pipeline variants). The ring's own counters
     * (head, tail, hw, ovf) live in diagRing (diag_ring.h). */
    uint32_t prodSeq;              /* Last record seq created (pushed or dropped). [processing task] */
    uint32_t consSeq;              /* Last record seq read; also the dup/miss reference. [Telemetry] */
    uint32_t missCount;            /* Records missing: gaps in the seq.          [Telemetry] */
    uint32_t dupCount;             /* Records with seq <= consSeq (dup/reorder). [Telemetry] */
    uint32_t maxAgeUs;             /* Largest READY -> D-line-sent age.          [Telemetry] */
    uint32_t staleCount;           /* Records older than DIAG_STALE_AGE_US.      [Telemetry] */
    uint32_t gapMinUs;             /* Shortest time between two DMA callbacks.   [DMA callback] */
    uint32_t gapMaxUs;             /* Longest time between two DMA callbacks.    [DMA callback] */
    uint32_t measRateHz;           /* 64 samples / callback gap, ~1 s average.   [DMA callback] */

    /* Task 4 R6: BURST. A request is a counter step, never a shared flag:
     * DiagProc starts a burst when burstRequests != burstHandled. */
    uint32_t burstRequests;        /* DIAG BURST commands received.              [command] */
    uint32_t burstHandled;         /* burstRequests value already acted on.      [processing task] */
    uint32_t burstBlocksLeft;      /* 8 kHz blocks still to go (0 = no burst).   [processing task] */
    /* Task 4 R6: PAUSE. Same pattern: Telemetry starts a pause when
     * pauseRequests changes, and ends it at pauseUntilTick. */
    uint32_t pauseRequests;        /* DIAG PAUSE commands received.              [command] */
    uint32_t pauseUntilTick;       /* Tick count at which the pause ends.        [command] */
    uint32_t paused;               /* 1 while Telemetry skips the drain.         [Telemetry] */

    /* Polling variant only. */
    uint32_t measuredRateHz;       /* Samples actually taken in the last second. [polling task] */
    uint32_t minIntervalUs;        /* Shortest gap between two samples.          [polling task] */
    uint32_t maxIntervalUs;        /* Longest gap between two samples (jitter).  [polling task] */
} DiagTrace;

extern volatile DiagTrace diagTrace;

/* --- Acquisition: one implementation per variant ---------------------- */
/* diag_pipeline.c: TIM3 -> ADC1 -> DMA ping-pong -> processing task.
 * diag_polling.c : a task that reads the ADC itself (the "before"). */
void DiagAcq_Start(void);
void DiagAcq_SetEnabled(bool enabled);
bool DiagAcq_StartSpin(void);          /* Polling variant only. */
bool DiagAcq_RequestBurst(void);       /* Pipeline variants only (false otherwise). */
const char *DiagAcq_VariantName(void);

/* --- Console: UART output and DIAG commands (diag_console.c) ---------- */
/* Exactly one task writes to the UART: Telemetry in the pipeline variants,
 * the polling task in the polling variant. Command replies are queued by
 * SensorRx and sent by that task too (DiagConsole_SendReplies). */

/* Snapshot of all counters for one S line, filled in by Telemetry. */
typedef struct {
    const char *variant;
    bool clkHse;
    uint32_t rateHz, prod, cons, occ, hw, ovf;
    uint32_t dmaovr, disc, skip, own, miss, dup, ageUs;
    uint32_t cbUs, latUs, procUs, measHz, gapMinUs, gapMaxUs;
} DiagStatus;

void DiagConsole_Init(void);
/* Polling variant: D,<min>,<max>,<avg>,<rateHz> (lab format, includes DIAG SLOW). */
void DiagConsole_SendSummary(const DiagSummary *summary);
/* Pipeline: D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs> (no delay inside). */
void DiagConsole_SendRecord(uint32_t seq, const DiagSummary *summary, uint32_t ageUs);
/* Pipeline: S <variant> clk=... gapmax=... */
void DiagConsole_SendStatus(const DiagStatus *status);
void DiagConsole_SendReplies(void);
/* Called by the SensorRx task for each received line. True if handled. */
bool DiagConsole_HandleLine(const char *line);

#endif
