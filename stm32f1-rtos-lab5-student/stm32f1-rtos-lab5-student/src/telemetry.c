/* Task 4 R2, R4, R5: the Telemetry task.
 *
 * Every DIAG_TELEMETRY_PERIOD_MS (5 ms) it
 *   1. sends the queued command replies (ACK / ERR),
 *   2. drains the ring: one D line per record, checking seq and age (R4),
 *   3. once per second, sends the S line with all counters (R5).
 * It is the only task that writes to the UART, so lines never interleave.
 *
 * The UART output busy-waits (~87 us per byte, ~3 ms per D line), which is
 * why this work lives here and not in DiagProc: a slow line only fills the
 * ring, it never makes DiagProc miss a block. */
#include "telemetry.h"

#include "diag.h"
#include "diag_config.h"
#include "diag_ring.h"
#include "CycleCounter.h"
#include "stm32f1xx.h"
#include "FreeRTOS.h"
#include "task.h"

/* True if SYSCLK runs from the external crystal: directly, or through the
 * PLL with HSE as the PLL source. Otherwise it is the internal HSI. */
static bool ClockIsHse(void)
{
    const uint32_t cfgr = RCC->CFGR;
    const uint32_t sws = cfgr & RCC_CFGR_SWS;
    if (sws == RCC_CFGR_SWS_HSE) {
        return true;
    }
    return sws == RCC_CFGR_SWS_PLL && (cfgr & RCC_CFGR_PLLSRC) != 0U;
}

/* R4: missing and duplicated / reordered records. consSeq starts at 0 and
 * the first block is seq 1, so the very first record is not a gap. */
static void CheckSequence(uint32_t seq)
{
    const uint32_t last = diagTrace.consSeq;
    if (seq <= last) {
        ++diagTrace.dupCount;                     /* consSeq unchanged. */
    } else {
        if (seq > last + 1U) {
            diagTrace.missCount += seq - last - 1U;
        }
        diagTrace.consSeq = seq;
    }
}

/* One D line. Age is taken right before sending, after any DIAG SLOW delay,
 * so it really is "block READY -> line sent". */
static void SendRecord(const DiagRecord *rec)
{
    const uint32_t start = CycleCounter_Now();
    const uint32_t slowMs = diagTrace.slowMs;
    if (slowMs != 0U) {
        /* Injected slow consumer (DIAG SLOW <ms>). It blocks instead of
         * spinning, so the other tasks keep running. */
        vTaskDelay(pdMS_TO_TICKS(slowMs));
    }

    const uint32_t ageUs = CycleCounter_ToUs(CycleCounter_Now() - rec->readyCycles);
    if (ageUs > diagTrace.maxAgeUs) {
        diagTrace.maxAgeUs = ageUs;
    }
    if (ageUs > DIAG_STALE_AGE_US) {
        ++diagTrace.staleCount;
    }
    DiagConsole_SendRecord(rec->seq, &rec->s, ageUs);
    ++diagTrace.printedBlocks;

    const uint32_t us = CycleCounter_ToUs(CycleCounter_Now() - start);
    if (us > diagTrace.maxPrintUs) {
        diagTrace.maxPrintUs = us;
    }
}

static void SendStatus(void)
{
    /* Each value is one aligned 32-bit read, so none of them is torn. They
     * are read a few microseconds apart, so the line is a near-snapshot. */
    const uint32_t head = diagRing.head;
    const DiagStatus status = {
        .variant = DiagAcq_VariantName(),
        .clkHse = ClockIsHse(),
        .rateHz = diagTrace.rateHz,
        .prod = diagTrace.prodSeq,
        .cons = diagTrace.consSeq,
        .occ = head - diagRing.tail,
        .hw = diagRing.hw,
        .ovf = diagRing.ovf,
        .dmaovr = diagTrace.dmaOverruns,
        .disc = diagTrace.discardedBlocks,
        .skip = diagTrace.skippedBlocks,
        .own = diagTrace.ownershipViolations,
        .miss = diagTrace.missCount,
        .dup = diagTrace.dupCount,
        .ageUs = diagTrace.maxAgeUs,
        .cbUs = diagTrace.maxCallbackUs,
        .latUs = diagTrace.maxLatencyUs,
        .procUs = diagTrace.maxProcessingUs,
        .measHz = diagTrace.measRateHz,
        .gapMinUs = diagTrace.gapMinUs,
        .gapMaxUs = diagTrace.gapMaxUs,
    };
    DiagConsole_SendStatus(&status);
}

static void TelemetryTask(void *argument)
{
    (void)argument;
    const TickType_t period = pdMS_TO_TICKS(DIAG_TELEMETRY_PERIOD_MS);
    const TickType_t statusPeriod = pdMS_TO_TICKS(DIAG_STATUS_PERIOD_MS);
    TickType_t lastWake = xTaskGetTickCount();
    TickType_t nextStatus = lastWake + statusPeriod;

    for (;;) {
        (void)xTaskDelayUntil(&lastWake, period);

        DiagConsole_SendReplies();

        /* ---- PAUSE check goes here (DIAG PAUSE <ms>, next step) ----------
         * While paused, skip ONLY the drain below; replies (above) and the
         * S line (below) keep going, so the ring visibly fills up. */

        /* Drain. At most RING_SIZE records per pass: when the consumer is
         * slower than the producer (DIAG SLOW 20) the ring never empties,
         * and an unbounded loop would starve the replies and the S line. */
        DiagRecord rec;
        for (uint32_t n = 0U; n < RING_SIZE && Ring_Pop(&diagRing, &rec); ++n) {
            CheckSequence(rec.seq);
            SendRecord(&rec);
        }

        /* Once per second. The signed compare stays right across the tick
         * counter's wrap. If we fell behind by more than one period, start
         * over from now instead of sending a burst of catch-up S lines. */
        const TickType_t now = xTaskGetTickCount();
        if ((int32_t)(now - nextStatus) >= 0) {
            SendStatus();
            nextStatus += statusPeriod;
            if ((int32_t)(now - nextStatus) >= 0) {
                nextStatus = now + statusPeriod;
            }
        }
    }
}

void Telemetry_Start(void)
{
    const BaseType_t created = xTaskCreate(TelemetryTask, "Telemetry",
                                           DIAG_TELEMETRY_STACK_WORDS, NULL,
                                           DIAG_TELEMETRY_PRIORITY, NULL);
    configASSERT(created == pdPASS);
}
