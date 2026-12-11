/* Lab 5 acquisition pipeline, Task 4 version (diagnostic stream):
 *
 *   TIM3 (4 kHz) ------TRGO--> ADC1 --> DMA1 ch1 --> adcBuffer[128] (circular)
 *                                                   [ half 0 | half 1 ]
 *   DMA half/full interrupt --> OnDmaEvent (tiny)  --notify-->  processing task
 *   processing task (DiagProc): min / max / avg --> DiagRecord --> SPSC ring
 *   Telemetry task (telemetry.c): ring --> D lines + S line --> UART
 *
 * Build variants (CMake option LAB5_VARIANT):
 *   pipeline      correct ping-pong
 *   ownership_bug the callback hands over the WRONG half (see BUG 1)
 *   ordering_bug  Ring_Push publishes head before the record (BUG 2, diag_ring.c)
 *   polling       diag_polling.c instead of this file
 *
 *   Run config: $CMakeCurrentExecutableName$, --build "$CMakeCurrentBuildDir$" --target flash
 */
#include "diag.h"
#include "stm32f1xx.h"
#include "Adc.h"
#include "CycleCounter.h"
#include "Dma.h"
#include "Tim.h"
#include "diag_config.h"
#include "diag_ring.h"
#include "telemetry.h"
#include "FreeRTOS.h"
#include "task.h"

volatile DiagTrace diagTrace;

/* ---- Buffer-state trace: the "legal transitions" evidence -------------- */
#define STATE_TRACE_LENGTH 32U

typedef struct {
    uint32_t cycles;   /* When (cycle counter). */
    uint32_t seq;      /* Block number involved. */
    uint8_t half;      /* 0 or 1. */
    uint8_t from;      /* HalfState before. */
    uint8_t to;        /* HalfState after. */
    uint8_t byIsr;     /* 1 = DMA callback, 0 = processing task. */
} StateEvent;

/* Circular log of the last 32 transitions. Watch stateTrace in the debugger
 * and follow stateTraceCount; the newest entry is (count - 1) % 32. */
volatile StateEvent stateTrace[STATE_TRACE_LENGTH];
volatile uint32_t stateTraceCount;

/* ---- The ping-pong buffer --------------------------------------------- */
static volatile uint16_t adcBuffer[DIAG_DMA_SAMPLES];  /* 256 bytes. */

typedef struct {
    uint32_t seq;
    uint32_t stampCycles;
    uint32_t rateHz;
} BlockInfo;

static volatile HalfState halfState[2];
static volatile BlockInfo blockInfo[2];

static TaskHandle_t producerTask;
static volatile bool enabled;
/* Rate TIM3 is set to. The callback tags each block with it at completion.
 * TIM3 applies a new rate at its next overflow (within one sample), early
 * in the block that is filling, so that block is mostly at the new rate
 * and gets the new tag.                                  [processing task] */
static volatile uint32_t currentRateHz = DIAG_NORMAL_RATE_HZ;
static uint32_t burstLastSeq;    /* seq of the last block counted in the burst. [processing task] */

/* Callback-gap measurement state. All of it is written only by the DMA
 * callback; the results go to diagTrace.gapMinUs / gapMaxUs / measRateHz. */
static uint32_t gapPrevCycles;   /* Start of the previous callback. */
static uint32_t gapRateHz;       /* Rate the current min/max belong to (0 = none yet). */
static uint32_t gapSettle;       /* Gaps still to ignore after a rate change. */
static uint32_t rateWinCycles;   /* Sum of the gaps in the current ~1 s window. */
static uint32_t rateWinBlocks;   /* Number of gaps in that window. */
/* Set by DIAG ON [command], cleared by the DMA callback: the first gap after
 * a restart spans the whole OFF time, so measuring starts fresh. */
static volatile bool gapRestart;

/* Callers hold the interrupt lock (the ISR itself, or a task critical
 * section), so the ISR and the task never interleave inside this function. */
static void SetHalfState(uint8_t half, HalfState to, uint32_t seq, bool byIsr)
{
    const HalfState from = halfState[half];
    halfState[half] = to;
    diagTrace.half[half] = to;

    const uint32_t index = stateTraceCount % STATE_TRACE_LENGTH;
    stateTrace[index] = (StateEvent){
        .cycles = CycleCounter_Now(), .seq = seq, .half = half,
        .from = (uint8_t)from, .to = (uint8_t)to, .byIsr = byIsr ? 1U : 0U
    };
    stateTraceCount = stateTraceCount + 1U;
}

/* Time between consecutive callbacks (= one block of 64 samples): min, max
 * and the measured sample rate. Called from the DMA callback only; it costs a
 * few subtractions and one 32-bit divide per call, plus one more divide once
 * per second. */
static void MeasureCallbackGap(uint32_t now)
{
    if (gapRestart) {
        /* Restarted after DIAG OFF: the gap that ends now is meaningless,
         * but min/max/rate of this sample rate stay valid. */
        gapRestart = false;
        gapSettle = 0U;
        rateWinCycles = 0U;
        rateWinBlocks = 0U;
    } else if (currentRateHz != gapRateHz) {
        /* First call, or the sample rate changed (DIAG BURST and back): start
         * fresh so each rate gets its own values. The gap that ends now, and
         * the next one (TIM3 takes a new rate at its next overflow), still
         * contain old-rate samples, so ignore both. */
        gapRateHz = currentRateHz;
        diagTrace.gapMinUs = 0U;
        diagTrace.gapMaxUs = 0U;
        rateWinCycles = 0U;
        rateWinBlocks = 0U;
        gapSettle = 1U;
    } else if (gapSettle != 0U) {
        --gapSettle;
    } else {
        const uint32_t gapCycles = now - gapPrevCycles;
        const uint32_t gapUs = CycleCounter_ToUs(gapCycles);
        if (diagTrace.gapMinUs == 0U || gapUs < diagTrace.gapMinUs) {
            diagTrace.gapMinUs = gapUs;
        }
        if (gapUs > diagTrace.gapMaxUs) {
            diagTrace.gapMaxUs = gapUs;
        }
        /* measRateHz = samples / seconds over a ~1 s window. In units of
         * 1000 cycles everything stays in 32 bits: at 8 kHz and 8 MHz the
         * numerator is 8000 * 8000 = 64e6. */
        rateWinCycles += gapCycles;
        ++rateWinBlocks;
        if (rateWinCycles >= SystemCoreClock) {
            const uint32_t kCycles = rateWinCycles / 1000U;
            diagTrace.measRateHz = (rateWinBlocks * DIAG_BLOCK_SAMPLES * (SystemCoreClock / 1000U)
                                    + kCycles / 2U) / kCycles;
            rateWinCycles = 0U;
            rateWinBlocks = 0U;
        }
    }
    gapPrevCycles = now;
}

/* ---- DMA callback: runs in the interrupt, must stay tiny --------------- */
static void OnDmaEvent(Dma_Event event)
{
    const uint32_t start = CycleCounter_Now();
    MeasureCallbackGap(start);

    /* Which half did the DMA just finish? */
    uint8_t done = (event == DMA_FIRST_HALF_DONE) ? 0U : 1U;
#if defined(LAB5_OWNERSHIP_BUG)
    /* BUG 1: off-by-one-half. This hands the task the half the DMA has
     * just STARTED filling, not the one it finished. The task then reads
     * samples while the DMA is still writing them. */
    done ^= 1U;
#endif
    const uint8_t next = done ^ 1U;           /* The DMA continues there. */

    /* Capture only: sequence number, timestamp, rate. */
    const uint32_t seq = diagTrace.blockCount + 1U;
    diagTrace.blockCount = seq;
    blockInfo[done] = (BlockInfo){ .seq = seq, .stampCycles = start, .rateHz = currentRateHz };

    /* FILLING -> READY for the finished half. */
    if (halfState[done] != HALF_FILLING) {
        ++diagTrace.illegalTransitions;
    }
    SetHalfState(done, HALF_READY, seq, true);

    /* FREE -> FILLING for the half the DMA has entered. The DMA never
     * waits: if that half is not FREE, its data is being overwritten. */
    if (halfState[next] != HALF_FREE) {
        ++diagTrace.dmaOverruns;
        if (halfState[next] == HALF_READY) {
            ++diagTrace.skippedBlocks;     /* The task never got to it. */
        }
    }
    SetHalfState(next, HALF_FILLING, blockInfo[next].seq, true);

    /* Release the processing task (ISR-safe API, no waiting). */
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(producerTask, &higherPriorityTaskWoken);

    const uint32_t us = CycleCounter_ToUs(CycleCounter_Now() - start);
    diagTrace.lastCallbackUs = us;
    if (us > diagTrace.maxCallbackUs) {
        diagTrace.maxCallbackUs = us;
    }
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
    /* No statistics, no formatting, no UART, no LEDs, no mutex here. */
}

/* ---- Processing task ------------------------------ */

/* True if the DMA's write position is inside the given half right now. */
static bool DmaIsInside(uint8_t half)
{
    const uint32_t writeIndex = DIAG_DMA_SAMPLES - Dma1Ch1_Remaining();
    return (writeIndex / DIAG_BLOCK_SAMPLES) == half;
}

static void ComputeStatistics(uint8_t half, DiagSummary *out)
{
    const volatile uint16_t *samples = &adcBuffer[half * DIAG_BLOCK_SAMPLES];
    uint16_t min = 0xFFFFU;
    uint16_t max = 0U;
    uint32_t sum = 0U;
    for (uint32_t i = 0; i < DIAG_BLOCK_SAMPLES; ++i) {
        const uint16_t s = samples[i];
        min = (s < min) ? s : min;
        max = (s > max) ? s : max;
        sum += s;
    }
    out->min = min;
    out->max = max;
    out->avg = (uint16_t)(sum / DIAG_BLOCK_SAMPLES);
}

static void SetSampleRate(uint32_t rateHz)
{
    currentRateHz = rateHz;
    diagTrace.rateHz = rateHz;
    Tim3_SetRate(rateHz);
}

/* DIAG BURST, run by DiagProc once per block it takes (seq = that block).
 *
 * A new request (burstRequests moved) starts, or restarts, a burst of
 * DIAG_BURST_BLOCKS blocks. The block filling right now (seq + 1) is the
 * first one tagged 8000, so blocks seq+1 .. seq+1250 make the burst.
 * Blocks are counted by seq, not by how many DiagProc processed, so lost
 * blocks (skip, disc) still count and the burst lasts exactly 1250 blocks.
 * When the count reaches 0 (DiagProc has the 1250th block), the rate goes
 * back to NORMAL and block 1251, filling now, is tagged 4000 again. */
static void UpdateBurst(uint32_t seq)
{
    const uint32_t requests = diagTrace.burstRequests;
    if (requests != diagTrace.burstHandled) {
        diagTrace.burstHandled = requests;
        diagTrace.burstBlocksLeft = DIAG_BURST_BLOCKS;
        burstLastSeq = seq;
        if (currentRateHz != DIAG_BURST_RATE_HZ) {
            SetSampleRate(DIAG_BURST_RATE_HZ);
        }
        return;
    }
    if (diagTrace.burstBlocksLeft == 0U) {
        return;                            /* No burst running. */
    }
    const uint32_t advanced = seq - burstLastSeq;
    burstLastSeq = seq;
    if (advanced >= diagTrace.burstBlocksLeft) {
        diagTrace.burstBlocksLeft = 0U;
        SetSampleRate(DIAG_NORMAL_RATE_HZ);
    } else {
        diagTrace.burstBlocksLeft = diagTrace.burstBlocksLeft - advanced;
    }
}

/* Return the READY half, or -1 if none. At most one half is READY at a
 * time: every callback marks the finished half READY and the other FILLING. */
static int FindReadyHalf(void)
{
    if (halfState[0] == HALF_READY) {
        return 0;
    }
    return (halfState[1] == HALF_READY) ? 1 : -1;
}

static void ProcessingTask(void *argument)
{
    (void)argument;
    for (;;) {
        /* Sleep until the DMA callback releases a block. The notification
         * counts, so two quick callbacks are not merged into one. Command
         * replies are Telemetry's job now, so no timeout is needed. */
        (void)ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

        /* READY -> PROCESSING (the task now owns the half). */
        taskENTER_CRITICAL();
        const int found = FindReadyHalf();
        BlockInfo info = { 0 };
        if (found >= 0) {
            info = blockInfo[found];
            SetHalfState((uint8_t)found, HALF_PROCESSING, info.seq, false);
        }
        taskEXIT_CRITICAL();
        if (found < 0) {
            continue;                      /* Timeout or overwritten block. */
        }
        const uint8_t half = (uint8_t)found;
        UpdateBurst(info.seq);             /* One register write at most. */

        const uint32_t start = CycleCounter_Now();
        const uint32_t latencyUs = CycleCounter_ToUs(start - info.stampCycles);
        if (latencyUs > diagTrace.maxLatencyUs) {
            diagTrace.maxLatencyUs = latencyUs;
        }

        /* Ownership guard: the DMA must not be writing what we read. */
        bool violated = DmaIsInside(half);
        DiagSummary summary;
        ComputeStatistics(half, &summary);
        summary.rateHz = (uint16_t)info.rateHz;
        violated = violated || DmaIsInside(half);
        if (violated) {
            ++diagTrace.ownershipViolations;
        }
        const uint32_t processingUs = CycleCounter_ToUs(CycleCounter_Now() - start);
        if (processingUs > diagTrace.maxProcessingUs) {
            diagTrace.maxProcessingUs = processingUs;
        }

        /* PROCESSING -> FREE, unless the DMA took the half back meanwhile.
         * The samples are no longer needed: the summary is a copy. */
        taskENTER_CRITICAL();
        const bool stillOurs = halfState[half] == HALF_PROCESSING;
        if (stillOurs) {
            SetHalfState(half, HALF_FREE, info.seq, false);
        }
        taskEXIT_CRITICAL();

        if (!stillOurs) {
            ++diagTrace.discardedBlocks;   /* Overwritten: never send it. */
            continue;
        }

        /* Hand the result to Telemetry through the ring. This takes a few
         * microseconds and never waits, so DiagProc is back in time for the
         * next block however slow the UART is. seq and readyCycles come from
         * the DMA callback: a block lost anywhere (skip, disc, ovf) leaves a
         * gap in seq that Telemetry and the laptop can see. */
        const DiagRecord record = {
            .seq = info.seq, .readyCycles = info.stampCycles, .s = summary
        };
        diagTrace.prodSeq = record.seq;
        (void)Ring_Push(&diagRing, &record);   /* Full: dropped, counted in diagRing.ovf. */
    }
}

/* ---- Public interface ------------------------------------------------- */

void DiagAcq_Start(void)
{
    diagTrace.rateHz = DIAG_NORMAL_RATE_HZ;

    const BaseType_t created = xTaskCreate(ProcessingTask, "DiagProc", 192U, NULL,
                                           DIAG_PRODUCER_PRIORITY, &producerTask);
    configASSERT(created == pdPASS);
    Telemetry_Start();                     /* Task 4: the ring's consumer, owns the UART. */

    /* Initial ownership: the DMA starts in half 0, half 1 is free. */
    halfState[0] = HALF_FILLING;
    halfState[1] = HALF_FREE;
    diagTrace.half[0] = HALF_FILLING;
    diagTrace.half[1] = HALF_FREE;

    /* Debug only: freeze TIM3 while the debugger halts the CPU, so a Pause
     * stops the triggers, the ADC and the DMA too. No effect in a normal run. */
    DBGMCU->CR |= DBGMCU_CR_DBG_TIM3_STOP;
    Tim3_InitTrigger(DIAG_NORMAL_RATE_HZ);
    Adc1_Init(ADC1_PANDA_ANALOG_CHANNEL);
    Dma1Ch1_StartCircular(Adc1_DataRegister(), adcBuffer, DIAG_DMA_SAMPLES,
                          OnDmaEvent, DIAG_DMA_IRQ_PRIORITY);
    Adc1_StartTimerTriggeredDma();
    DiagAcq_SetEnabled(true);
}

void DiagAcq_SetEnabled(bool on)
{
    enabled = on;
    if (on) {
        gapRestart = true;                 /* Before the timer runs again. */
        Tim3_Start();
    } else {
        Tim3_Stop();
    }
}

bool DiagAcq_StartSpin(void)
{
    return false;                          /* Polling variant only. */
}

/* Console (SensorRx) side of DIAG BURST: only steps the request counter. */
bool DiagAcq_RequestBurst(void)
{
    diagTrace.burstRequests = diagTrace.burstRequests + 1U;
    return true;
}

const char *DiagAcq_VariantName(void)
{
#if defined(LAB5_OWNERSHIP_BUG)
    return "ownership_bug";
#elif defined(LAB5_ORDERING_BUG)
    return "ordering_bug";
#else
    return "pipeline";
#endif
}
