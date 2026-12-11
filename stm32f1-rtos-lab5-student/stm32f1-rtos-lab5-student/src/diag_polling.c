/* Lab 5 "before" picture: the processing task samples the ADC itself.
 *
 * TICK mode (default): the task asks for one sample every 250 us, but the
 *   RTOS can only wake a task on a tick (1 ms). pdMS_TO_TICKS cannot express
 *   a quarter of a tick, so the best it can do is one sample per tick:
 *   1000 samples/s instead of 4000, and the gaps jitter with other work.
 *
 * SPIN mode (command DIAG SPIN, lasts 10 s): the task never blocks and
 *   busy-waits on the cycle counter between samples. The rate is now right,
 *   but every lower-priority task starves: the Lab 4 ThermalControl task
 *   (heartbeat LED RED1) and the SensorRx task stop running.
 *
 * Both modes print the same D lines as the DMA pipeline. Printing also runs
 * in this task (about 1.8 ms per block), which adds to the gaps between
 * samples. Watch measuredRateHz, minIntervalUs and maxIntervalUs in the
 * debugger and compare them with the pipeline. */
#include "diag.h"

#include "Adc.h"
#include "CycleCounter.h"
#include "diag_config.h"
#include "FreeRTOS.h"
#include "task.h"

#define SPIN_DURATION_MS 10000UL

volatile DiagTrace diagTrace;

static volatile bool enabled = true;
static volatile uint32_t targetRateHz = DIAG_NORMAL_RATE_HZ;
static volatile bool spinRequested;

typedef struct {
    uint16_t min;
    uint16_t max;
    uint32_t sum;
    uint32_t count;
} Accumulator;

static uint32_t lastSampleCycles;
static uint32_t samplesThisSecond;
static uint32_t secondStartCycles;
static Accumulator acc = { .min = 0xFFFFU };

static void TakeSample(void)
{
    const uint32_t now = CycleCounter_Now();
    const uint16_t sample = Adc1_ReadOnce();

    /* Interval and jitter measurement. */
    if (lastSampleCycles != 0U) {
        const uint32_t gapUs = CycleCounter_ToUs(now - lastSampleCycles);
        if (diagTrace.minIntervalUs == 0U || gapUs < diagTrace.minIntervalUs) {
            diagTrace.minIntervalUs = gapUs;
        }
        if (gapUs > diagTrace.maxIntervalUs) {
            diagTrace.maxIntervalUs = gapUs;
        }
    }
    lastSampleCycles = now;
    ++samplesThisSecond;
    if ((uint32_t)(now - secondStartCycles) >= SystemCoreClock) {
        diagTrace.measuredRateHz = samplesThisSecond;
        samplesThisSecond = 0U;
        secondStartCycles = now;
    }

    acc.min = (sample < acc.min) ? sample : acc.min;
    acc.max = (sample > acc.max) ? sample : acc.max;
    acc.sum += sample;
    ++acc.count;

    if (acc.count == DIAG_BLOCK_SAMPLES) {
        ++diagTrace.blockCount;
        const DiagSummary summary = {
            .min = acc.min, .max = acc.max,
            .avg = (uint16_t)(acc.sum / DIAG_BLOCK_SAMPLES),
            .rateHz = (uint16_t)diagTrace.measuredRateHz
        };
        acc = (Accumulator){ .min = 0xFFFFU };
        DiagConsole_SendSummary(&summary);  /* Sampling stops while this runs. */
        ++diagTrace.printedBlocks;
    }
}

static void SpinForAWhile(void)
{
    const uint32_t periodCycles = SystemCoreClock / targetRateHz;
    const TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(SPIN_DURATION_MS);
    uint32_t nextDeadline = CycleCounter_Now();
    while ((TickType_t)(end - xTaskGetTickCount()) < (portMAX_DELAY / 2U)) {
        /* Busy wait: this task never blocks, so lower priorities starve. */
        while ((int32_t)(CycleCounter_Now() - nextDeadline) < 0) { }
        nextDeadline += periodCycles;
        TakeSample();
    }
}

static void PollingTask(void *argument)
{
    (void)argument;
    /* We want 250 us, but the smallest delay a task can ask for is 1 tick.
     * pdMS_TO_TICKS(1) / 4 would be 0, which xTaskDelayUntil rejects. */
    const TickType_t period = 1U;
    TickType_t lastWake = xTaskGetTickCount();
    secondStartCycles = CycleCounter_Now();

    for (;;) {
        if (spinRequested) {
            spinRequested = false;
            SpinForAWhile();
            lastWake = xTaskGetTickCount();
        }
        DiagConsole_SendReplies();
        if (enabled) {
            TakeSample();
        }
        (void)xTaskDelayUntil(&lastWake, period);
    }
}

void DiagAcq_Start(void)
{
    diagTrace.rateHz = DIAG_NORMAL_RATE_HZ;
    Adc1_Init(ADC1_PANDA_ANALOG_CHANNEL);
    const BaseType_t created = xTaskCreate(PollingTask, "DiagPoll", 192U, NULL,
                                           DIAG_PRODUCER_PRIORITY, NULL);
    configASSERT(created == pdPASS);
}

void DiagAcq_SetEnabled(bool on)
{
    enabled = on;
}

bool DiagAcq_StartSpin(void)
{
    spinRequested = true;
    return true;
}

bool DiagAcq_RequestBurst(void)
{
    return false;                          /* Task 4 BURST: pipeline variants only. */
}

const char *DiagAcq_VariantName(void)
{
    return "polling";
}
