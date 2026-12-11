#ifndef SENSOR_DEMO_H
#define SENSOR_DEMO_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

#define FILTER_PERIOD_MS        10U
#define CONTROL_PERIOD_MS       50U
#define HEARTBEAT_PERIOD_MS     100U
#define TEST_DURATION_MS        10000U
#define TEMPERATURE_THRESHOLD   70

typedef struct {
    int32_t a;
    int32_t b;
} SensorPair;

typedef struct {
    SensorPair raw;
    SensorPair firstFiltered;
    SensorPair filtered;
    uint32_t filterUpdates;
    uint32_t controlUpdates;
    uint32_t heartbeatToggles;
    TickType_t maxHeartbeatGapTicks;
    bool aboveThreshold;
    bool testLedOn;
} ControlTrace;

/* Debugger observations. The receive task counts frames, and the control
 * task publishes its own observations. Neither task uses the other’s trace. */
extern volatile uint32_t receivedPairs;
extern volatile ControlTrace controlTrace;

/* Lab 5: sets up the Lab 4 hardware and tasks but does not start the
 * scheduler, so main() can add the diagnostic tasks first. */
void SensorDemo_init(TaskFunction_t controller);

/* Lab 5: lines that are not "SENSOR A B" go to this handler (DIAG commands).
 * It runs in the SensorRx task and must not block. */
typedef bool (*SensorDemo_LineHandler)(const char *line);
void SensorDemo_setLineHandler(SensorDemo_LineHandler handler);
bool SensorDemo_latestPair(SensorPair *pair);
bool SensorDemo_due(TickType_t now, TickType_t *lastRelease, TickType_t period);
void SensorDemo_waitForNextPass(TickType_t *lastWake);
void SensorDemo_recordFilter(SensorPair raw, SensorPair filtered);
void SensorDemo_recordControl(SensorPair filtered);
void SensorDemo_heartbeat(TickType_t now);
void SensorDemo_setTestLed(bool on);

#endif
