#include "thermal_control.h"

#include "sensor_demo.h"

typedef enum {
    TEST_IDLE,
    TEST_ACTIVE
} TestState;

struct ThermalControl {
    TestState state;
    TickType_t testStarted;
};

static ThermalControl demo;

ThermalControl *ThermalControl_Create(void)
{
    return &demo;
}

void ThermalControl_SetStateIdle(ThermalControl *self)
{
    *self = (ThermalControl){ .state = TEST_IDLE };
}

void ThermalControl_Dispatch(ThermalControl *self, ControlEvent event, TickType_t now)
{
    switch (event) {
    case CONTROL_START_TEST:
        if (self->state == TEST_IDLE) {
            self->testStarted = now;
            self->state = TEST_ACTIVE;
            SensorDemo_setTestLed(true);
        }
        break;
    case CONTROL_CHECK_TEST_TIME:
        if (self->state == TEST_ACTIVE && (now - self->testStarted) >= pdMS_TO_TICKS(TEST_DURATION_MS)) {
            SensorDemo_setTestLed(false);
            self->state = TEST_IDLE;
        }
        break;
    }
}
