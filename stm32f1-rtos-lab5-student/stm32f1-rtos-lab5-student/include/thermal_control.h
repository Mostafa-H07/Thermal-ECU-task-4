#ifndef THERMAL_CONTROL_H
#define THERMAL_CONTROL_H

#include "FreeRTOS.h"

typedef struct ThermalControl ThermalControl;

typedef enum {
    CONTROL_START_TEST,
    CONTROL_CHECK_TEST_TIME
} ControlEvent;



ThermalControl *ThermalControl_Create(void);

void ThermalControl_SetStateIdle(ThermalControl *self);

void ThermalControl_Dispatch(ThermalControl *self, ControlEvent event, TickType_t now);

#endif
