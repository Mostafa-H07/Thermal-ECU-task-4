#include "sensor_filter.h"

#include <stddef.h>

struct SensorFilter {
    int32_t history;
};

/* Static allocation gives each channel a separate instance. */
static SensorFilter filters[SENSOR_CHANNEL_COUNT];

SensorFilter *SensorFilter_Create(SensorChannel channel)
{
    if ((unsigned int)channel >= SENSOR_CHANNEL_COUNT) {
        return NULL;
    }
    return &filters[channel];
}

void SensorFilter_Reset(SensorFilter *self)
{
    self->history = 0;
}

int32_t SensorFilter_Update(SensorFilter *self, int32_t sample)
{
    self->history = (self->history + sample) / 2;
    return self->history;
}
