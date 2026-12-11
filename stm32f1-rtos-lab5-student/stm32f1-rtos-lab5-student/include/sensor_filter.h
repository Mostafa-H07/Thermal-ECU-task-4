#ifndef SENSOR_FILTER_H
#define SENSOR_FILTER_H

#include <stdint.h>

typedef struct SensorFilter SensorFilter;

typedef enum {
    SENSOR_CHANNEL_A,
    SENSOR_CHANNEL_B,
    SENSOR_CHANNEL_COUNT
} SensorChannel;

SensorFilter *SensorFilter_Create(SensorChannel channel);
void SensorFilter_Reset(SensorFilter *self);
int32_t SensorFilter_Update(SensorFilter *self, int32_t sample);

#endif
