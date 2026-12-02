#ifndef FUSION_IRQ_H
#define FUSION_IRQ_H
#include "orientation.h"
#include "gyro_bias.h"
/* Sensor-task owned; no HAL/RTOS dependencies, allowing host regression tests. */
typedef struct
{
    Orientation orientation;
    GyroBias bias;
    float acc[3], gyro[3], mag[3];
} FusionIRQ;
void FusionIRQ_Init(FusionIRQ *s, uint32_t now_ms);
void FusionIRQ_Feed(FusionIRQ *s, uint32_t event_us, uint32_t now_ms, uint32_t source,
                    uint32_t flags, const int16_t values[6]);
void FusionIRQ_Gap(FusionIRQ *s);
void FusionIRQ_Health(FusionIRQ *s, uint32_t now_us, uint32_t now_ms);
#endif
