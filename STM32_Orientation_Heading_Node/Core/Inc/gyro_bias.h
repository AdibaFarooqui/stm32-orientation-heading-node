#ifndef GYRO_BIAS_H
#define GYRO_BIAS_H
#include <stdint.h>
/* Application-specific stationary-window detector, not VQF rest detection.
 * Slow constant rotation can be indistinguishable from bias: user must hold still.
 * Call from the sensor task only. Time is uint32 milliseconds. */
typedef enum
{
    BIAS_SETTLING = 0,
    BIAS_COLLECTING = 1,
    BIAS_READY = 2,
    BIAS_RETRY = 3
} BiasState;
typedef struct
{
    BiasState state;
    uint32_t attempt, timeouts, retry_start;
    uint32_t boot, first, last, n, rejected, reason;
    float mean[3], m2[3], gmin[3], gmax[3], amin[3], amax[3], bias[3];
} GyroBias;
void GyroBias_Init(GyroBias *b, uint32_t now);
/* fresh_pair must mean successful fresh accel AND gyro; a is calibrated mg,
 * g is UNCORRECTED dps. Returns 1 only on transition to READY. */
int GyroBias_Update(GyroBias *b, uint32_t now, int fresh_pair, const float a[3], const float g[3]);
#endif
