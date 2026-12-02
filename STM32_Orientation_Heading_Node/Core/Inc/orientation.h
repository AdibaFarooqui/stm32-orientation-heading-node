#ifndef ORIENTATION_H
#define ORIENTATION_H
#include <stdint.h>
#include <stdbool.h>
#include "basic_vqf.h"
typedef struct
{
    uint32_t state, valid, resets;
    float q[4], roll_deg, pitch_deg, heading_deg;
} OrientationOutput;
typedef struct
{
    BasicVQF_C filter;
    bool active, have_mag;
    uint32_t last_g, last_a, last_m, start, resets;
    OrientationOutput out;
} Orientation;
/* States 0 wait bias; 1 wait fresh A+G; 2 initialising; 3 running;
 * 4 sensor/timing gap; 5 numeric/input failure.
 * valid bit0 tilt, bit1 magnetic quaternion, bit2 +Y heading projection,
 * bit3 initial 3 seconds completed. Validity is NOT an accuracy guarantee.
 * Fresh flags A=1 G=2 M=4. Read-only calibration arrays; sole sensor owner.
 * Fault handling resets filter and requires fresh A+G to restart.
 * I2C peripheral recovery belongs to i2c_async.c, not this estimator module. */
void Orientation_Init(Orientation *s);
void Orientation_Update(Orientation *s, uint32_t tick, bool bias_ready, uint32_t fresh,
                        const float acc_mg[3], const float gyro_dps[3], const float mag_cal[3]);
/* IRQ application: all Orientation internal timestamps use uint32 microseconds.
 * Never mix the Us API and the legacy millisecond API on the same instance. */
void Orientation_UpdateUs(Orientation *s, uint32_t event_us, bool bias_ready, uint32_t fresh,
                          const float acc_mg[3], const float gyro_dps[3], const float mag_cal[3]);
void Orientation_Expire(Orientation *s, uint32_t now_us);
void Orientation_Gap(Orientation *s);
#endif
