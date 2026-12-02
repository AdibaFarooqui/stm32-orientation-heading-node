/* SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 * SPDX-License-Identifier: MIT
 * C adaptation, 2026; reference provenance in THIRD_PARTY.md.
 * Keep double-precision Butterworth state/coefficients as in upstream's
 * single-precision build: a float-only low-cutoff filter loses precision. */

#include "basic_vqf.h"
#include <math.h>
#include <float.h>
#include <string.h>

#define PI_F 3.14159265358979323846f

// Calculate the magnitude of a vector (works for both 3D vectors and quaternions).
static float norm(const float *v, unsigned n)
{
    float x = 0;
    for (unsigned i = 0; i < n; i++)
        x += v[i] * v[i];
    return sqrtf(x);
}

// Scale a vector to length 1. Return false if the magnitude is invalid or too small.
static bool normalize(float *v, unsigned n)
{
    float x = norm(v, n);
    if (!isfinite(x) || x < FLT_EPSILON)
        return false;

    for (unsigned i = 0; i < n; i++)
        v[i] /= x;
    return true;
}

// Check for invalid sensor values and make sure the time step is between 0 and 100 ms.
static bool valid(const float v[3], float dt)
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]) && isfinite(dt) && dt > 0 &&
           dt <= 0.1f;
}

// Multiply two quaternions to combine rotations. The temporary array also
// means 'out' can be the same array as one of the inputs.
static void mul(const float x[4], const float y[4], float out[4])
{
    float q[4] = {x[0] * y[0] - x[1] * y[1] - x[2] * y[2] - x[3] * y[3],
                  x[0] * y[1] + x[1] * y[0] + x[2] * y[3] - x[3] * y[2],
                  x[0] * y[2] - x[1] * y[3] + x[2] * y[0] + x[3] * y[1],
                  x[0] * y[3] + x[1] * y[2] - x[2] * y[1] + x[3] * y[0]};
    memcpy(out, q, sizeof q);
}

// Rotate a 3D vector using quaternion q. This is used to express sensor
// measurements in the estimated reference frame.
void BVQF_Rotate(const float q[4], const float v[3], float out[3])
{
    float r[3] = {
        (1 - 2 * q[2] * q[2] - 2 * q[3] * q[3]) * v[0] + 2 * v[1] * (q[2] * q[1] - q[0] * q[3]) +
            2 * v[2] * (q[0] * q[2] + q[3] * q[1]),
        2 * v[0] * (q[0] * q[3] + q[2] * q[1]) + v[1] * (1 - 2 * q[1] * q[1] - 2 * q[3] * q[3]) +
            2 * v[2] * (q[2] * q[3] - q[1] * q[0]),
        2 * v[0] * (q[3] * q[1] - q[0] * q[2]) + 2 * v[1] * (q[0] * q[1] + q[3] * q[2]) +
            v[2] * (1 - 2 * q[1] * q[1] - 2 * q[2] * q[2])};
    memcpy(out, r, sizeof r);
}

// Work out the coefficients for the accelerometer's Butterworth low-pass filter.
// The 3.0 sets its time constant to 3 seconds, helping smooth short-term motion.
static void coeff(float dt, double b[3], double a[2])
{
    double c = tan(sqrt(2.0) * 0.5 * (double)dt / 3.0);
    double d = c * c + sqrt(2.0) * c + 1;
    b[0] = c * c / d;
    b[1] = 2 * b[0];
    b[2] = b[0];
    a[0] = 2 * (c * c - 1) / d;
    a[1] = (1 - sqrt(2.0) * c + c * c) / d;
}

// Reset the filter. Identity quaternions [1,0,0,0] represent no rotation.
void BVQF_Init(BasicVQF_C *s)
{
    memset(s, 0, sizeof *s);
    s->gyr_q[0] = s->acc_q[0] = 1;
    s->mag_init = 1;

    // Start with a 10 ms sample interval and mark the LP filter as uninitialised.
    s->acc_dt = .01f;
    coeff(s->acc_dt, s->b, s->a);
    for (unsigned i = 0; i < 6; i++)
        s->lp_state[i] = NAN;
}

// Integrate the gyroscope's angular velocity to update the rotation quaternion.
// g is in rad/s and dt is the time since the previous gyro update, in seconds.
bool BVQF_Gyro(BasicVQF_C *s, const float g[3], float dt)
{
    if (!valid(g, dt))
        return false;

    float n = norm(g, 3); // Overall angular speed.
    if (!isfinite(n))
        return false;

    if (n > FLT_EPSILON)
    {
        // Angle turned = angular speed * dt. Quaternions use half this angle.
        float h = n * dt * .5f;
        float k = sinf(h) / n;
        float q[4] = {cosf(h), k * g[0], k * g[1], k * g[2]};

        // Apply this small rotation to the previous gyro orientation.
        mul(s->gyr_q, q, s->gyr_q);
    }

    // Keep the quaternion at unit length to limit numerical errors.
    return normalize(s->gyr_q, 4);
}

// Use the acceleration/gravity direction to correct tilt drift from the gyro.
bool BVQF_Accel(BasicVQF_C *s, const float acc[3], float dt)
{
    if (!valid(acc, dt) || norm(acc, 3) < FLT_EPSILON)
        return false;

    // Recalculate the filter coefficients if the sample interval changes.
    if (dt != s->acc_dt)
    {
        double b[3], a[2];
        coeff(dt, b, a);

        // Adjust the stored filter state so changing dt doesn't cause a jump.
        if (!isnan(s->lp_state[0]))
            for (unsigned i = 0; i < 3; i++)
            {
                s->lp_state[2 * i] += (s->b[0] - b[0]) * (double)s->last_acc[i];
                s->lp_state[2 * i + 1] +=
                    (s->b[1] - b[1] - s->a[0] + a[0]) * (double)s->last_acc[i];
            }

        memcpy(s->b, b, sizeof b);
        memcpy(s->a, a, sizeof a);
        s->acc_dt = dt;
    }

    // Rotate the measured acceleration using the gyro-based orientation.
    float e[3];
    BVQF_Rotate(s->gyr_q, acc, e);

    if (isnan(s->lp_state[0]))
    {
        // At startup, average the readings before starting the low-pass filter.
        if (isnan(s->lp_state[1]))
        {
            s->lp_state[1] = 0;
            for (unsigned i = 0; i < 3; i++)
                s->lp_state[2 + i] = 0;
        }

        s->lp_state[1]++;
        s->init_time += (double)dt;
        for (unsigned i = 0; i < 3; i++)
        {
            s->lp_state[2 + i] += e[i];
            s->last_acc[i] = (float)(s->lp_state[2 + i] / s->lp_state[1]);
        }

        // Once 3 seconds have passed, initialise the recursive filter states.
        /* At constant dt use upstream's float count*Ts boundary exactly. */
        if ((float)s->init_time >= 3.0f)
        {
            for (unsigned i = 0; i < 3; i++)
            {
                s->lp_state[2 * i] = (double)s->last_acc[i] * (1 - s->b[0]);
                s->lp_state[2 * i + 1] = (double)s->last_acc[i] * (s->b[2] - s->a[1]);
            }
        }
    }
    else
    {
        // Normal operation: apply the 2nd-order low-pass filter to each axis.
        for (unsigned i = 0; i < 3; i++)
        {
            double y = s->b[0] * (double)e[i] + s->lp_state[2 * i];
            s->lp_state[2 * i] = s->b[1] * (double)e[i] - s->a[0] * y + s->lp_state[2 * i + 1];
            s->lp_state[2 * i + 1] = s->b[2] * (double)e[i] - s->a[1] * y;
            s->last_acc[i] = (float)y;
        }
    }

    // Use the filtered acceleration to check the current estimate of vertical.
    BVQF_Rotate(s->acc_q, s->last_acc, e);
    if (!normalize(e, 3))
        return false;

    // Build a correction quaternion that brings the gravity direction onto +Z.
    float z = fmaxf(-1, fminf(1, e[2]));
    float w = sqrtf((z + 1) * .5f);
    float q[4];
    if (w > 1e-6f)
    {
        q[0] = w;
        q[1] = .5f * e[1] / w;
        q[2] = -.5f * e[0] / w;
        q[3] = 0;
    }
    else
    {
        // Special case when the direction is almost exactly opposite to +Z.
        q[0] = 0;
        q[1] = 1;
        q[2] = q[3] = 0;
    }

    // Update the tilt correction quaternion.
    mul(q, s->acc_q, s->acc_q);
    return normalize(s->acc_q, 4);
}

// 6D orientation: combine gyroscope integration with accelerometer tilt correction.
void BVQF_Quat6(const BasicVQF_C *s, float q[4])
{
    mul(s->acc_q, s->gyr_q, q);
}

// 9D orientation: add the magnetometer's heading correction around the Z-axis.
void BVQF_Quat9(const BasicVQF_C *s, float q[4])
{
    float z[4] = {cosf(s->delta * .5f), 0, 0, sinf(s->delta * .5f)};
    BVQF_Quat6(s, q);
    mul(z, q, q);
}

// Keep an angular difference between -pi and +pi (avoids a jump at 0/360 deg).
static float wrap(float x)
{
    if (x > PI_F)
        x -= 2 * PI_F;
    else if (x < -PI_F)
        x += 2 * PI_F;
    return x;
}

// Use the magnetic field to correct heading drift in the 6D estimate.
bool BVQF_Mag(BasicVQF_C *s, const float m[3], float dt)
{
    if (!valid(m, dt) || norm(m, 3) < FLT_EPSILON)
        return false;

    // Rotate the magnetometer reading using the gyro + accelerometer estimate.
    float q[4], e[3];
    BVQF_Quat6(s, q);
    BVQF_Rotate(q, m, e);

    // If the magnetic field is nearly vertical, it can't give a useful heading.
    // This check doesn't detect general magnetic interference.
    /* Heading unobservable for a near-vertical field. Not disturbance rejection. */
    if (hypotf(e[0], e[1]) < 1e-4f * norm(e, 3))
        return false;

    // Compare the observed magnetic direction with our current heading correction.
    // The 9-second time constant makes the correction gradual during normal use.
    float disagreement = wrap(atan2f(e[0], e[1]) - s->delta);
    float k = 1 - expf(-dt / 9.0f);

    // Use a stronger correction at startup to align heading more quickly.
    if (s->mag_init != 0)
    {
        if (k < s->mag_init)
            k = s->mag_init;
        s->mag_init /= s->mag_init + 1;
        if (s->mag_init * 9.0f < dt)
            s->mag_init = 0;
    }

    // Save the updated magnetic heading correction for the next sample.
    s->delta = wrap(s->delta + k * disagreement);
    return isfinite(s->delta);
}
