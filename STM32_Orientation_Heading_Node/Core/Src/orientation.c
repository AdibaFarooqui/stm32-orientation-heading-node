/* Application orientation policy around BasicVQF: freshness, timing and validity.
 * The sensor task owns this state. Sensor gaps invalidate outputs; magnetic
 * dropout permits 6D tilt processing while magnetic heading is unavailable. */
#include "orientation.h"
#include "sensor_frame.h"
#include <math.h>
#include <string.h>

#define RAD2DEG 57.29577951308232f

// Mark the current orientation as invalid and reset its active state.
// Set angles and quaternion values to NaN so invalid results are not used.
static void invalidate(Orientation *s, uint32_t state)
{
    s->active = false;
    s->have_mag = false;
    s->out.valid = 0;
    s->out.state = state;

    s->out.roll_deg = s->out.pitch_deg = s->out.heading_deg = NAN;

    for (unsigned i = 0; i < 4; i++)
    {
        s->out.q[i] = NAN;
    }

    s->out.resets = s->resets;
}

// Initialise the orientation structure and mark the output as unavailable.
void Orientation_Init(Orientation *s)
{
    memset(s, 0, sizeof *s);
    invalidate(s, 0);
}

// Record a failure and invalidate the orientation.
// The reset counter helps track how often the estimator has failed.
static void fail(Orientation *s, uint32_t state)
{
    s->resets++;
    invalidate(s, state);
}

// Update the orientation estimate using the latest sensor measurements.
// t     = current sensor-event timestamp in microseconds
// ready = whether startup gyro bias calibration has completed
// f     = flags indicating which sensor measurements are fresh
// am    = calibrated acceleration in mg
// gd    = corrected gyroscope readings in degrees/second
// mc    = calibrated magnetometer readings
void Orientation_UpdateUs(Orientation *s, uint32_t t, bool ready, uint32_t f, const float am[3],
                          const float gd[3], const float mc[3])
{
    // Do not start orientation estimation until the gyro bias is ready.
    if (!ready)
    {
        invalidate(s, 0);
        return;
    }

    // Convert sensor units and align their axes before sensor fusion.
    // Acceleration becomes m/s^2, gyro becomes rad/s, and mag axes are aligned.
    float a[3], g[3], m[3];
    SensorFrame_Convert(am, gd, mc, a, g, m);

    // Check for missing gyro or accelerometer updates.
    // A gap longer than 30 ms means the orientation should be restarted,
    // rather than integrating across a period with missing measurements.
    if (s->active && ((uint32_t)(t - s->last_g) > 30000U || (uint32_t)(t - s->last_a) > 30000U))
    {

        fail(s, 4);
        return;
    }

    // Initialise the VQF filter if orientation estimation is not yet active.
    if (!s->active)
    {

        // Flags 1 and 2 indicate fresh accelerometer and gyro data.
        // Both are required before starting the estimator.
        if ((f & 3U) != 3U)
        {
            invalidate(s, 1);
            return;
        }

        // Reset the filter and initialise the measurement timestamps.
        BVQF_Init(&s->filter);

        s->last_g = s->last_a = s->start = t;
        s->have_mag = false;

        // Use the first accelerometer reading to initialise tilt correction.
        // Start with a nominal 1/119 s interval for this initial update.
        if (!BVQF_Accel(&s->filter, a, 1.0f / 119.0f))
        {
            fail(s, 5);
            return;
        }

        // The gyro timestamp starts here to avoid integrating time
        // from before orientation estimation was initialised.
        s->active = true;
        s->out.state = 2U;
    }
    else
    {

        // Update the gyro orientation only when a fresh gyro sample exists.
        if (f & 2U)
        {

            // Calculate elapsed time since the previous gyro measurement.
            // Convert microseconds to seconds for the VQF algorithm.
            uint32_t dt = t - s->last_g;

            if (dt == 0 || !BVQF_Gyro(&s->filter, g, (float)dt * .000001f))
            {

                fail(s, 5);
                return;
            }

            s->last_g = t;
        }

        // Update the accelerometer tilt correction when new data is available.
        if (f & 1U)
        {

            uint32_t dt = t - s->last_a;

            if (dt == 0 || !BVQF_Accel(&s->filter, a, (float)dt * .000001f))
            {

                fail(s, 5);
                return;
            }

            s->last_a = t;
        }
    }

    // If no accepted magnetic reading arrives for over 100 ms,
    // drop the magnetic reference and prepare to align heading again.
    // Tilt estimation can still continue using the gyro and accelerometer.
    if (s->have_mag && (uint32_t)(t - s->last_m) > 100000U)
    {
        s->have_mag = false;
        s->filter.mag_init = 1;
    }

    // Update the magnetic heading correction when fresh mag data is available.
    if (f & 4U)
    {

        // Use the actual interval if magnetic tracking is already active.
        // Otherwise use the nominal 12.5 ms interval for initial alignment.
        float dt = s->have_mag ? (float)(uint32_t)(t - s->last_m) * .000001f : .0125f;

        if (BVQF_Mag(&s->filter, m, dt))
        {
            s->have_mag = true;
            s->last_m = t;
        }
        else
        {
            // A failed magnetic update makes magnetic heading unavailable.
            // The next valid reading can start the alignment again.
            s->have_mag = false;
            s->filter.mag_init = 1;
        }
    }

    // A basic orientation estimate is now available.
    // State 2 is the initial period; state 3 is normal running after 3 seconds.
    s->out.valid = 1U;

    s->out.state = s->out.state == 3U || (uint32_t)(t - s->start) >= 3000000U ? 3U : 2U;

    // Bit 3 indicates that the initial 3-second period has completed.
    if (s->out.state == 3U)
    {
        s->out.valid |= 8U;
    }

    // Select the orientation quaternion based on magnetic availability.
    // 9D uses gyro, accelerometer and magnetometer corrections.
    // 6D uses gyro and accelerometer only, so heading can still drift.
    if (s->have_mag)
    {
        BVQF_Quat9(&s->filter, s->out.q);
        s->out.valid |= 2U;
    }
    else
    {
        BVQF_Quat6(&s->filter, s->out.q);
    }

    // Check that all four quaternion components contain valid numbers.
    // Invalid values would make the calculated orientation unreliable.
    const float *q = s->out.q;

    for (unsigned i = 0; i < 4; i++)
    {
        if (!isfinite(q[i]))
        {
            fail(s, 5);
            return;
        }
    }

    // Convert the quaternion into roll and pitch angles.
    // The filter uses quaternions internally, but Euler angles are
    // easier to interpret and display in MATLAB.
    s->out.roll_deg =
        atan2f(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) * RAD2DEG;

    float sp = 2 * (q[0] * q[2] - q[3] * q[1]);

    // Keep the asin input within [-1, 1] to avoid floating-point errors.
    sp = fmaxf(-1, fminf(1, sp));

    s->out.pitch_deg = asinf(sp) * RAD2DEG;

    // Calculate the compass heading of the board's forward (+Y) direction.
    // This points away from the USB connector on the board.
    // Rotate it into the world frame to account for the board's tilt.
    float forward[3] = {0, 1, 0};
    float e[3];

    BVQF_Rotate(q, forward, e);

    // Heading is unavailable by default until the checks below pass.
    s->out.heading_deg = NAN;

    // Only calculate heading if a magnetic reference is available.
    // The forward axis must also have enough horizontal projection;
    // if it points nearly vertically, its compass heading is undefined.
    if (s->have_mag && hypotf(e[0], e[1]) > .1f)
    {

        // Calculate heading clockwise from magnetic North.
        // atan2 gives the angle in radians, which is converted to degrees.
        float h = atan2f(e[0], e[1]) * RAD2DEG;

        // Convert negative angles into the standard 0-360 degree range.
        if (h < 0)
        {
            h += 360;
        }

        s->out.heading_deg = h;

        // Bit 2 indicates that a valid heading projection was calculated.
        s->out.valid |= 4U;
    }

    // Store the current number of orientation resets for diagnostics.
    s->out.resets = s->resets;
}

/* Keep the former millisecond API for existing host tests and old callers.
 * A single instance must use only ONE clock domain/API consistently. */
void Orientation_Update(Orientation *s, uint32_t ms, bool ready, uint32_t f, const float a[3],
                        const float g[3], const float m[3])
{
    Orientation_UpdateUs(s, ms * 1000U, ready, f, a, g, m);
}

void Orientation_Gap(Orientation *s)
{
    if (s->active)
        fail(s, 4U);
}

/* Called only when the event queue has been drained, using current TIM2 time.
 * Invalidates output even if BOTH sensor streams have stopped completely. */
void Orientation_Expire(Orientation *s, uint32_t now)
{
    if (!s->active)
        return;
    if ((uint32_t)(now - s->last_g) > 30000U || (uint32_t)(now - s->last_a) > 30000U)
    {
        fail(s, 4U);
        return;
    }
    if (s->have_mag && (uint32_t)(now - s->last_m) > 100000U)
    {
        s->have_mag = false;
        s->filter.mag_init = 1;
        BVQF_Quat6(&s->filter, s->out.q);
        s->out.valid &= ~6U;
        s->out.heading_deg = NAN;
        /* Tilt is unchanged by a world-vertical magnetic yaw correction. */
    }
}
