/* Startup-only gyroscope-bias collection. The sensor task owns this state.
 * Input acceleration is calibrated mg; gyro input is uncorrected deg/s.
 * A successful stationary window freezes the bias for the current boot. */
#include "gyro_bias.h"
#include <string.h>
#include <math.h>

/* Initial engineering thresholds; verify using motion/stillness experiments.
 * 2 s settling is not a claim of thermal equilibrium. */
#define SETTLE_MS 2000U
#define TIMEOUT_MS 30000U
#define MIN_SAMPLES 500U
#define MIN_WINDOW_MS 5000U
#define MAX_GAP_MS 50U
/* Discard the current stationary window while preserving cumulative diagnostics. */
static void reject(GyroBias *b, uint32_t reason)
{
    b->n = 0U;
    b->rejected++;
    b->reason = reason; /* 1=data gap, 2=amplitude, 3=range, 4=variance, 5=timeout */
}
void GyroBias_Init(GyroBias *b, uint32_t now)
{
    memset(b, 0, sizeof(*b));
    b->boot = now;
    b->state = BIAS_SETTLING;
    b->attempt = 1U;
}
/* Return 1 only when a new bias is accepted; return 0 while waiting or retrying.
 * Unsigned time differences retain the existing tick-wrap behaviour. */
int GyroBias_Update(GyroBias *b, uint32_t now, int fresh_pair, const float a[3], const float g[3])
{
    if (b->state == BIAS_READY)
    {
        return 0;
    }
    if (b->state == BIAS_RETRY)
    {
        if ((uint32_t)(now - b->retry_start) < 1000U)
            return 0;
        uint32_t attempts = b->attempt, timeouts = b->timeouts, rejected = b->rejected;
        GyroBias_Init(b, now);
        b->attempt = attempts + 1U;
        b->timeouts = timeouts;
        b->rejected = rejected;
        return 0;
    }
    if ((uint32_t)(now - b->boot) >= TIMEOUT_MS)
    {
        b->state = BIAS_RETRY;
        b->reason = 5U;
        b->timeouts++;
        b->retry_start = now;
        return 0;
    }
    if ((uint32_t)(now - b->boot) < SETTLE_MS)
    {
        return 0;
    }
    b->state = BIAS_COLLECTING;
    if (b->n > 0U && (uint32_t)(now - b->last) > MAX_GAP_MS)
    {
        reject(b, 1U);
    }
    if (!fresh_pair)
    {
        return 0;
    }
    float norm2 = 0.0f;
    for (unsigned i = 0; i < 3U; ++i)
    {
        if (!isfinite(a[i]) || !isfinite(g[i]) || fabsf(g[i]) > 10.0f)
        {
            reject(b, 2U);
            return 0;
        }
        norm2 += a[i] * a[i];
    }
    if (norm2 < 950.0f * 950.0f || norm2 > 1050.0f * 1050.0f)
    {
        reject(b, 2U);
        return 0;
    }
    if (b->n == 0U)
    {
        b->first = now;
        for (unsigned i = 0; i < 3U; ++i)
        {
            b->mean[i] = 0.0f;
            b->m2[i] = 0.0f;
            b->amin[i] = b->amax[i] = a[i];
            b->gmin[i] = b->gmax[i] = g[i];
        }
    }
    for (unsigned i = 0; i < 3U; ++i)
    {
        if (a[i] < b->amin[i])
            b->amin[i] = a[i];
        if (a[i] > b->amax[i])
            b->amax[i] = a[i];
        if (g[i] < b->gmin[i])
            b->gmin[i] = g[i];
        if (g[i] > b->gmax[i])
            b->gmax[i] = g[i];
        if (b->amax[i] - b->amin[i] > 30.0f || b->gmax[i] - b->gmin[i] > 1.5f)
        {
            reject(b, 3U);
            return 0;
        }
    }
    b->last = now;
    b->n++;
    for (unsigned i = 0; i < 3U; ++i)
    {
        float delta = g[i] - b->mean[i];
        b->mean[i] += delta / (float)b->n;
        b->m2[i] += delta * (g[i] - b->mean[i]);
    }
    if (b->n >= MIN_SAMPLES && (uint32_t)(now - b->first) >= MIN_WINDOW_MS)
    {
        for (unsigned i = 0; i < 3U; ++i)
        {
            if (b->m2[i] / (float)(b->n - 1U) > 0.25f * 0.25f)
            {
                reject(b, 4U);
                return 0;
            }
        }
        for (unsigned i = 0; i < 3U; ++i)
            b->bias[i] = b->mean[i];
        b->state = BIAS_READY;
        b->reason = 0U;
        return 1;
    }
    return 0;
}
