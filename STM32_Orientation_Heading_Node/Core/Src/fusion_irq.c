/* Connect fresh acquisition events to calibration, startup bias and orientation.
 * event_us is the wrapping TIM2 timestamp; now_ms is the RTOS wall clock.
 * This module is sensor-task owned and can also be exercised by host tests. */
#include "fusion_irq.h"
#include "calibration.h"
#include <string.h>

void FusionIRQ_Init(FusionIRQ *s, uint32_t now_ms)
{
    memset(s, 0, sizeof(*s));
    Orientation_Init(&s->orientation);
    GyroBias_Init(&s->bias, now_ms);
}
/* Invalidate orientation after acquisition loss and discard any partial bias window. */
void FusionIRQ_Gap(FusionIRQ *s)
{
    Orientation_Gap(&s->orientation);
    if (s->bias.state == BIAS_COLLECTING && s->bias.n != 0U)
    {
        s->bias.n = 0U;
        ++s->bias.rejected;
        s->bias.reason = 1U;
    }
}
void FusionIRQ_Feed(FusionIRQ *s, uint32_t event_us, uint32_t now_ms, uint32_t source,
                    uint32_t flags, const int16_t v[6])
{
    float uncorrected[3] = {0};
    flags &= source == 1U ? 3U : (source == 2U ? 4U : 0U);
    if (flags & 1U)
        correct_accelerometer(v, s->acc);
    if (flags & 2U)
    {
        for (unsigned i = 0; i < 3U; i++)
            uncorrected[i] = (float)v[i + 3] * 0.00875f;
        correct_gyro(v + 3, s->gyro);
    }
    if (flags & 4U)
        correct_magnetometer(v, s->mag);
    /* Bias uses wall-clock milliseconds, not TIM2/1000: TIM2 wraps much sooner.
     * Only actual fresh A+G pairs enter its stationary-window statistics. */
    if (GyroBias_Update(&s->bias, now_ms, (flags & 3U) == 3U, s->acc, uncorrected))
    {
        Calibration_SetGyroBias(s->bias.bias);
        correct_gyro(v + 3, s->gyro);
    }
    Orientation_UpdateUs(&s->orientation, event_us, s->bias.state == BIAS_READY, flags, s->acc,
                         s->gyro, s->mag);
}
/* Advance timeout/expiry checks when no sensor event is being processed. */
void FusionIRQ_Health(FusionIRQ *s, uint32_t now_us, uint32_t now_ms)
{
    const float zero[3] = {0};
    (void)GyroBias_Update(&s->bias, now_ms, 0, s->acc, zero);
    Orientation_Expire(&s->orientation, now_us);
}
