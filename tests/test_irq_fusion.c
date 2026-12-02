/* Host integration checks using synthetic asynchronous events.
 * The optional CSV replay helper is called only when a filename is supplied. */
#include "fusion_irq.h"
#include "calibration.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void check_quaternion(const OrientationOutput *o)
{
    if (!(o->valid & 1U))
        return;
    float n = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        assert(isfinite(o->q[i]));
        n += o->q[i] * o->q[i];
    }
    assert(fabsf(n - 1.0f) < 0.00002f);
}
static void synthetic(uint32_t origin)
{
    FusionIRQ s;
    FusionIRQ_Init(&s, 0);
    const int16_t imu[6] = {-2, -331, 15786, -12, -334, 12};
    const int16_t mag[6] = {614, -3379, 1266, 0, 0, 0};
    uint32_t a = 0, m = 1000, ready_ms = 0, last = 0;
    while (a < 12000000U || m < 12000000U)
    {
        uint32_t t;
        if (a <= m)
        {
            t = a;
            a += 8334U;
            FusionIRQ_Feed(&s, origin + t, t / 1000, 1, 3, imu);
        }
        else
        {
            t = m;
            m += 12736U;
            FusionIRQ_Feed(&s, origin + t, t / 1000, 2, 4, mag);
        }
        last = t;
        check_quaternion(&s.orientation.out);
        if (s.bias.state == BIAS_READY && ready_ms == 0)
            ready_ms = t / 1000;
    }
    assert(ready_ms >= 7000 && ready_ms < 7100);
    assert(s.bias.n >= 599 && s.bias.n <= 603);
    assert(s.orientation.out.state == 3 && s.orientation.out.valid == 15);
    assert(s.orientation.out.resets == 0);
    assert(fabsf(s.gyro[0]) + fabsf(s.gyro[1]) + fabsf(s.gyro[2]) < 0.0001f);
    FusionIRQ_Health(&s, origin + last + 40000, (last + 40000) / 1000);
    assert(s.orientation.out.valid == 0 && s.orientation.out.resets == 1);
    FusionIRQ_Health(&s, origin + last + 50000, (last + 50000) / 1000);
    assert(s.orientation.out.resets == 1); /* no reset counter storm */
    FusionIRQ_Feed(&s, origin + last + 60000, (last + 60000) / 1000, 1, 3, imu);
    assert(s.orientation.out.state == 2 && s.orientation.out.valid == 1);
    FusionIRQ_Gap(&s);
    assert(s.orientation.out.valid == 0 && s.orientation.out.resets == 2);
}
static void dropout_and_duplicates(void)
{
    Orientation s;
    Orientation_Init(&s);
    const float a[3] = {0, 0, 1000}, g[3] = {0, 0, 0}, m[3] = {-20, 0, -40};
    Orientation_UpdateUs(&s, 0, true, 4, a, g, m);
    assert(s.out.valid == 0);
    Orientation_UpdateUs(&s, 100, true, 7, a, g, m);
    assert(s.out.valid == 7);
    for (uint32_t t = 8434; t < 130000; t += 8334)
        Orientation_UpdateUs(&s, t, true, 3, a, g, m);
    assert(s.out.valid == 1 && isnan(s.out.heading_deg));
    Orientation_UpdateUs(&s, 130000, true, 4, a, g, m);
    assert(s.out.valid == 7);
    Orientation_UpdateUs(&s, 133444, true, 3, a, g, m);
    Orientation_UpdateUs(&s, 133444, true, 3, a, g, m);
    assert(s.out.valid == 0 && s.out.state == 5);
}
static void gyro_rotation(void)
{
    Orientation s;
    Orientation_Init(&s);
    float a[3] = {0, 0, 1000}, g[3] = {0, 0, 90}, m[3] = {0};
    Orientation_UpdateUs(&s, 0, true, 3, a, g, m);
    for (unsigned i = 1; i <= 120; i++)
        Orientation_UpdateUs(&s, i * 8333U, true, 3, a, g, m);
    float yaw = 2.0f * atan2f(s.out.q[3], s.out.q[0]) * 57.2957795f;
    assert(fabsf(yaw - 90.0f) < 0.02f);
    check_quaternion(&s.out);
}
static void retry(void)
{
    FusionIRQ s;
    FusionIRQ_Init(&s, 0);
    int16_t bad[6] = {-2, -331, 15786, 10000, 0, 0};
    int16_t good[6] = {-2, -331, 15786, 0, 0, 0};
    for (uint32_t t = 0; t <= 31000000; t += 8334)
        FusionIRQ_Feed(&s, t, t / 1000, 1, 3, bad);
    assert(s.bias.timeouts == 1);
    for (uint32_t t = 31000001; t < 40000000; t += 8334)
        FusionIRQ_Feed(&s, t, t / 1000, 1, 3, good);
    assert(s.bias.state == BIAS_READY && s.bias.attempt == 2 && s.bias.timeouts == 1);
}
static void replay(const char *name)
{
    FILE *f = fopen(name, "r");
    assert(f);
    char line[512];
    assert(fgets(line, sizeof(line), f));
    FusionIRQ s;
    FusionIRQ_Init(&s, 0);
    unsigned first = 0, n = 0;
    while (fgets(line, sizeof(line), f))
    {
        unsigned seq, src, t, lat, w, flags;
        int v[6];
        int fields = sscanf(line, "%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d", &seq, &src, &t, &lat, &w,
                            &flags, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
        assert(fields == 12);
        if (n++ == 0)
            first = t;
        int16_t values[6];
        for (int i = 0; i < 6; i++)
            values[i] = (int16_t)v[i];
        FusionIRQ_Feed(&s, t, (t - first + lat) / 1000, src, flags, values);
        check_quaternion(&s.orientation.out);
    }
    fclose(f);
    assert(n > 10000);
    assert(s.bias.state == BIAS_READY);
    assert(s.orientation.out.valid == 15 && s.orientation.out.resets == 0);
    printf("PASS recorded-event replay: %u events, READY, valid=15, resets=0\n", n);
}
int main(int argc, char **argv)
{
    synthetic(0);
    synthetic(UINT32_MAX - 9000000U);
    synthetic(UINT32_MAX - 11000000U);
    dropout_and_duplicates();
    gyro_rotation();
    retry();
    if (argc > 1)
        replay(argv[1]);
    puts(
        "PASS asynchronous streams, five-second bias window, microsecond wrap, sensor outage, restart, magnetic dropout, duplicate timestamps, bias retry");
}
