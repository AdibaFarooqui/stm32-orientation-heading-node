/* Host checks for startup timeout/retry, accepted-bias freezing and tick rollover. */
#include "gyro_bias.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    GyroBias b;
    float a[3] = {0, 0, 1000}, g[3] = {0, -2.5f, 0};
    GyroBias_Init(&b, 0);
    for (uint32_t t = 0; t <= 30000; t += 10)
        GyroBias_Update(&b, t, 0, a, g);
    assert(b.state == BIAS_RETRY && b.timeouts == 1 && b.attempt == 1);
    GyroBias_Update(&b, 30990, 1, a, g);
    assert(b.state == BIAS_RETRY);
    GyroBias_Update(&b, 31000, 1, a, g);
    assert(b.state == BIAS_SETTLING && b.attempt == 2);
    for (uint32_t t = 31010; t <= 38000; t += 10)
        GyroBias_Update(&b, t, 1, a, g);
    assert(b.state == BIAS_READY && b.timeouts == 1 && b.bias[1] == -2.5f);
    g[1] = 15;
    GyroBias_Update(&b, 50000, 1, a, g);
    assert(b.state == BIAS_READY && b.bias[1] == -2.5f);
    GyroBias_Init(&b, 0);
    for (uint32_t t = 0; t <= 65000; t += 10)
        GyroBias_Update(&b, t, 1, a, g);
    assert(b.attempt == 3 && b.timeouts == 2 && b.state != BIAS_READY);
    g[1] = -2.5f;
    for (uint32_t t = 65010; t <= 71000; t += 10)
        GyroBias_Update(&b, t, 1, a, g);
    assert(b.state == BIAS_READY);
    GyroBias_Init(&b, UINT32_MAX - 1000);
    for (uint32_t t = 0; t <= 38000; t += 10)
        GyroBias_Update(&b, (UINT32_MAX - 1000) + t, t > 31000, a, g);
    assert(b.state == BIAS_READY && b.attempt == 2);
    puts("PASS: automatic retry/recovery, repeated timeouts, READY frozen, tick rollover.");
    return 0;
}
