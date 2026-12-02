#include "basicvqf.hpp"
#include "basic_vqf.h"
#include <cmath>
#include <cstdio>
#include <cassert>
#include <algorithm>
/* Compare the C estimator with the bundled single-precision BasicVQF reference.
 * Three sequences use 12,000 updates each. Fixed-rate cases use 0.01 or 0.02 s;
 * the variable-rate case adapts reference coefficients/state in this harness.
 * Quaternion chord distance is sign-invariant and avoids acos float noise.
 * The analytic rotation check below is separate from reference agreement. */
int main()
{
    double max6 = 0, max9 = 0;
    for (int scenario = 0; scenario < 3; scenario++)
    {
        float dt = scenario == 1 ? .02f : .01f;
        BasicVQF ref(dt);
        BasicVQF_C c;
        BVQF_Init(&c);
        float truth[4] = {1, 0, 0, 0};
        for (int i = 0; i < 12000; i++)
        {
            if (scenario == 2 && i > 500)
            {
                dt = i % 7 == 0 ? .02f : .01f;
                // Independent adaptation using upstream's own coefficient/state helpers.
                auto state = ref.getState();
                auto &co = const_cast<BasicVQFCoefficients &>(ref.getCoeffs());
                double b[3], a[2];
                BasicVQF::filterCoeffs(3, dt, b, a);
                BasicVQF::filterAdaptStateForCoeffChange(state.lastAccLp, 3, co.accLpB, co.accLpA,
                                                         b, a, state.accLpState);
                std::copy(b, b + 3, co.accLpB);
                std::copy(a, a + 2, co.accLpA);
                co.gyrTs = co.accTs = co.magTs = dt;
                co.kMag = BasicVQF::gainFromTau(9, dt);
                ref.setState(state);
            }
            float t = i * dt,
                  g[3] = {.4f * sinf(t * .6f), .3f * cosf(t * .4f), .5f * sinf(t * .2f)};
            float n = BasicVQF::norm(g, 3), h = n * dt * .5f, k = sinf(h) / n,
                  step[4] = {cosf(h), k * g[0], k * g[1], k * g[2]};
            BasicVQF::quatMultiply(truth, step, truth);
            BasicVQF::normalize(truth, 4);
            float qi[4], a[3], m[3], aw[3] = {.1f * sinf(t), .03f * cosf(t), 9.80665f},
                                     mw[3] = {0, 20, -40};
            BasicVQF::quatConj(truth, qi);
            BasicVQF::quatRotate(qi, aw, a);
            BasicVQF::quatRotate(qi, mw, m);
            ref.update(g, a, m);
            assert(BVQF_Gyro(&c, g, dt));
            assert(BVQF_Accel(&c, a, dt));
            assert(BVQF_Mag(&c, m, dt));
            float r[4], s[4];
            for (int mode = 0; mode < 2; mode++)
            {
                if (mode)
                {
                    ref.getQuat9D(r);
                    BVQF_Quat9(&c, s);
                }
                else
                {
                    ref.getQuat6D(r);
                    BVQF_Quat6(&c, s);
                }
                double plus = 0, minus = 0;
                for (int j = 0; j < 4; j++)
                {
                    plus += (r[j] + s[j]) * (r[j] + s[j]);
                    minus += (r[j] - s[j]) * (r[j] - s[j]);
                }
                double e = sqrt(std::min(plus, minus));
                if (mode)
                    max9 = std::max(max9, e);
                else
                    max6 = std::max(max6, e);
            }
        }
    }
    printf(
        "Upstream float comparison (fixed rates + adapted dt): max quaternion chord 6D=%.9g 9D=%.9g\n",
        max6, max9);
    assert(max6 < 0.0001 && max9 < 0.0001);
    /* Variable gyro intervals against analytic constant rotation. */
    BasicVQF_C c;
    BVQF_Init(&c);
    float g[3] = {0, 0, .5f};
    double time = 0;
    for (int i = 0; i < 1000; i++)
    {
        float dt = i % 7 == 0 ? .02f : .01f;
        time += dt;
        assert(BVQF_Gyro(&c, g, dt));
    }
    float q[4];
    BVQF_Quat6(&c, q);
    double err = fabs(q[0] - cos(time * .25)) + fabs(q[3] - sin(time * .25));
    printf("Variable-dt analytic quaternion component error %.9g\n", err);
    assert(err < 1e-5);
    /* Opposite gravity and zero/NaN guards. */
    BVQF_Init(&c);
    float down[3] = {0, 0, -9.80665f};
    assert(BVQF_Accel(&c, down, .01f));
    BVQF_Quat6(&c, q);
    assert(std::isfinite(q[0]));
    float bad[3] = {NAN, 0, 0}, zero[3] = {0, 0, 0};
    assert(!BVQF_Accel(&c, zero, .01f));
    assert(!BVQF_Gyro(&c, bad, .01f));
    puts("PASS");
}
