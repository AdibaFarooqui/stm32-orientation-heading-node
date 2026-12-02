/* Host checks for declination sign, angle wrapping and invalid inputs. */
#include "heading_reference.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void check(float m, float d, float expected)
{
    assert(fabsf(HeadingReference_TrueDegrees(m, d, true) - expected) < 0.0001f);
}
int main(void)
{
    check(86.5f, 1.252f, 87.752f);
    check(359.5f, 1.252f, 0.752f);
    check(0.5f, -2.0f, 358.5f);
    check(360, 0, 0);
    check(-90, 0, 270);
    check(0, 180, 180);
    assert(isnan(HeadingReference_TrueDegrees(50, 1.252f, false)));
    assert(isnan(HeadingReference_TrueDegrees(NAN, 1, true)));
    assert(isnan(HeadingReference_TrueDegrees(INFINITY, 1, true)));
    assert(isnan(HeadingReference_TrueDegrees(50, NAN, true)));
    assert(isnan(HeadingReference_TrueDegrees(50, 181, true)));
    puts("Heading reference tests passed: signs, wrap, invalid inputs.");
    return 0;
}
