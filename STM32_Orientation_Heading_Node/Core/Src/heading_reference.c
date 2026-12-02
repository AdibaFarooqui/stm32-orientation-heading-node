/* Apply east-positive declination to a magnetic compass heading.
 * Output is wrapped to [0,360) degrees. This does not rotate the quaternion. */
#include "heading_reference.h"
#include <math.h>
float HeadingReference_TrueDegrees(float magnetic_deg, float declination_deg_east,
                                   bool magnetic_valid)
{
    if (!magnetic_valid || !isfinite(magnetic_deg) || !isfinite(declination_deg_east) ||
        fabsf(declination_deg_east) > 180.0f)
        return NAN;
    float h = fmodf(magnetic_deg, 360.0f) + declination_deg_east;
    h = fmodf(h, 360.0f);
    if (h < 0.0f)
        h += 360.0f;
    /* Guard against float rounding of a tiny negative value up to 360. */
    return (h >= 360.0f || h == 0.0f) ? 0.0f : h;
}
