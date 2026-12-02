#ifndef HEADING_REFERENCE_H
#define HEADING_REFERENCE_H
#include <stdbool.h>
/* BGS WMM2025, 2026-10-31, approximate Cambridge reference:
 * geodetic 52.205 N, 0.119 E, assumed 0 km above WGS84 ellipsoid.
 * Fixed configuration; NOT a live position/date-dependent model. */
#define HEADING_DECLINATION_DEG_EAST 1.252f
/* Returns NAN for an invalid heading or declination. No quaternion rotation. */
float HeadingReference_TrueDegrees(float magnetic_deg, float declination_deg_east,
                                   bool magnetic_valid);
#endif
