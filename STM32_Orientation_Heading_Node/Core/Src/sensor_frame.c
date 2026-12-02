/* Convert calibrated native sensor values into the fusion body frame.
 * Acceleration: mg to m/s^2. Angular rate: deg/s to rad/s.
 * Magnetic mapping: body [x,y,z] = native [y,-x,z]; magnitude units are retained. */
#include "sensor_frame.h"
void SensorFrame_Convert(const float a[3], const float g[3], const float m[3], float acc[3],
                         float gyro[3], float mag[3])
{
    for (unsigned i = 0; i < 3; i++)
    {
        acc[i] = a[i] * 0.00980665f;
        gyro[i] = g[i] * 0.017453292519943295f;
    }
    mag[0] = m[1];
    mag[1] = -m[0];
    mag[2] = m[2];
}
