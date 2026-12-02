#ifndef SENSOR_FRAME_H
#define SENSOR_FRAME_H
/* Calibrate in native sensor axes FIRST. Body axes follow LSM6DS0.
 * Body +X towards CN7, +Y away from ST-LINK USB, +Z out of component face.
 * Empirically checked with three rotations, 18 October 2026. */
void SensorFrame_Convert(const float acc_mg[3], const float gyro_dps[3], const float mag_cal[3],
                         float acc[3], float gyro[3], float mag[3]);
#endif
