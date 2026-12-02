#ifndef CALIBRATION_H
#define CALIBRATION_H
#include <stdint.h>
/* Native axes. Inputs are raw counts; outputs use the indicated units. */
void correct_accelerometer(const int16_t raw[3], float corrected_mg[3]);
void correct_gyro(const int16_t raw[3], float corrected_dps[3]);
void correct_magnetometer(const int16_t raw[3], float corrected_counts[3]);
void Calibration_SetGyroBias(const float bias_dps[3]);
void Calibration_GetGyroBias(float bias_dps[3]);
#endif
