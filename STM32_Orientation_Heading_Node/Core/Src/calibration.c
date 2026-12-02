#include "calibration.h"

/* Native-axis calibration. Acceleration and magnetic coefficients are fixed
 * offline fits documented below. The historical gyro value is a fallback;
 * startup stationarity acceptance replaces it before orientation starts.
 * Frame alignment is applied separately, after these corrections.
 */
static float gyro_bias_dps[3] = {0.0334020979f, -2.7813811189f, -0.0036048951f};
/* Magnetometer calibration v2.
 * MATLAB magcal(..., 'sym').
 * Source: 5 November 2026 calibration capture, 16070 fresh samples.
 * Convention: corrected = (raw - b) * A, in native sensor axes.
 * Input and output units: raw counts.
 */
static const float mag_offset_counts[3] = {746.428606904604f, -1908.973453430630f,
                                           4359.694531885540f};

static const float mag_correction[3][3] = {
    {0.983494656781411f, 0.021428029059835f, 0.016107449837525f},
    {0.021428029059835f, 0.998649064741224f, -0.008357389833437f},
    {0.016107449837525f, -0.008357389833437f, 1.018973793231100f}};
/* Six-position diagonal accelerometer calibration, 16 October 2026.
 * Independently checked on three tilted recordings, 17 October 2026.
 * Bias was fitted from integer-mg CSV values. Use full-resolution raw counts
 * here (0.061 mg/LSB at +/-2 g); this avoids truncating each live sample.
 * Compared with the CSV calculation, the input differs by less than 1 mg
 * per axis. This representation difference is not additional sensor accuracy.
 * Native axes only: cross-axis/misalignment correction is not included.
 */
static const float accel_bias_mg[3] = {-22.5109489051f, -0.2408759124f, -37.4270072993f};
static const float accel_gain[3] = {1.0021066183f, 0.9986732953f, 1.0000912492f};

void correct_accelerometer(const int16_t raw[3], float corrected_mg[3])
{
    for (unsigned int i = 0; i < 3U; ++i)
    {
        const float measured_mg = (float)raw[i] * 0.061f;
        corrected_mg[i] = (measured_mg - accel_bias_mg[i]) * accel_gain[i];
    }
}

void correct_gyro(const int16_t raw[3], float corrected_dps[3])
{
    for (unsigned int i = 0; i < 3U; ++i)
    {
        corrected_dps[i] = (float)raw[i] * 0.00875f - gyro_bias_dps[i];
    }
}

void correct_magnetometer(const int16_t raw[3], float corrected_counts[3])
{
    float centred[3];
    for (unsigned int i = 0; i < 3U; ++i)
    {
        centred[i] = (float)raw[i] - mag_offset_counts[i];
    }

    /* MATLAB row-vector convention: corrected = (raw - b) * A. */
    for (unsigned int j = 0; j < 3U; ++j)
    {
        corrected_counts[j] = centred[0] * mag_correction[0][j] +
                              centred[1] * mag_correction[1][j] + centred[2] * mag_correction[2][j];
    }
}

/* Sensor-task ownership only. Changes once after startup acceptance. */
void Calibration_SetGyroBias(const float bias_dps[3])
{
    for (unsigned i = 0; i < 3U; ++i)
        gyro_bias_dps[i] = bias_dps[i];
}
void Calibration_GetGyroBias(float bias_dps[3])
{
    for (unsigned i = 0; i < 3U; ++i)
        bias_dps[i] = gyro_bias_dps[i];
}
