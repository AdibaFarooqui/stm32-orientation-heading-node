/* SPDX-License-Identifier: MIT
 * C adaptation of Daniel Laidig's BasicVQF. See THIRD_PARTY.md. */
#ifndef BASIC_VQF_H
#define BASIC_VQF_H
#include <stdbool.h>
#ifdef __cplusplus
extern "C"
{
#endif
    typedef struct
    {
        float gyr_q[4], acc_q[4], delta, mag_init;
        float last_acc[3], acc_dt;
        double lp_state[6], b[3], a[2], init_time;
    } BasicVQF_C;
    /* Fixed tuning: tauAcc=3 s, tauMag=9 s. Quaternion order w,x,y,z.
 * Sensor/body -> magnetic ENU (East, North, Up). All calls sensor-task owned.
 * Extensions: per-update dt, LP coefficient-state adaptation, finite guards.
 * No built-in gyro bias estimation or magnetic disturbance rejection. */
    void BVQF_Init(BasicVQF_C *s);
    bool BVQF_Gyro(BasicVQF_C *s, const float gyr_rad_s[3], float dt);
    bool BVQF_Accel(BasicVQF_C *s, const float acc_m_s2[3], float dt);
    bool BVQF_Mag(BasicVQF_C *s, const float mag[3], float dt);
    void BVQF_Quat6(const BasicVQF_C *s, float q[4]);
    void BVQF_Quat9(const BasicVQF_C *s, float q[4]);
    void BVQF_Rotate(const float q[4], const float v[3], float out[3]);
#ifdef __cplusplus
}
#endif
#endif
